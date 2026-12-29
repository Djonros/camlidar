#include <jni.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "camlidar/capture/DepthFilterStage.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/KeyframeTrack.h"
#include "camlidar/capture/MeshEdit.h"
#include "camlidar/capture/ScanProfile.h"
#include "camlidar/capture/TurntableStage.h"
#include "camlidar/export/ObjWriter.h"
#include "camlidar/export/PlyWriter.h"
#include "camlidar/export/StlWriter.h"
#include "camlidar/license/Entitlement.h"
#include "camlidar/log/Logger.h"
#include "camlidar/memory/MemoryBudget.h"

namespace {

// One fusion session per app process: created by scanStart, fed by
// scanAddFrame, drained by the preview/mesh/export calls. Scan calls come
// from two threads (ScanRenderer: GL render thread; ScanScreen export/reset
// buttons: main thread), so every access takes g_fusion_mutex; a plain
// pointer race would be a use-after-free on reset/export.
camlidar::capture::FusionStage* g_fusion = nullptr;
std::mutex g_fusion_mutex;
camlidar::capture::FusionOptions g_options{};

// v0.1.29 scan profile: the selected object class/lighting plus the
// resolved tuning every stage is built from. g_profile is always consistent
// (make_scan_profile sanitizes); g_options/g_filter_config/... are its
// projection into the live session.
camlidar::capture::ScanProfileRequest g_profile_request{};
camlidar::capture::ScanProfile g_profile =
    camlidar::capture::make_scan_profile(g_profile_request);
camlidar::capture::ObjectMaskConfig g_object_mask_config{};

// F2.8 depth preprocessing: frames enter the filter first (CDF3), the
// emitted CDF2 feeds the turntable stage (pose rewrite, no-op unless
// enabled), whose output feeds the fusion stage. Same mutex discipline.
camlidar::capture::DepthFilterStage* g_filter = nullptr;
camlidar::capture::DepthFilterConfig g_filter_config{};
camlidar::capture::TurntableStage* g_turntable = nullptr;
camlidar::capture::TurntableConfig g_turntable_config{};

// App range ceiling matching FusionOptions.max_depth; the volume hook
// below narrows max_dist per frame when the sphere is enabled.
constexpr float kAppMaxDepthM = 8.0f;
// F5.6 [F2.8] margin: the sphere's far side must stay inside the range
// window no matter where the camera is.
constexpr double kVolumeMaxDistMarginM = 0.2;

// Last error code from the most recent scan JNI call (CoreError values).
jint g_last_error = 0;

// Hard block cap derived from the 40%-of-RAM budget at scanStart. The TSDF
// volume grows block-by-block (each block: 4096 voxels * (4 B sdf + 2 B
// weight) = 24 KiB); a generous per-voxel allowance (6 B) maps the budget to
// blocks. With voxel_size 8 mm a 1 m^3 sphere needs ~2000 blocks (~48 MB).
constexpr std::size_t kBytesPerCloudPoint = 48;
constexpr std::size_t kTsdfBlockVoxels = 4096;
std::size_t g_max_cloud_points = 0;  // 0 = unlimited (budget unavailable)

// In-memory CDF2/CDF3 replay buffer for scanReprocess. Cap is 200 MiB;
// overflow drops further copies (g_frames_dropped) but still fuses.
constexpr std::size_t kMaxStoredFrameBytes = 200u * 1024u * 1024u;
std::vector<std::vector<std::uint8_t>> g_frames;
std::size_t g_frames_bytes = 0;
std::uint64_t g_frames_dropped = 0;
camlidar::capture::VolumeClip g_volume{};

// P1: .cmlscan v1 keyframe-RGB track. The GL thread pushes records via
// scanAddKeyframe (encoded JPEG + pose + intrinsics); the async writer
// (scanKeyframeFlush) serializes the whole track into the archive. The
// encoder path lives in Kotlin (platform JPEG codec); the core type only
// stores and thins records. Guarded by its own mutex: the track writer
// must never block scanAddFrame's g_fusion_mutex.
camlidar::capture::KeyframeTrack* g_keyframe_track = nullptr;
std::mutex g_keyframe_mutex;
bool g_keyframe_track_enabled = false;
// Device "max quality" toggle: 0 = default budget (2560 px long side),
// 1 = full resolution (the cap still thins).
std::uint32_t g_keyframe_max_long_side = camlidar::capture::kKeyframeDefaultMaxLongSide;

// Object-mode seed (v0.1.19): survives scanReprocess (a fresh FusionStage
// would otherwise drop it and the replay would fuse the whole background).
// nullopt = object mode off.
std::optional<Eigen::Vector3d> g_object_seed;

// Applies the stored object seed (if any) to the fusion stage. Callers
// hold g_fusion_mutex.
void apply_object_seed_locked() {
    if (g_fusion == nullptr) {
        return;
    }
    if (g_object_seed.has_value()) {
        g_fusion->set_object_seed(*g_object_seed);
    } else {
        g_fusion->clear_object_seed();
    }
}

// Keeps the F2.9 components step anchored on the scanned object: in object
// mode the seed is the anchor (the clip sphere center may sit on the
// background); otherwise the scan sphere center. Callers hold
// g_fusion_mutex.
void update_cleanup_center_locked() {
    auto cleanup = g_options.cleanup;
    if (g_object_seed.has_value()) {
        cleanup.center[0] = (*g_object_seed)[0];
        cleanup.center[1] = (*g_object_seed)[1];
        cleanup.center[2] = (*g_object_seed)[2];
    } else {
        cleanup.center[0] = g_volume.center[0];
        cleanup.center[1] = g_volume.center[1];
        cleanup.center[2] = g_volume.center[2];
    }
    g_options.cleanup = cleanup;
    if (g_fusion != nullptr) {
        g_fusion->set_cleanup(cleanup);
    }
}

// Export-editing overlay (crop sphere / recenter / scale) applied by the
// viewer reads and scanExport; the raw cloud stays untouched. Bumped on
// every config change so the viewer can detect edits without polling.
camlidar::capture::MeshEditConfig g_mesh_edit{};
std::uint64_t g_mesh_edit_version = 1;

// Edited-mesh cache: (frames_fused, edit version) the packed arrays below
// were built for. The viewer and scanExport read through it, so a slider
// drag rebuilds once per change, not once per GL frame.
std::vector<float> g_edited_packed;
std::vector<std::uint32_t> g_edited_indices;
camlidar::capture::MeshEditStats g_edited_stats{};
std::uint64_t g_edited_key = 0;
bool g_edited_valid = false;

void reset_mesh_edit_locked() {
    g_mesh_edit = camlidar::capture::MeshEditConfig{};
    ++g_mesh_edit_version;
    g_edited_valid = false;
    g_edited_packed.clear();
    g_edited_indices.clear();
}

// Revision the edited cache is keyed on: fusion frame counter plus the
// edit config version; a single compare covers scan progress and edits.
std::uint64_t edited_revision_locked() {
    const std::uint64_t frames =
        g_fusion != nullptr
            ? static_cast<std::uint64_t>(g_fusion->frames_fused())
            : 0;
    return frames * 1000003ULL + g_mesh_edit_version;
}

// Rebuilds the edited-mesh cache when the revision moved. Callers hold
// g_fusion_mutex.
camlidar::Error refresh_edited_cache_locked() {
    if (g_fusion == nullptr) {
        return camlidar::Error{camlidar::CoreError::Cancelled, 0};
    }
    const std::uint64_t key = edited_revision_locked();
    if (g_edited_valid && key == g_edited_key) {
        return camlidar::Error{};
    }
    auto built = g_fusion->build_mesh();
    if (!built) {
        return built.error();
    }
    camlidar::geometry::Mesh mesh = std::move(built.value());
    auto edited = camlidar::capture::MeshEdit::apply(g_mesh_edit, mesh);
    if (!edited) {
        return edited.error();
    }
    g_edited_stats = edited.value();
    const std::size_t count = mesh.vertex_count();
    g_edited_packed.resize(count * 6);
    for (std::size_t i = 0; i < count; ++i) {
        const Eigen::Vector3f& p = mesh.vertices()[i].position;
        const Eigen::Vector3f& n = mesh.vertices()[i].normal;
        g_edited_packed[i * 6 + 0] = p.x();
        g_edited_packed[i * 6 + 1] = p.y();
        g_edited_packed[i * 6 + 2] = p.z();
        g_edited_packed[i * 6 + 3] = n.x();
        g_edited_packed[i * 6 + 4] = n.y();
        g_edited_packed[i * 6 + 5] = n.z();
    }
    const std::size_t tris = mesh.triangle_count() * 3;
    if (tris > 0) {
        g_edited_indices.assign(mesh.indices(), mesh.indices() + tris);
    } else {
        g_edited_indices.clear();
    }
    g_edited_key = key;
    g_edited_valid = true;
    return camlidar::Error{};
}

// Ceiling the profile allows: "big scene" 8 m, "small object" 1 m. The
// sphere hook below narrows it further but never widens it past the profile,
// so a small-object scan cannot pull the whole room back in through the far
// side of a large clip sphere.
double profile_max_depth_m() {
    const float configured = g_options.max_depth;
    if (configured > 0.0f && configured < kAppMaxDepthM) {
        return static_cast<double>(configured);
    }
    return static_cast<double>(kAppMaxDepthM);
}

// Updates the per-frame range ceiling from the volume sphere (F5.6
// [F2.8]): min(profile ceiling, dist(camera, center) + radius + margin).
// Disabled volume restores the plain profile ceiling. Callers hold
// g_fusion_mutex.
void update_filter_max_dist_locked() {
    if (g_filter == nullptr) {
        return;
    }
    double max_dist = profile_max_depth_m();
    if (g_volume.enabled) {
        // The pose is not known here (it arrives per frame): use the sphere
        // center distance plus radius from the origin as a conservative
        // base; scanAddFrame re-narrows with the real camera distance.
        const double d0 = std::sqrt(g_volume.center[0] * g_volume.center[0] +
                                    g_volume.center[1] * g_volume.center[1] +
                                    g_volume.center[2] * g_volume.center[2]);
        const double volume_dist =
            d0 + g_volume.radius + kVolumeMaxDistMarginM;
        if (volume_dist < max_dist) {
            max_dist = volume_dist;
        }
    }
    if (max_dist < static_cast<double>(g_filter->config().min_dist)) {
        max_dist = static_cast<double>(g_filter->config().min_dist) + 0.01;
    }
    (void)g_filter->set_max_dist(max_dist);
}

// Per-frame max_dist from the actual camera pose (scanAddFrame path).
void update_filter_max_dist_for_pose_locked(
    const Eigen::Vector3d& camera_translation) {
    if (g_filter == nullptr) {
        return;
    }
    double max_dist = profile_max_depth_m();
    if (g_volume.enabled) {
        const double dx = g_volume.center[0] - camera_translation.x();
        const double dy = g_volume.center[1] - camera_translation.y();
        const double dz = g_volume.center[2] - camera_translation.z();
        const double volume_dist = std::sqrt(dx * dx + dy * dy + dz * dz) +
                                   g_volume.radius + kVolumeMaxDistMarginM;
        if (volume_dist < max_dist) {
            max_dist = volume_dist;
        }
    }
    if (max_dist < static_cast<double>(g_filter->config().min_dist)) {
        max_dist = static_cast<double>(g_filter->config().min_dist) + 0.01;
    }
    (void)g_filter->set_max_dist(max_dist);
}

void clear_stored_frames() {
    g_frames.clear();
    g_frames_bytes = 0;
    g_frames_dropped = 0;
}

// ZIP CRC-32 (IEEE 802.3 polynomial), the standard's required algorithm.
// Table built once on first use; the keyframe export is a cold path.
std::uint32_t crc32_ieee(const std::uint8_t* data, std::size_t size) {
    static std::uint32_t table[256];
    static bool initialized = false;
    if (!initialized) {
        for (std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) != 0u ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            }
            table[i] = c;
        }
        initialized = true;
    }
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < size; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

// P1: resets the keyframe track with the scan (fresh session = fresh
// track). Called under g_fusion_mutex from scanStart/scanReset paths.
void clear_keyframe_track_locked() {
    std::lock_guard<std::mutex> lock(g_keyframe_mutex);
    delete g_keyframe_track;
    g_keyframe_track = g_keyframe_track_enabled
        ? new (std::nothrow) camlidar::capture::KeyframeTrack(
            camlidar::capture::kKeyframeDefaultCap)
        : nullptr;
}

void maybe_store_frame(const std::uint8_t* data, std::size_t n) {
    if (n == 0 || data == nullptr) {
        return;
    }
    if (g_frames_bytes + n > kMaxStoredFrameBytes) {
        ++g_frames_dropped;
        return;
    }
    g_frames.emplace_back(data, data + n);
    g_frames_bytes += n;
}

jint error_code(const camlidar::Error& error) {
    g_last_error = static_cast<jint>(error.code);
    return g_last_error;
}

jint ok() {
    g_last_error = 0;
    return 0;
}

// Projects the resolved profile into the live-session globals. The turntable
// enabled flag is a user toggle, not a profile field: keep it across profile
// changes. Callers hold g_fusion_mutex.
void apply_profile_globals_locked() {
    g_options = g_profile.fusion;
    g_filter_config = g_profile.filter;
    g_object_mask_config = g_profile.mask;
    camlidar::capture::TurntableConfig turntable = g_profile.turntable;
    turntable.enabled = g_turntable_config.enabled;
    g_turntable_config = turntable;
    update_cleanup_center_locked();
}

// Cheap profile fields that do not change the TSDF lattice: the depth
// filter, the extraction gate, cleanup and object-mask tolerances can all be
// replaced on the live session. Voxel size and the depth window cannot.
// Callers hold g_fusion_mutex.
void apply_profile_live_locked() {
    if (g_filter != nullptr) {
        (void)g_filter->set_config(g_filter_config);
    }
    if (g_turntable != nullptr) {
        g_turntable->set_config(g_turntable_config);
    }
    if (g_fusion != nullptr) {
        g_fusion->set_object_mask_config(g_object_mask_config);
        g_fusion->set_min_observation_count(g_options.min_observation_count);
    }
    update_filter_max_dist_locked();
}

// [resolved size, min distance mm, max distance mm, target mm, volume
// radius mm, voxel mm, requested size, requested lighting] for the platform
// guidance line and for restoring the UI after a screen re-entry (the native
// session outlives the Compose screen). Callers hold g_fusion_mutex.
jlongArray profile_info_array(JNIEnv* env) {
    const auto mm = [](float meters) {
        return static_cast<jlong>(std::lround(static_cast<double>(meters) * 1000.0));
    };
    const jlong info[8] = {
        static_cast<jlong>(static_cast<int>(g_profile.resolved)),
        mm(g_profile.distance.min_m),
        mm(g_profile.distance.max_m),
        mm(g_profile.distance.target_m),
        mm(g_profile.volume_radius_m),
        mm(g_profile.voxel_size_m),
        static_cast<jlong>(static_cast<int>(g_profile_request.size)),
        static_cast<jlong>(static_cast<int>(g_profile_request.lighting)),
    };
    jlongArray out = env->NewLongArray(8);
    if (out == nullptr) {
        return nullptr;
    }
    env->SetLongArrayRegion(out, 0, 8, info);
    return out;
}

// Rebuilds the whole session from the stored frames with the current
// globals. Used by scanReprocess and by a profile change that moves the TSDF
// lattice (voxel size / depth window). Callers hold g_fusion_mutex.
jint rebuild_session_locked() {
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 4});
    }
    // A replay needs the stored frames. If the 200 MiB buffer overflowed, a
    // rebuild would silently replace a non-empty cloud with a partial one;
    // refuse instead (the UI offers the raw scan as-is).
    if (g_frames_dropped != 0 && g_fusion->frames_fused() != 0) {
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 6});
    }
    auto* neu = new (std::nothrow) camlidar::capture::FusionStage(g_options);
    if (neu == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 3});
    }
    neu->set_object_mask_config(g_object_mask_config);
    auto* neu_filter =
        new (std::nothrow) camlidar::capture::DepthFilterStage(g_filter_config);
    if (neu_filter == nullptr) {
        delete neu;
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 4});
    }
    auto* neu_turntable =
        new (std::nothrow) camlidar::capture::TurntableStage(g_turntable_config);
    if (neu_turntable == nullptr) {
        delete neu;
        delete neu_filter;
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 5});
    }
    auto clip = neu->set_volume_clip(g_volume);
    if (!clip) {
        delete neu;
        delete neu_filter;
        delete neu_turntable;
        return error_code(clip.error());
    }
    if (g_object_seed.has_value()) {
        neu->set_object_seed(*g_object_seed);
    }
    delete g_filter;
    g_filter = neu_filter;
    delete g_turntable;
    g_turntable = neu_turntable;
    delete g_fusion;
    g_fusion = neu;
    for (const auto& frame : g_frames) {
        // Replay through the depth filter and turntable exactly like live
        // capture.
        auto status = g_filter->process_chunk(camlidar::pipeline::ChunkView{
            reinterpret_cast<const std::byte*>(frame.data()),
            frame.size(),
            0,
            1,
        });
        if (!status) {
            return error_code(status.error());
        }
        auto turned = g_turntable->process_chunk(camlidar::pipeline::ChunkView{
            reinterpret_cast<const std::byte*>(g_filter->filtered_bytes().data()),
            g_filter->filtered_bytes().size(),
            0,
            1,
        });
        if (!turned) {
            return error_code(turned.error());
        }
        static_cast<void>(g_filter->take_filtered_bytes());
        auto fused = g_fusion->process_chunk(camlidar::pipeline::ChunkView{
            reinterpret_cast<const std::byte*>(g_turntable->output().data()),
            g_turntable->output().size(),
            0,
            1,
        });
        if (!fused) {
            return error_code(fused.error());
        }
        static_cast<void>(g_turntable->take_output());
    }
    return ok();
}

}  // namespace

extern "C" {

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanStart(JNIEnv* /*env*/, jobject /*thiz*/,
                                               jlong total_ram_bytes) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion != nullptr) {
        delete g_fusion;
        g_fusion = nullptr;
    }
    if (total_ram_bytes > 0) {
        camlidar::memory::global_memory_budget().set_total_ram_bytes(
            static_cast<std::uint64_t>(total_ram_bytes));
    }

    // v0.1.29: every stage is built from the resolved scan profile (Auto /
    // Small / Medium / Large + lighting). Defaults are Auto -> Medium:
    // 8 mm voxels, 2.5 m ceiling, 0.6 m auto-centre sphere. Kotlin resolves
    // Auto from the measured working distance before the first fused frame.
    apply_profile_globals_locked();
    const camlidar::capture::FusionOptions options = g_options;
    clear_stored_frames();
    clear_keyframe_track_locked();
    reset_mesh_edit_locked();
    if (g_filter != nullptr) {
        delete g_filter;
        g_filter = nullptr;
    }
    if (g_turntable != nullptr) {
        delete g_turntable;
        g_turntable = nullptr;
    }
    g_turntable = new (std::nothrow) camlidar::capture::TurntableStage(g_turntable_config);
    if (g_turntable == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 2});
    }
    g_filter = new (std::nothrow) camlidar::capture::DepthFilterStage(g_filter_config);
    if (g_filter == nullptr) {
        delete g_turntable;
        g_turntable = nullptr;
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 1});
    }
    g_fusion = new (std::nothrow) camlidar::capture::FusionStage(options);
    if (g_fusion == nullptr) {
        delete g_filter;
        g_filter = nullptr;
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 0});
    }
    auto clip = g_fusion->set_volume_clip(g_volume);
    if (!clip) {
        delete g_fusion;
        g_fusion = nullptr;
        return error_code(clip.error());
    }
    g_fusion->set_object_mask_config(g_object_mask_config);
    apply_object_seed_locked();
    g_max_cloud_points = 0;
    const std::uint64_t budget =
        camlidar::memory::global_memory_budget().budget_bytes();
    if (budget > 0) {
        // Map the byte budget to TSDF blocks: one block = 4096 voxels of
        // (4 B sdf + 2 B weight + 2 B obs) = 32 KiB, plus ~50% meshing
        // scratch.
        const std::uint64_t bytes_per_block =
            static_cast<std::uint64_t>(kTsdfBlockVoxels) * 8 * 3 / 2;
        g_max_cloud_points =
            static_cast<std::size_t>(budget / bytes_per_block);
    }
    return ok();
}

JNIEXPORT void JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanStop(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    delete g_fusion;
    g_fusion = nullptr;
    delete g_filter;
    g_filter = nullptr;
    delete g_turntable;
    g_turntable = nullptr;
}

JNIEXPORT void JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanReset(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    delete g_fusion;
    g_fusion = nullptr;
    delete g_filter;
    g_filter = nullptr;
    delete g_turntable;
    g_turntable = nullptr;
    g_object_seed.reset();
    g_max_cloud_points = 0;
    g_last_error = 0;
    clear_stored_frames();
    clear_keyframe_track_locked();
}

// Feeds one CDF3-encoded frame (F2.8) into the depth filter; the emitted
// CDF2 feeds the fusion stage. Returns a CoreError code; scanGetLastError
// returns the same value for the status line.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanAddFrame(JNIEnv* env, jobject /*thiz*/,
                                                  jbyteArray frame_bytes, jint length) {
    if (frame_bytes == nullptr || length <= 0) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 0});
    }
    const jsize available = env->GetArrayLength(frame_bytes);
    const jint n = length <= available ? length : available;
    std::vector<jbyte> bytes(static_cast<std::size_t>(n));
    env->GetByteArrayRegion(frame_bytes, 0, n, bytes.data());
    // Pointer checks belong under the mutex: a null-check racing scanReset
    // from the main thread is formally a data race (UB).
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr || g_filter == nullptr || g_turntable == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 1});
    }

    // F5.6 [F2.8]: narrow the range ceiling from this frame's camera pose
    // before the filter runs. A malformed header skips the pose narrow and
    // surfaces as a filter error below.
    {
        const std::uint8_t* raw = reinterpret_cast<const std::uint8_t*>(bytes.data());
        if (n >= camlidar::capture::kFrameHeaderBytes &&
            std::memcmp(raw, camlidar::capture::kCdf3Magic.data(),
                        camlidar::capture::kCdf3Magic.size()) == 0) {
            auto cdf3 = camlidar::capture::peek_cdf3_header(raw, static_cast<std::size_t>(n));
            if (cdf3.is_ok()) {
                update_filter_max_dist_for_pose_locked(
                    cdf3.value().header.camera_pose.translation);
            }
        }
    }

    // Budget cap: stop integrating before the volume outgrows the memory
    // budget; the caller surfaces OutOfMemory through the status line.
    if (g_max_cloud_points != 0 &&
        g_fusion->volume_block_count() >= g_max_cloud_points) {
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 2});
    }
    maybe_store_frame(reinterpret_cast<const std::uint8_t*>(bytes.data()),
                      static_cast<std::size_t>(n));
    auto status = g_filter->process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(bytes.data()),
        static_cast<std::size_t>(n),
        0,
        1,
    });
    if (!status) {
        return error_code(status.error());
    }
    // Turntable pose rewrite (no-op pass-through when disabled) between the
    // filter's CDF2 output and the fusion stage.
    auto turned = g_turntable->process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(g_filter->filtered_bytes().data()),
        g_filter->filtered_bytes().size(),
        0,
        1,
    });
    if (!turned) {
        return error_code(turned.error());
    }
    static_cast<void>(g_filter->take_filtered_bytes());
    auto fused = g_fusion->process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(g_turntable->output().data()),
        g_turntable->output().size(),
        0,
        1,
    });
    if (!fused) {
        return error_code(fused.error());
    }
    static_cast<void>(g_turntable->take_output());
    return ok();
}

// [frames_fused, mesh vertices, mesh triangles, gate share permille,
//  keyframes stored] or null before scanStart. Gate share = surface
// cells the RC2 observation gate suppressed, permille of all observed
// cells (the meshing candidate set). Keyframes = the v1 track size
// (P1); 0 when the track is disabled.
//
// The mesh counts come from the LAST extraction. Calling point_count()
// here made every stats poll re-run marching tetrahedra over the whole
// volume once a frame landed; the Android loop polls stats every GL
// frame, so that was the dominant CPU/thermal cost of a scan.
// Extraction now happens only on the throttled preview refresh /
// export; these numbers update then.
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanStats(JNIEnv* env, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    const auto& gate = g_fusion->last_gate_stats();
    const jlong gate_permille =
        gate.observed_cells != 0
            ? static_cast<jlong>(gate.gate_suppressed_cells * 1000 /
                                 gate.observed_cells)
            : 0;
    jlong keyframes = 0;
    {
        // The track's own mutex nests after g_fusion_mutex (same order
        // everywhere), so a concurrent scanKeyframeExport cannot dead-lock
        // against the GL-thread stats poll.
        std::lock_guard<std::mutex> kf_lock(g_keyframe_mutex);
        keyframes = g_keyframe_track != nullptr
            ? static_cast<jlong>(g_keyframe_track->size())
            : 0;
    }
    const jlong stats[5] = {
        static_cast<jlong>(g_fusion->frames_fused()),
        static_cast<jlong>(g_fusion->cached_vertex_count()),
        static_cast<jlong>(g_fusion->cached_triangle_count()),
        gate_permille,
        keyframes,
    };
    jlongArray out = env->NewLongArray(5);
    env->SetLongArrayRegion(out, 0, 5, stats);
    return out;
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanGetLastError(JNIEnv* /*env*/, jobject /*thiz*/) {
    return g_last_error;
}

// Packed float32 vertex stream [x,y,z,nx,ny,nz] * point_count for the GL
// preview; interleaved so one VBO serves both attributes. Null before
// scanStart; empty array while the cloud is still empty.
JNIEXPORT jfloatArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanMeshVertices(JNIEnv* env, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    const std::size_t count = g_fusion->point_count();
    std::vector<float> packed(count * 6);
    const std::vector<double>& points = g_fusion->points();
    const std::vector<double>& normals = g_fusion->normals();
    for (std::size_t i = 0; i < count; ++i) {
        packed[i * 6 + 0] = static_cast<float>(points[i * 3 + 0]);
        packed[i * 6 + 1] = static_cast<float>(points[i * 3 + 1]);
        packed[i * 6 + 2] = static_cast<float>(points[i * 3 + 2]);
        packed[i * 6 + 3] = static_cast<float>(normals[i * 3 + 0]);
        packed[i * 6 + 4] = static_cast<float>(normals[i * 3 + 1]);
        packed[i * 6 + 5] = static_cast<float>(normals[i * 3 + 2]);
    }
    jfloatArray out = env->NewFloatArray(static_cast<jsize>(packed.size()));
    env->SetFloatArrayRegion(out, 0, static_cast<jsize>(packed.size()), packed.data());
    return out;
}

// Triangle index stream (flat, 3 per face) for the GL preview.
JNIEXPORT jintArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanMeshIndices(JNIEnv* env, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    const std::vector<std::uint32_t>& tris = g_fusion->triangles();
    jintArray out = env->NewIntArray(static_cast<jsize>(tris.size()));
    if (!tris.empty()) {
        std::vector<jint> indices(tris.size());
        for (std::size_t i = 0; i < tris.size(); ++i) {
            indices[i] = static_cast<jint>(tris[i]);
        }
        env->SetIntArrayRegion(out, 0, static_cast<jsize>(indices.size()), indices.data());
    }
    return out;
}

// Configures the export-edit overlay: crop sphere (only when crop_enabled),
// recenter to the bbox center, uniform scale. InvalidArgument on a
// non-positive/non-finite radius or a non-finite/non-positive scale factor
// with the flag on. Applies from the next viewer read / export; returns a
// CoreError code.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetMeshEdit(
    JNIEnv* /*env*/, jobject /*thiz*/, jboolean crop_enabled, jdouble cx,
    jdouble cy, jdouble cz, jdouble radius, jboolean recenter_enabled,
    jboolean scale_enabled, jdouble scale_factor) {
    if (crop_enabled == JNI_TRUE &&
        (!(radius > 0.0) || !std::isfinite(radius) || !std::isfinite(cx) ||
         !std::isfinite(cy) || !std::isfinite(cz))) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 0});
    }
    if (scale_enabled == JNI_TRUE &&
        (!std::isfinite(scale_factor) || !(scale_factor > 0.0))) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 1});
    }
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    g_mesh_edit.crop_enabled = crop_enabled == JNI_TRUE;
    g_mesh_edit.crop_center[0] = cx;
    g_mesh_edit.crop_center[1] = cy;
    g_mesh_edit.crop_center[2] = cz;
    g_mesh_edit.crop_radius = radius;
    g_mesh_edit.recenter_enabled = recenter_enabled == JNI_TRUE;
    g_mesh_edit.scale_enabled = scale_enabled == JNI_TRUE;
    g_mesh_edit.scale_factor = scale_factor;
    ++g_mesh_edit_version;
    g_edited_valid = false;
    return ok();
}

// [version, cropDroppedTris, recenteredVerts, scaledVerts, editedPoints,
// editedTriangles] for the viewer status; version monotonically grows on
// every edit-config change. Null before scanStart.
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanMeshEditInfo(JNIEnv* env,
                                                      jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    auto refreshed = refresh_edited_cache_locked();
    jlong info[6];
    if (refreshed.code != camlidar::CoreError::None) {
        info[0] = static_cast<jlong>(g_mesh_edit_version);
        info[1] = 0;
        info[2] = 0;
        info[3] = 0;
        info[4] = 0;
        info[5] = 0;
    } else {
        info[0] = static_cast<jlong>(g_mesh_edit_version);
        info[1] = static_cast<jlong>(g_edited_stats.crop_triangles_dropped);
        info[2] = static_cast<jlong>(g_edited_stats.recentered_vertices);
        info[3] = static_cast<jlong>(g_edited_stats.scaled_vertices);
        info[4] = static_cast<jlong>(g_edited_packed.size() / 6);
        info[5] = static_cast<jlong>(g_edited_indices.size() / 3);
    }
    jlongArray out = env->NewLongArray(6);
    if (out == nullptr) {
        return nullptr;
    }
    env->SetLongArrayRegion(out, 0, 6, info);
    return out;
}

// Packed float32 [x,y,z,nx,ny,nz] stream of the EDITED mesh (the exact
// bytes scanExport writes). Null before scanStart; empty while the edited
// mesh is empty.
JNIEXPORT jfloatArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanMeshEditedVertices(JNIEnv* env,
                                                            jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    auto refreshed = refresh_edited_cache_locked();
    if (refreshed.code != camlidar::CoreError::None) {
        return nullptr;
    }
    jfloatArray out =
        env->NewFloatArray(static_cast<jsize>(g_edited_packed.size()));
    if (!g_edited_packed.empty()) {
        env->SetFloatArrayRegion(out, 0,
                                 static_cast<jsize>(g_edited_packed.size()),
                                 g_edited_packed.data());
    }
    return out;
}

// Flat triangle indices (3 per face) of the EDITED mesh.
JNIEXPORT jintArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanMeshEditedIndices(JNIEnv* env,
                                                           jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return nullptr;
    }
    auto refreshed = refresh_edited_cache_locked();
    if (refreshed.code != camlidar::CoreError::None) {
        return nullptr;
    }
    jintArray out =
        env->NewIntArray(static_cast<jsize>(g_edited_indices.size()));
    if (!g_edited_indices.empty()) {
        std::vector<jint> indices(g_edited_indices.size());
        for (std::size_t i = 0; i < g_edited_indices.size(); ++i) {
            indices[i] = static_cast<jint>(g_edited_indices[i]);
        }
        env->SetIntArrayRegion(out, 0, static_cast<jsize>(indices.size()),
                               indices.data());
    }
    return out;
}

// Writes the fused mesh to path (UTF-8). The exporters consult the
// entitlement gate first: no license -> CoreError::LicenseRequired (7).
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanExport(JNIEnv* env, jobject /*thiz*/,
                                                jbyteArray path_bytes, jint format) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 2});
    }
    if (path_bytes == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 0});
    }
    const jsize size = env->GetArrayLength(path_bytes);
    std::vector<char> path(static_cast<std::size_t>(size) + 1, '\0');
    if (size > 0) {
        env->GetByteArrayRegion(path_bytes, 0, size, reinterpret_cast<jbyte*>(path.data()));
    }

    auto built = g_fusion->build_mesh();
    if (!built) {
        return error_code(built.error());
    }
    camlidar::geometry::Mesh mesh = std::move(built.value());
    // The export writes exactly what the viewer shows: the edit overlay
    // (crop/recenter/scale) applies before every writer.
    auto edited = camlidar::capture::MeshEdit::apply(g_mesh_edit, mesh);
    if (!edited) {
        return error_code(edited.error());
    }
    camlidar::export_::ExportOptions options;

    camlidar::Error error{};
    if (format == 0) {
        camlidar::export_::PlyWriter writer;
        auto result = writer.write(mesh, path.data(), options);
        if (!result) {
            error = result.error();
        }
    } else if (format == 1) {
        camlidar::export_::ObjWriter writer;
        auto result = writer.write(mesh, path.data(), options);
        if (!result) {
            error = result.error();
        }
    } else if (format == 2) {
        camlidar::export_::StlWriter writer(camlidar::export_::StlFormat::Binary);
        auto result = writer.write(mesh, path.data(), options);
        if (!result) {
            error = result.error();
        }
    } else {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 1});
    }
    if (error.code != camlidar::CoreError::None) {
        return error_code(error);
    }
    return ok();
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetVolume(JNIEnv* /*env*/, jobject /*thiz*/,
                                                   jboolean enabled, jdouble cx, jdouble cy,
                                                   jdouble cz, jdouble radius) {
    if (enabled == JNI_TRUE) {
        if (!(radius > 0.0) || !std::isfinite(radius) || !std::isfinite(cx) ||
            !std::isfinite(cy) || !std::isfinite(cz)) {
            return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 6});
        }
    }
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 3});
    }
    g_volume.enabled = enabled == JNI_TRUE;
    g_volume.center[0] = cx;
    g_volume.center[1] = cy;
    g_volume.center[2] = cz;
    g_volume.radius = radius;
    auto set = g_fusion->set_volume_clip(g_volume);
    if (!set) {
        return error_code(set.error());
    }
    // F2.9: the components step follows the scan sphere.
    update_cleanup_center_locked();
    // F5.6 [F2.8]: re-derive the filter's range ceiling from the new
    // sphere; the next frame re-narrows it with the actual camera pose.
    update_filter_max_dist_locked();
    return ok();
}

JNIEXPORT jlong JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanFramesStored(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    return static_cast<jlong>(g_frames.size());
}

// Frames the 200 MiB replay buffer refused. Non-zero means stored frames are
// only a prefix of the scan and a rebuild would produce a sparser cloud.
JNIEXPORT jlong JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanFramesDropped(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    return static_cast<jlong>(g_frames_dropped);
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetObjectSeed(JNIEnv* /*env*/, jobject /*thiz*/,
                                                       jdouble sx, jdouble sy,
                                                       jdouble sz) {
    if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz)) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 7});
    }
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 5});
    }
    g_object_seed = Eigen::Vector3d(sx, sy, sz);
    g_fusion->set_object_seed(*g_object_seed);
    // The components step now anchors on the object, not the clip sphere.
    update_cleanup_center_locked();
    return ok();
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanClearObjectSeed(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 6});
    }
    g_object_seed.reset();
    g_fusion->clear_object_seed();
    // Back to the scan sphere anchor.
    update_cleanup_center_locked();
    return ok();
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanReprocess(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    return rebuild_session_locked();
}

// Applies a scan profile: object class (0 auto, 1 small, 2 medium, 3 large),
// lighting (0 normal, 1 low), measured median distance in meters. [rebuild]
// forces a fresh TSDF session; the JNI also rebuilds by itself when the
// profile moves the voxel lattice or the depth window, because those are
// fixed for the lifetime of a FusionStage. Returns
// [resolved, min_mm, max_mm, target_mm, volume_radius_mm, voxel_mm,
// requested_size, requested_lighting] or null on invalid arguments / a failed
// replay (scanGetLastError carries the code).
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetProfile(JNIEnv* env, jobject /*thiz*/,
                                                    jint size, jint lighting,
                                                    jfloat distance_m,
                                                    jboolean rebuild) {
    camlidar::capture::ScanObjectSize object_size;
    camlidar::capture::ScanLighting light;
    if (!camlidar::capture::scan_object_size_from_int(size, &object_size) ||
        !camlidar::capture::scan_lighting_from_int(lighting, &light)) {
        (void)error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 8});
        return nullptr;
    }
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    camlidar::capture::ScanProfileRequest request;
    request.size = object_size;
    request.lighting = light;
    request.distance_m = std::isfinite(distance_m) ? distance_m : 0.0f;
    const camlidar::capture::ScanProfile next =
        camlidar::capture::make_scan_profile(request);

    const bool lattice_moved =
        std::fabs(next.voxel_size_m - g_options.voxel_size) > 1e-6f ||
        std::fabs(next.fusion.min_depth - g_options.min_depth) > 1e-6f ||
        std::fabs(next.fusion.max_depth - g_options.max_depth) > 1e-6f;
    const bool needs_rebuild =
        g_fusion != nullptr && (rebuild == JNI_TRUE || lattice_moved);
    // Refuse a lattice change when the replay buffer overflowed: rebuilding
    // from a partial stream would replace a good cloud with a worse one.
    if (needs_rebuild && g_frames_dropped != 0 && g_fusion->frames_fused() != 0) {
        (void)error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 9});
        return nullptr;
    }

    const camlidar::capture::ScanProfileRequest old_request = g_profile_request;
    const camlidar::capture::ScanProfile old_profile = g_profile;
    const double old_volume_radius = g_volume.radius;
    auto* const old_fusion = g_fusion;

    g_profile_request = request;
    g_profile = next;
    apply_profile_globals_locked();
    if (needs_rebuild) {
        // The replay must already see the preset sphere: shrinking it after
        // the rebuild would leave the old, wider cloud in the volume.
        if (g_volume.enabled) {
            g_volume.radius = static_cast<double>(g_profile.volume_radius_m);
        }
        const jint rc = rebuild_session_locked();
        if (rc != 0) {
            // Allocation failed before the old stages were swapped out:
            // restore the globals so profile info still matches the live
            // session. A failed replay leaves the new (partial) session in
            // place, and the new profile correctly describes it.
            if (g_fusion == old_fusion) {
                g_profile_request = old_request;
                g_profile = old_profile;
                g_volume.radius = old_volume_radius;
                apply_profile_globals_locked();
            }
            return nullptr;
        }
    } else {
        apply_profile_live_locked();
    }
    return profile_info_array(env);
}

// Current profile info without changing anything; same layout as
// scanSetProfile's return value.
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanProfileInfo(JNIEnv* env, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    return profile_info_array(env);
}

// Enables/disables the turntable mode from the next frame. The stored
// frames keep their original camera poses; reprocess replays them through
// the stage with the new mode.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetTurntable(JNIEnv* /*env*/, jobject /*thiz*/,
                                                      jboolean enabled) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    g_turntable_config.enabled = enabled == JNI_TRUE;
    if (g_turntable != nullptr) {
        g_turntable->set_config(g_turntable_config);
    }
    return ok();
}

// ---- P1: .cmlscan v1 keyframe-RGB track ------------------------------------

// Enables/disables keyframe-track collection. The track instance is
// created HERE, not at the next scanStart: the fusion session is
// auto-created on screen entry (resumeSession -> scanStart), which is
// BEFORE the user can flip the toggle - a toggle-armed session must
// collect keyframes from the frames it already fused.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanSetKeyframeTrack(JNIEnv* /*env*/, jobject /*thiz*/,
                                                          jboolean enabled,
                                                          jboolean maxQuality) {
    {
        std::lock_guard<std::mutex> lock(g_fusion_mutex);
        g_keyframe_track_enabled = enabled == JNI_TRUE;
        g_keyframe_max_long_side =
            maxQuality == JNI_TRUE
                ? 0u  // 0 = full resolution (no downscale)
                : camlidar::capture::kKeyframeDefaultMaxLongSide;
    }
    std::lock_guard<std::mutex> lock(g_keyframe_mutex);
    if (g_keyframe_track_enabled) {
        if (g_keyframe_track == nullptr) {
            g_keyframe_track = new (std::nothrow) camlidar::capture::KeyframeTrack(
                camlidar::capture::kKeyframeDefaultCap);
            if (g_keyframe_track == nullptr) {
                return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 8});
            }
        }
    } else {
        delete g_keyframe_track;
        g_keyframe_track = nullptr;
    }
    return ok();
}

// Adds one keyframe record: the encoded JPEG blob plus the frame's pose
// (world->camera, wxyz-first doubles), RGB intrinsics and dimensions.
// Called from the async writer thread; never blocks the GL thread.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanAddKeyframe(JNIEnv* env, jobject /*thiz*/,
                                                     jbyteArray jpeg_bytes,
                                                     jdoubleArray pose_wxyz,
                                                     jdoubleArray intrinsics,
                                                     jint width, jint height,
                                                     jlong timestamp_ns,
                                                     jint stream_index,
                                                     jfloat quality) {
    if (jpeg_bytes == nullptr || pose_wxyz == nullptr || intrinsics == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 0});
    }
    const jsize pose_len = env->GetArrayLength(pose_wxyz);
    const jsize intr_len = env->GetArrayLength(intrinsics);
    if (pose_len < 7 || intr_len < 4) {  // fx, fy, cx, cy
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 1});
    }
    camlidar::capture::KeyframeRecord record;
    record.timestamp_ns = static_cast<std::uint64_t>(timestamp_ns);
    const jsize pose_n = 7;
    jdouble pose[7];
    env->GetDoubleArrayRegion(pose_wxyz, 0, pose_n, pose);
    // Kotlin passes world->camera as (qw, qx, qy, qz, tx, ty, tz).
    record.quat_wxyz[0] = pose[0];
    record.quat_wxyz[1] = pose[1];
    record.quat_wxyz[2] = pose[2];
    record.quat_wxyz[3] = pose[3];
    record.translation[0] = pose[4];
    record.translation[1] = pose[5];
    record.translation[2] = pose[6];
    jdouble intr[4];
    env->GetDoubleArrayRegion(intrinsics, 0, 4, intr);
    record.fx = intr[0];
    record.fy = intr[1];
    record.cx = intr[2];
    record.cy = intr[3];
    record.width = static_cast<std::uint32_t>(width);
    record.height = static_cast<std::uint32_t>(height);
    record.quality = quality;
    record.stream_index = static_cast<std::uint32_t>(stream_index);

    const jsize jpeg_len = env->GetArrayLength(jpeg_bytes);
    record.jpeg.resize(static_cast<std::size_t>(jpeg_len));
    if (jpeg_len > 0) {
        env->GetByteArrayRegion(jpeg_bytes, 0, jpeg_len,
                                reinterpret_cast<jbyte*>(record.jpeg.data()));
    }

    std::lock_guard<std::mutex> lock(g_keyframe_mutex);
    if (g_keyframe_track == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 1});
    }
    auto added = g_keyframe_track->add(std::move(record));
    if (!added) {
        return error_code(added.error());
    }
    return ok();
}

// Serializes the whole track into the archive ZIP entries and appends them
// via the provided writer path (a temp .cmlscan file maintained in Kotlin);
// returns [records, bytes]. Null/zero when the track is empty.
JNIEXPORT jlongArray JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanKeyframeTrackStats(JNIEnv* env,
                                                            jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_keyframe_mutex);
    if (g_keyframe_track == nullptr) {
        return nullptr;
    }
    const jlong stats[2] = {
        static_cast<jlong>(g_keyframe_track->size()),
        static_cast<jlong>(g_keyframe_track->dropped_by_overflow()),
    };
    jlongArray out = env->NewLongArray(2);
    if (out == nullptr) {
        return nullptr;
    }
    env->SetLongArrayRegion(out, 0, 2, stats);
    return out;
}

// Writes the v1 .cmlscan archive at path from the current track:
// cmlscan.json (v1, poses converted to the JSON camera->world convention,
// build_archive_json) + track/NNNNNN.jpg and track/NNNNNN.meta entries
// (spec §4a layout). The device archive carries no images/ entries: the
// reader synthesizes them from the blobs, which keeps the file at ~half
// the size. ZIP_STORED, DOS date 1980-01-01, create_system 3 - the spec's
// determinism rules, matching make_test_cmlscan.py. Call from
// Dispatchers.IO; holds g_keyframe_mutex throughout.
JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanKeyframeExport(JNIEnv* env,
                                                        jobject /*thiz*/,
                                                        jbyteArray path_bytes) {
    if (path_bytes == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 0});
    }
    const jsize size = env->GetArrayLength(path_bytes);
    std::vector<char> path(static_cast<std::size_t>(size) + 1, '\0');
    if (size > 0) {
        env->GetByteArrayRegion(path_bytes, 0, size,
                                reinterpret_cast<jbyte*>(path.data()));
    }
    std::lock_guard<std::mutex> lock(g_keyframe_mutex);
    if (g_keyframe_track == nullptr || g_keyframe_track->size() < 2) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 2});
    }
    auto entries = g_keyframe_track->serialize_entries();
#ifdef CAMLIDAR_APP_VERSION
    const std::string app_version = CAMLIDAR_APP_VERSION;
#else
    const std::string app_version = "dev";
#endif
    const std::string json = g_keyframe_track->build_archive_json(
        "android", app_version, g_keyframe_max_long_side,
        camlidar::capture::kKeyframeDefaultQuality);

    FILE* f = std::fopen(path.data(), "wb");
    if (f == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 3});
    }
    const std::uint32_t dos_time = 0, dos_date = 0x21;  // 1980-01-01
    std::vector<std::uint8_t> cd;
    cd.reserve((entries.size() + 1) * 128);
    std::vector<std::uint8_t> eocd;
    std::uint32_t running = 0;
    const auto emit = [&](const std::string& name,
                          const std::uint8_t* data, std::size_t n) {
        const std::uint32_t crc = crc32_ieee(data, n);
        std::vector<std::uint8_t> local;
        local.reserve(30 + name.size());
        local.insert(local.end(),
                     {0x50, 0x4B, 0x03, 0x04, 20, 0, 0, 0, 0, 0});
        local.push_back(static_cast<std::uint8_t>(dos_time & 0xFF));
        local.push_back(static_cast<std::uint8_t>((dos_time >> 8) & 0xFF));
        local.push_back(static_cast<std::uint8_t>(dos_date & 0xFF));
        local.push_back(static_cast<std::uint8_t>((dos_date >> 8) & 0xFF));
        for (int b = 0; b < 4; ++b) {
            local.push_back(static_cast<std::uint8_t>((crc >> (8 * b)) & 0xFF));
        }
        for (int b = 0; b < 4; ++b) {
            local.push_back(static_cast<std::uint8_t>(
                (static_cast<std::uint32_t>(n) >> (8 * b)) & 0xFF));
        }
        for (int b = 0; b < 4; ++b) {
            local.push_back(static_cast<std::uint8_t>(
                (static_cast<std::uint32_t>(n) >> (8 * b)) & 0xFF));
        }
        local.push_back(static_cast<std::uint8_t>(name.size()));
        local.push_back(0);
        local.insert(local.end(), {0, 0});  // extra field length
        local.insert(local.end(), name.begin(), name.end());
        const std::uint32_t local_offset = running;
        std::fwrite(local.data(), 1, local.size(), f);
        std::fwrite(data, 1, n, f);
        running += static_cast<std::uint32_t>(local.size() + n);

        cd.insert(cd.end(),
                  {0x50, 0x4B, 0x01, 0x02, 20, 0, 20, 0, 0, 0, 0, 0});
        cd.push_back(static_cast<std::uint8_t>(dos_time & 0xFF));
        cd.push_back(static_cast<std::uint8_t>((dos_time >> 8) & 0xFF));
        cd.push_back(static_cast<std::uint8_t>(dos_date & 0xFF));
        cd.push_back(static_cast<std::uint8_t>((dos_date >> 8) & 0xFF));
        for (int b = 0; b < 4; ++b) {
            cd.push_back(static_cast<std::uint8_t>((crc >> (8 * b)) & 0xFF));
        }
        for (int b = 0; b < 4; ++b) {
            cd.push_back(static_cast<std::uint8_t>(
                (static_cast<std::uint32_t>(n) >> (8 * b)) & 0xFF));
        }
        for (int b = 0; b < 4; ++b) {
            cd.push_back(static_cast<std::uint8_t>(
                (static_cast<std::uint32_t>(n) >> (8 * b)) & 0xFF));
        }
        cd.push_back(static_cast<std::uint8_t>(name.size()));
        cd.push_back(0);
        cd.insert(cd.end(), {0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0});
        for (int b = 0; b < 4; ++b) {
            cd.push_back(static_cast<std::uint8_t>((local_offset >> (8 * b)) & 0xFF));
        }
        cd.insert(cd.end(), name.begin(), name.end());
    };

    emit("cmlscan.json", reinterpret_cast<const std::uint8_t*>(json.data()),
         json.size());
    for (const auto& [name, bytes] : entries) {
        emit(name, bytes.data(), bytes.size());
    }

    const std::uint32_t cd_offset = running;
    const std::uint32_t count =
        static_cast<std::uint32_t>(entries.size()) + 1;
    std::fwrite(cd.data(), 1, cd.size(), f);
    running += static_cast<std::uint32_t>(cd.size());
    eocd.insert(eocd.end(), {0x50, 0x4B, 0x05, 0x06, 0, 0, 0, 0});
    // Entries on this disk, then entries in total.
    for (int i = 0; i < 2; ++i) {
        eocd.push_back(static_cast<std::uint8_t>(count & 0xFF));
        eocd.push_back(static_cast<std::uint8_t>((count >> 8) & 0xFF));
    }
    for (int b = 0; b < 4; ++b) {
        eocd.push_back(static_cast<std::uint8_t>(
            ((running - cd_offset) >> (8 * b)) & 0xFF));
    }
    for (int b = 0; b < 4; ++b) {
        eocd.push_back(static_cast<std::uint8_t>((cd_offset >> (8 * b)) & 0xFF));
    }
    eocd.insert(eocd.end(), {0, 0});  // comment length
    std::fwrite(eocd.data(), 1, eocd.size(), f);
    if (std::fclose(f) != 0) {
        return error_code(camlidar::Error{camlidar::CoreError::InvalidArgument, 4});
    }
    return ok();
}

}  // extern "C"
