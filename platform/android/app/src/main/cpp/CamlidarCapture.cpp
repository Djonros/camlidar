#include <jni.h>

#include <array>
#include <cmath>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "camlidar/capture/DepthFilterStage.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/MeshEdit.h"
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

// Scan-size adaptation (quality presets): derives the preset from the
// effective scan extent and applies it to both live stages and the stored
// configs (so scanReprocess rebuilds with the same values).
//   - Object mode (seed set, clip off): the true object size is unknown at
//     runtime, so the gate drops to the Small preset: a fixed 8-ray gate on
//     a hand-held object suppressed most of its surface - the mesh came out
//     ragged everywhere except the "large object" volume setting, where the
//     per-voxel ray overlap happens to reach 8 anyway.
//   - Sphere mode: preset_for_radius(radius) scales the gate and the
//     temporal-median bypass speed together.
// The volume keeps every integrated voxel, so retuning mid-scan only
// changes which cells the next extraction meshes - no data loss.
// Callers hold g_fusion_mutex.
void apply_quality_preset_locked() {
    camlidar::capture::QualityPreset preset;
    if (g_object_seed.has_value() && !g_volume.enabled) {
        // Object mode: the true object size is unknown, bias small.
        preset = camlidar::capture::QualityPreset::Small;
    } else {
        preset = camlidar::capture::preset_for_radius(g_volume.radius);
    }
    const std::uint32_t gate = camlidar::capture::min_observations_for(preset);
    g_options.min_observation_count = gate;
    if (g_fusion != nullptr) {
        g_fusion->set_min_observation_count(gate);
    }
    g_filter_config.temporal_max_speed_mps =
        camlidar::capture::temporal_max_speed_for(preset);
    if (g_filter != nullptr) {
        static_cast<void>(g_filter->set_config(g_filter_config));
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

// Updates the per-frame range ceiling from the volume sphere (F5.6
// [F2.8]): max_dist = dist(camera, center) + radius + margin, clamped to
// the app ceiling. Disabled volume restores the plain ceiling. Callers
// hold g_fusion_mutex.
void update_filter_max_dist_locked() {
    if (g_filter == nullptr) {
        return;
    }
    double max_dist = static_cast<double>(kAppMaxDepthM);
    if (g_volume.enabled) {
        // The pose is not known here (it arrives per frame): use the sphere
        // center distance plus radius from the origin as a conservative
        // base; scanAddFrame re-narrows with the real camera distance.
        const double d0 = std::sqrt(g_volume.center[0] * g_volume.center[0] +
                                    g_volume.center[1] * g_volume.center[1] +
                                    g_volume.center[2] * g_volume.center[2]);
        max_dist = d0 + g_volume.radius + kVolumeMaxDistMarginM;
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
    double max_dist = static_cast<double>(kAppMaxDepthM);
    if (g_volume.enabled) {
        const double dx = g_volume.center[0] - camera_translation.x();
        const double dy = g_volume.center[1] - camera_translation.y();
        const double dz = g_volume.center[2] - camera_translation.z();
        max_dist = std::sqrt(dx * dx + dy * dy + dz * dz) + g_volume.radius +
                   kVolumeMaxDistMarginM;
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

    // Depth validity window mirrors ARCore guidance (developer guide):
    // 0.3..8.0 m keeps depth-from-motion noise out of the mesh. max_depth_step
    // is legacy (v0.1.17 screen-space meshing); the TSDF integration ignores
    // it, kept for compatibility.
    camlidar::capture::FusionOptions options;
    options.min_depth = 0.3f;
    options.max_depth = kAppMaxDepthM;
    options.max_depth_step = 0.35f;
    // TSDF voxel size: 8 mm. A 64 mm cube of mesh detail; ~2 mm surface
    // accuracy from multi-view averaging. Fits the memory budget: a full
    // 1 m^3 scan sphere is ~2M observed voxels (~12 MB sdf+weight).
    options.voxel_size = 0.008f;
    // Extraction gate: a surface cell meshes only after N integrating rays
    // observed every corner (RC2). Replaces the old weight>=25 peripheral
    // gate: the observation count is the real number of measurements, not
    // a confidence proxy. N follows the scan-size quality preset - a fixed
    // 8 was unreachable for small volumes (ragged, hole-ridden mesh) while
    // large volumes overlap enough to hit it; apply_quality_preset_locked()
    // retunes both live stages and g_options from the clip radius / object
    // seed right below. The value here is only the pre-retune starting
    // point (Medium).
    options.min_observation_count = camlidar::capture::min_observations_for(
        camlidar::capture::QualityPreset::Medium);
    // F2.9 cleanup, every step on for the live build. The components step
    // keeps the mesh piece holding the scan sphere center; outliers drop
    // vertices 2 sigma past the mean neighbour distance; fins/shells remove
    // the screen-space meshing artifacts; smoothing runs 2 masked passes.
    options.cleanup.components_enabled = true;
    options.cleanup.center[0] = g_volume.center[0];
    options.cleanup.center[1] = g_volume.center[1];
    options.cleanup.center[2] = g_volume.center[2];
    options.cleanup.min_component_area = 0.0005;
    options.cleanup.outliers_enabled = true;
    options.cleanup.outlier_neighbors = 16;
    options.cleanup.outlier_sigma_factor = 2.0;
    options.cleanup.fins_enabled = true;
    options.cleanup.max_aspect_ratio = 20.0;
    options.cleanup.shells_enabled = true;
    options.cleanup.min_shell_thickness = 0.002;
    // Small-hole fill: TSDF voxel drops leave a lattice of sub-decimeter
    // boundary loops; merged drop clusters routinely exceed 64 edges and
    // stayed open (dark see-through blobs), 128 caps a patch at ~1 m
    // perimeter while the interior-hole gate still rejects silhouettes.
    options.cleanup.holes_enabled = true;
    options.cleanup.max_hole_boundary_edges = 128;
    options.cleanup.smoothing_enabled = true;
    // 4 passes: 2 left visible voxel-lattice facets on fused surfaces;
    // the dihedral mask still pins sharp edges.
    options.cleanup.smoothing_iterations = 4;
    options.cleanup.max_dihedral_deg = 60.0;
    g_options = options;
    update_cleanup_center_locked();
    // F2.8 temporal median (opt-in): the live laptop scan came out mushy
    // under depth-from-motion noise; averaging 3 raw frames cancels the
    // flicker. The bypass speed follows the scan-size preset (see
    // apply_quality_preset_locked): 0.5 m/s cut the median off during
    // almost every normal pan, leaving single-frame noise in the fusion -
    // one of the sources of the ragged mesh.
    g_filter_config.temporal_median_enabled = true;
    apply_quality_preset_locked();
    clear_stored_frames();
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

// [frames_fused, point_count, triangle_count, gate share permille] or null
// before scanStart. Gate share = surface cells the RC2 observation gate
// suppressed, permille of all observed cells (the meshing candidate set).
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
    const jlong stats[4] = {
        static_cast<jlong>(g_fusion->frames_fused()),
        static_cast<jlong>(g_fusion->point_count()),
        static_cast<jlong>(g_fusion->triangle_count()),
        gate_permille,
    };
    jlongArray out = env->NewLongArray(4);
    env->SetLongArrayRegion(out, 0, 4, stats);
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
    // Scan-size adaptation: the observation gate and the temporal-median
    // bypass speed follow the new radius (mid-scan retune; already fused
    // voxels are untouched, only the next extraction changes).
    apply_quality_preset_locked();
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
    // Object mode relaxes the gate to the Small preset (see
    // apply_quality_preset_locked).
    apply_quality_preset_locked();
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
    // Gate follows the clip sphere radius again (no seed override).
    apply_quality_preset_locked();
    return ok();
}

JNIEXPORT jint JNICALL
Java_ru_camlidar_app_CamlidarCapture_scanReprocess(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_fusion_mutex);
    if (g_fusion == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::Cancelled, 4});
    }
    auto* neu = new (std::nothrow) camlidar::capture::FusionStage(g_options);
    if (neu == nullptr) {
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 3});
    }
    auto* neu_filter = new (std::nothrow) camlidar::capture::DepthFilterStage(g_filter_config);
    if (neu_filter == nullptr) {
        delete neu;
        return error_code(camlidar::Error{camlidar::CoreError::OutOfMemory, 4});
    }
    auto* neu_turntable = new (std::nothrow) camlidar::capture::TurntableStage(g_turntable_config);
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

}  // extern "C"
