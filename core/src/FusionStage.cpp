#include "camlidar/capture/FusionStage.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/memory/MemoryBudget.h"

namespace camlidar {
namespace capture {

namespace {
// On-disk stage state layout (after the runner block):
//   [0..3]   marker "FST3"
//   [4..7]   format version (4: v3 + per-voxel obs count; v3 had sdf+weight
//            only)
//   [8..11]  frames_fused
//   [12..19] last_timestamp_ns
//   [20..27] pending byte count
//   [28..31] voxel size as float32
//   [32..35] truncation distance as float32
//   [36..39] block count
//   [40..43] extraction gate (min_observation_count)
//   [44..]   pending bytes, then per block: packed key (u64), 4096 float32
//            sdf, 4096 uint16 weight, 4096 uint16 obs
constexpr std::array<std::uint8_t, 4> kStateMarker = {'F', 'S', 'T', '3'};
constexpr std::uint32_t kStateVersion = 4;
constexpr std::size_t kMaxPendingBytes = 64u * 1024u * 1024u;    // sanity bound
constexpr std::uint32_t kMaxSerializedBlocks = 65536;
constexpr std::size_t kBlockVoxels = TsdfConfig::kBlockDim * TsdfConfig::kBlockDim *
                                     TsdfConfig::kBlockDim;

bool object_mask_valid(const ObjectMaskConfig& config) noexcept {
    return std::isfinite(config.slope_tolerance) &&
           std::isfinite(config.range_tolerance) &&
           config.slope_tolerance > 0.0f && config.range_tolerance > 0.0f &&
           config.min_pixels > 0;
}

bool volume_clip_valid(const VolumeClip& clip) noexcept {
    if (!clip.enabled) {
        return true;
    }
    return clip.radius > 0.0 && std::isfinite(clip.radius) &&
           std::isfinite(clip.center[0]) && std::isfinite(clip.center[1]) &&
           std::isfinite(clip.center[2]);
}
}  // namespace

FusionStage::FusionStage(FusionOptions options) noexcept
    : options_(options),
      volume_(TsdfConfig{options.voxel_size,
                         options.voxel_size > 0.0f ? 4.0f * options.voxel_size : 0.032f}) {}

Result<void, Error> FusionStage::set_volume_clip(VolumeClip clip) noexcept {
    if (!volume_clip_valid(clip)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 5});
    }
    options_.volume_clip = clip;
    return {};
}

void FusionStage::set_object_seed(const Eigen::Vector3d& seed) noexcept {
    if (!seed.allFinite()) {
        return;  // non-finite tap hits are impossible; ignore silently
    }
    object_seed_ = seed;
}

void FusionStage::clear_object_seed() noexcept {
    object_seed_.reset();
}

void FusionStage::set_object_mask_config(ObjectMaskConfig config) noexcept {
    if (!object_mask_valid(config)) {
        // Fall back to the struct defaults; a bad platform argument must not
        // turn the mask off silently or flood-fill the whole frame.
        config = ObjectMaskConfig{};
    }
    object_mask_config_ = config;
}

Result<pipeline::StageStatus, Error> FusionStage::process_chunk(pipeline::ChunkView chunk) {
    auto consumed = consume_bytes(chunk.data, chunk.size_bytes);
    if (!consumed) {
        return make_unexpected(consumed.error());
    }
    return pipeline::StageStatus::Completed;
}

Result<void, Error> FusionStage::consume_bytes(const std::byte* data, std::size_t size) {
    if (data == nullptr && size != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    std::size_t offset = 0;
    while (offset < size) {
        if (current_frame_size_ == 0) {
            // Need at least the header to learn the frame size.
            const std::size_t have = pending_.size();
            if (have < kFrameHeaderBytes) {
                const std::size_t take = std::min(size - offset, kFrameHeaderBytes - have);
                pending_.insert(pending_.end(),
                                reinterpret_cast<const std::uint8_t*>(data) + offset,
                                reinterpret_cast<const std::uint8_t*>(data) + offset + take);
                offset += take;
                if (pending_.size() < kFrameHeaderBytes) {
                    return {};  // wait for more bytes
                }
            }

            auto header = peek_frame_header(pending_.data(), pending_.size());
            if (!header) {
                return make_unexpected(header.error());
            }
            current_frame_size_ = frame_bytes_size(DepthFrame{header.value(), nullptr, 0});

            // Monotonic timestamp guard (stream ordering).
            if (options_.require_min_timestamp_ns != 0 &&
                header.value().timestamp_ns < last_timestamp_ns_) {
                return make_unexpected(Error{CoreError::InvalidArgument, 4});
            }
        }

        // Copy towards the full frame size.
        const std::size_t need = current_frame_size_ - pending_.size();
        const std::size_t take = std::min(size - offset, need);
        pending_.insert(pending_.end(),
                        reinterpret_cast<const std::uint8_t*>(data) + offset,
                        reinterpret_cast<const std::uint8_t*>(data) + offset + take);
        offset += take;

        if (pending_.size() < current_frame_size_) {
            return {};  // frame still incomplete
        }

        // Full frame in pending_: decode, unproject, integrate.
        auto handled = integrate_frame();
        if (!handled) {
            return handled;
        }
        pending_.clear();
        current_frame_size_ = 0;
    }
    return {};
}

Result<void, Error> FusionStage::integrate_frame() {
    auto header = peek_frame_header(pending_.data(), pending_.size());
    if (!header) {
        return make_unexpected(header.error());
    }
    const std::size_t pixels =
        static_cast<std::size_t>(header.value().width) * header.value().height;
    std::vector<float> depth(pixels);
    for (std::size_t i = 0; i < pixels; ++i) {
        float d;
        std::memcpy(&d, pending_.data() + kFrameHeaderBytes + i * sizeof(float),
                    sizeof(float));
        // Depth validity window (FusionOptions): outside pixels become NaN,
        // the integrator skips them.
        if (std::isfinite(d)) {
            if (options_.min_depth > 0.0f && d < options_.min_depth) {
                d = std::numeric_limits<float>::quiet_NaN();
            } else if (options_.max_depth > 0.0f && d > options_.max_depth) {
                d = std::numeric_limits<float>::quiet_NaN();
            }
        }
        depth[i] = d;
    }

    // Rebuild the object mask for THIS frame from the stored 3D seed: the
    // seed reprojects through the frame pose into the frame's own depth
    // grid. A seed that lands on an invalid depth pixel (hole / out of
    // frame / behind the camera) SKIPS the frame: integrating unmasked
    // would dump the whole static background into the object's volume and
    // swamp the small object.
    std::vector<std::uint8_t> frame_mask;
    const std::uint8_t* mask_ptr = nullptr;
    if (object_seed_.has_value()) {
        const Eigen::Vector4d cam_h = header.value().camera_pose.matrix().inverse() *
                                      Eigen::Vector4d(object_seed_->x(), object_seed_->y(),
                                                      object_seed_->z(), 1.0);
        if (cam_h.z() <= 0.0) {
            return {};
        }
        const double sx = cam_h.x() / cam_h.z() * header.value().intrinsics.fx +
                          header.value().intrinsics.cx;
        const double sy = cam_h.y() / cam_h.z() * header.value().intrinsics.fy +
                          header.value().intrinsics.cy;
        const auto px = static_cast<std::int64_t>(std::floor(sx));
        const auto py = static_cast<std::int64_t>(std::floor(sy));
        if (px < 0 || py < 0 ||
            px >= static_cast<std::int64_t>(header.value().width) ||
            py >= static_cast<std::int64_t>(header.value().height)) {
            return {};
        }
        const std::uint64_t seed_xy =
            (static_cast<std::uint64_t>(px) << 16) |
            static_cast<std::uint64_t>(py);
        auto mask = ObjectMaskBuilder::build(depth.data(), pixels,
                                             header.value().width,
                                             header.value().height, seed_xy,
                                             object_mask_config_);
        if (!mask) {
            return {};
        }
        frame_mask = std::move(mask.value().pixels);
        mask_ptr = frame_mask.data();
    }

    auto integrated = volume_.integrate(depth.data(), pixels, header.value(),
                                        options_.volume_clip, mask_ptr);
    if (!integrated) {
        return make_unexpected(integrated.error());
    }
    extracted_valid_ = false;
    ++frames_fused_;
    last_timestamp_ns_ = header.value().timestamp_ns;
    return {};
}

Result<void, Error> FusionStage::on_pause(pipeline::CheckpointWriter& writer) {
    const std::uint64_t pending_count = static_cast<std::uint64_t>(pending_.size());
    auto w0 = writer.write_bytes(kStateMarker.data(), kStateMarker.size());
    if (!w0) return w0;
    auto w1 = writer.write_pod(kStateVersion);
    if (!w1) return w1;
    auto w2 = writer.write_pod(frames_fused_);
    if (!w2) return w2;
    auto w3 = writer.write_pod(last_timestamp_ns_);
    if (!w3) return w3;
    auto w4 = writer.write_pod(pending_count);
    if (!w4) return w4;
    auto w5 = writer.write_pod(static_cast<float>(volume_.voxel_size()));
    if (!w5) return w5;
    auto w6 = writer.write_pod(static_cast<float>(volume_.truncation_distance()));
    if (!w6) return w6;
    const std::uint32_t block_count = static_cast<std::uint32_t>(volume_.block_count());
    auto w7 = writer.write_pod(block_count);
    if (!w7) return w7;
    auto w8 = writer.write_pod(options_.min_observation_count);
    if (!w8) return w8;
    if (pending_count != 0) {
        auto w9 = writer.write_bytes(pending_.data(), pending_.size());
        if (!w9) return w9;
    }
    for (const std::uint64_t key : volume_.sorted_block_keys()) {
        const float* sdf = volume_.block_sdf(key);
        const std::uint16_t* weight = volume_.block_weight(key);
        const std::uint16_t* obs = volume_.block_obs(key);
        if (sdf == nullptr || weight == nullptr || obs == nullptr) {
            return make_unexpected(Error{CoreError::InvalidArgument, 1});
        }
        auto wk = writer.write_pod(key);
        if (!wk) return wk;
        auto ws = writer.write_bytes(sdf, kBlockVoxels * sizeof(float));
        if (!ws) return ws;
        auto ww = writer.write_bytes(weight, kBlockVoxels * sizeof(std::uint16_t));
        if (!ww) return ww;
        auto wo = writer.write_bytes(obs, kBlockVoxels * sizeof(std::uint16_t));
        if (!wo) return wo;
    }
    return {};
}

Result<void, Error> FusionStage::on_resume(pipeline::CheckpointReader& reader) {
    std::array<std::uint8_t, 4> marker{};
    std::uint32_t version = 0;
    std::uint32_t frames = 0;
    std::uint64_t last_ts = 0;
    std::uint64_t pending_count = 0;
    float voxel_size = 0.0f;
    float truncation = 0.0f;
    std::uint32_t block_count = 0;
    std::uint32_t min_obs = 1;

    auto r0 = reader.read_bytes(marker.data(), marker.size());
    if (!r0) return r0;
    auto r1 = reader.read_pod(version);
    if (!r1) return r1;
    auto r2 = reader.read_pod(frames);
    if (!r2) return r2;
    auto r3 = reader.read_pod(last_ts);
    if (!r3) return r3;
    auto r4 = reader.read_pod(pending_count);
    if (!r4) return r4;
    auto r5 = reader.read_pod(voxel_size);
    if (!r5) return r5;
    auto r6 = reader.read_pod(truncation);
    if (!r6) return r6;
    auto r7 = reader.read_pod(block_count);
    if (!r7) return r7;
    auto r7b = reader.read_pod(min_obs);
    if (!r7b) return r7b;

    if (std::memcmp(marker.data(), kStateMarker.data(), marker.size()) != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 20});
    }
    if (version != kStateVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 21});
    }
    if (pending_count > kMaxPendingBytes || block_count > kMaxSerializedBlocks) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 22});
    }

    std::vector<std::uint8_t> pending(static_cast<std::size_t>(pending_count));
    if (pending_count != 0) {
        auto r8 = reader.read_bytes(pending.data(), pending.size());
        if (!r8) return r8;
    }
    pending_ = std::move(pending);
    frames_fused_ = frames;
    last_timestamp_ns_ = last_ts;
    options_.min_observation_count = min_obs == 0 ? 1 : min_obs;

    // Restore the volume (config is sanitized by the TsdfVolume constructor)
    // and the blocks, voxel by voxel for weight>0 entries.
    volume_ = TsdfVolume(TsdfConfig{voxel_size, truncation});
    for (std::uint32_t b = 0; b < block_count; ++b) {
        std::uint64_t key = 0;
        auto rk = reader.read_pod(key);
        if (!rk) return rk;
        std::array<float, kBlockVoxels> sdf{};
        auto rs = reader.read_bytes(sdf.data(), kBlockVoxels * sizeof(float));
        if (!rs) return rs;
        std::array<std::uint16_t, kBlockVoxels> weight{};
        auto rw = reader.read_bytes(weight.data(), kBlockVoxels * sizeof(std::uint16_t));
        if (!rw) return rw;
        std::array<std::uint16_t, kBlockVoxels> obs{};
        auto ro = reader.read_bytes(obs.data(), kBlockVoxels * sizeof(std::uint16_t));
        if (!ro) return ro;
        for (std::size_t v = 0; v < kBlockVoxels; ++v) {
            if (weight[v] != 0) {
                auto set = volume_.set_voxel_serialized(key, static_cast<std::uint32_t>(v),
                                                        sdf[v], weight[v], obs[v]);
                if (!set) {
                    return set;
                }
            }
        }
    }
    extracted_valid_ = false;
    current_frame_size_ = 0;
    if (pending_.size() >= kFrameHeaderBytes) {
        auto header = peek_frame_header(pending_.data(), pending_.size());
        if (!header) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 23});
        }
        current_frame_size_ = frame_bytes_size(DepthFrame{header.value(), nullptr, 0});
        if (current_frame_size_ < pending_.size()) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 24});
        }
    }
    return {};
}

Result<geometry::Mesh, Error> FusionStage::build_mesh() {
    if (!extracted_valid_) {
        auto extracted = SurfaceExtractor::extract(
            volume_, SurfaceExtractorConfig{options_.min_observation_count},
            &gate_stats_);
        if (!extracted) {
            return extracted;
        }
        extracted_mesh_ = std::move(extracted.value());
        cached_vertex_count_ = extracted_mesh_.vertex_count();
        cached_triangle_count_ = extracted_mesh_.triangle_count();
        extracted_for_frames_ = frames_fused_;
        extracted_valid_ = true;
        points_.clear();
        normals_.clear();
        triangles_.clear();
    }
    geometry::Mesh mesh = extracted_mesh_;
    // F2.9 post-processing; all flags off leaves the mesh untouched.
    const MeshCleanupConfig& cleanup = options_.cleanup;
    if (cleanup.components_enabled || cleanup.outliers_enabled ||
        cleanup.shells_enabled || cleanup.fins_enabled ||
        (cleanup.holes_enabled && cleanup.max_hole_boundary_edges > 0) ||
        (cleanup.smoothing_enabled && cleanup.smoothing_iterations > 0)) {
        (void)MeshCleanup::apply(cleanup, mesh);
    }
    return mesh;
}

const std::vector<double>& FusionStage::points() noexcept {
    refresh_extraction_locked();
    return points_;
}

const std::vector<double>& FusionStage::normals() noexcept {
    refresh_extraction_locked();
    return normals_;
}

const std::vector<std::uint32_t>& FusionStage::triangles() noexcept {
    refresh_extraction_locked();
    return triangles_;
}

std::size_t FusionStage::point_count() noexcept {
    refresh_extraction_locked();
    return points_.size() / 3;
}

std::size_t FusionStage::triangle_count() noexcept {
    refresh_extraction_locked();
    return triangles_.size() / 3;
}

void FusionStage::refresh_extraction_locked() noexcept {
    if (extracted_valid_ && extracted_for_frames_ == frames_fused_ &&
        !points_.empty() == (extracted_mesh_.vertex_count() != 0)) {
        return;
    }
    auto extracted = SurfaceExtractor::extract(
        volume_, SurfaceExtractorConfig{options_.min_observation_count},
        &gate_stats_);
    if (!extracted) {
        // Leave the previous arrays; the caller sees stale/empty data and
        // the next build_mesh() surfaces the error.
        return;
    }
    extracted_mesh_ = std::move(extracted.value());
    cached_vertex_count_ = extracted_mesh_.vertex_count();
    cached_triangle_count_ = extracted_mesh_.triangle_count();
    extracted_for_frames_ = frames_fused_;
    extracted_valid_ = true;

    points_.clear();
    normals_.clear();
    points_.reserve(extracted_mesh_.vertex_count() * 3);
    normals_.reserve(extracted_mesh_.vertex_count() * 3);
    for (std::size_t i = 0; i < extracted_mesh_.vertex_count(); ++i) {
        const auto& v = extracted_mesh_.vertices()[i];
        points_.push_back(static_cast<double>(v.position.x()));
        points_.push_back(static_cast<double>(v.position.y()));
        points_.push_back(static_cast<double>(v.position.z()));
        normals_.push_back(static_cast<double>(v.normal.x()));
        normals_.push_back(static_cast<double>(v.normal.y()));
        normals_.push_back(static_cast<double>(v.normal.z()));
    }
    triangles_.clear();
    const std::size_t index_count = extracted_mesh_.triangle_count() * 3;
    if (index_count != 0) {
        triangles_.assign(extracted_mesh_.indices(), extracted_mesh_.indices() + index_count);
    }
}

}  // namespace capture
}  // namespace camlidar
