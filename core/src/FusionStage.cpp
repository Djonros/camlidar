#include "camlidar/capture/FusionStage.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/ScreenSpaceMesher.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/memory/MemoryBudget.h"

namespace camlidar {
namespace capture {

namespace {
// On-disk stage state layout (after the runner block):
//   [0..3]   marker "FST2"
//   [4..7]   format version (2)
//   [8..11]  frames_fused
//   [12..19] last_timestamp_ns
//   [20..27] pending byte count
//   [28..35] point count
//   [36..43] triangle index count (flat, multiple of 3)
//   [44..]   pending bytes, points (f64 xyz), normals (f64 xyz), triangle
//            indices (u32)
constexpr std::array<std::uint8_t, 4> kStateMarker = {'F', 'S', 'T', '2'};
constexpr std::uint32_t kStateVersion = 2;
constexpr std::size_t kMaxPendingBytes = 64u * 1024u * 1024u;    // sanity bound
constexpr std::size_t kMaxCloudPoints = 64u * 1024u * 1024u;     // sanity bound
constexpr std::size_t kMaxTriangleIndices = 192u * 1024u * 1024u;

bool volume_clip_valid(const VolumeClip& clip) noexcept {
    if (!clip.enabled) {
        return true;
    }
    return clip.radius > 0.0 && std::isfinite(clip.radius) &&
           std::isfinite(clip.center[0]) && std::isfinite(clip.center[1]) &&
           std::isfinite(clip.center[2]);
}

// Drops world points outside the sphere. Screen-space meshing then skips
// incomplete quads, so connectivity stays correct without remapping.
void apply_volume_clip(UnprojectedFrame& cloud, const VolumeClip& clip) {
    if (!clip.enabled) {
        return;
    }
    const double r2 = clip.radius * clip.radius;
    const std::size_t n = cloud.point_count();
    std::size_t kept = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = cloud.points[i * 3 + 0] - clip.center[0];
        const double dy = cloud.points[i * 3 + 1] - clip.center[1];
        const double dz = cloud.points[i * 3 + 2] - clip.center[2];
        if (dx * dx + dy * dy + dz * dz > r2) {
            continue;
        }
        if (kept != i) {
            cloud.points[kept * 3 + 0] = cloud.points[i * 3 + 0];
            cloud.points[kept * 3 + 1] = cloud.points[i * 3 + 1];
            cloud.points[kept * 3 + 2] = cloud.points[i * 3 + 2];
            cloud.normals[kept * 3 + 0] = cloud.normals[i * 3 + 0];
            cloud.normals[kept * 3 + 1] = cloud.normals[i * 3 + 1];
            cloud.normals[kept * 3 + 2] = cloud.normals[i * 3 + 2];
            cloud.pixel_indices[kept] = cloud.pixel_indices[i];
            cloud.pixel_xy[kept] = cloud.pixel_xy[i];
        }
        ++kept;
    }
    cloud.points.resize(kept * 3);
    cloud.normals.resize(kept * 3);
    cloud.pixel_indices.resize(kept);
    cloud.pixel_xy.resize(kept);
}
}  // namespace

FusionStage::FusionStage(FusionOptions options) noexcept : options_(options) {}

Result<void, Error> FusionStage::set_volume_clip(VolumeClip clip) noexcept {
    if (!volume_clip_valid(clip)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 5});
    }
    options_.volume_clip = clip;
    return {};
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
                const std::size_t take = std::min(size - offset,
                                                  kFrameHeaderBytes - have);
                pending_.insert(pending_.end(),
                                reinterpret_cast<const std::uint8_t*>(data) + offset,
                                reinterpret_cast<const std::uint8_t*>(data) + offset + take);
                offset += take;
                if (pending_.size() < kFrameHeaderBytes) {
                    return {};  // wait for more bytes
                }
            }

            auto header =
                peek_frame_header(pending_.data(), pending_.size());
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

        // Full frame in pending_: decode pixels, unproject, triangulate.
        auto header =
            peek_frame_header(pending_.data(), pending_.size());
        if (!header) {
            return make_unexpected(header.error());
        }
        const std::size_t pixels =
            static_cast<std::size_t>(header.value().width) * header.value().height;
        std::vector<float> depth(pixels);
        for (std::size_t i = 0; i < pixels; ++i) {
            std::memcpy(&depth[i], pending_.data() + kFrameHeaderBytes + i * sizeof(float),
                        sizeof(float));
        }

        UnprojectOptions unproject_options;
        unproject_options.min_depth = options_.min_depth;
        unproject_options.max_depth = options_.max_depth;
        unproject_options.max_depth_step = options_.max_depth_step;
        auto cloud = DepthUnprojector::unproject(depth.data(), pixels, header.value(),
                                                 unproject_options);
        if (!cloud) {
            return make_unexpected(cloud.error());
        }
        // Per-frame read: a setter racing the next chunk is applied starting
        // with this frame's already-decoded sibling only after this call.
        apply_volume_clip(cloud.value(), options_.volume_clip);

        const std::uint32_t base = static_cast<std::uint32_t>(point_count());
        std::vector<std::uint32_t> frame_triangles;
        auto tri = ScreenSpaceMesher::append_triangles(cloud.value(), base, frame_triangles);
        if (!tri) {
            return make_unexpected(tri.error());
        }

        points_.insert(points_.end(), cloud.value().points.begin(),
                       cloud.value().points.end());
        normals_.insert(normals_.end(), cloud.value().normals.begin(),
                        cloud.value().normals.end());
        triangles_.insert(triangles_.end(), frame_triangles.begin(), frame_triangles.end());
        ++frames_fused_;
        last_timestamp_ns_ = header.value().timestamp_ns;

        pending_.clear();
        current_frame_size_ = 0;
    }
    return {};
}

Result<void, Error> FusionStage::on_pause(pipeline::CheckpointWriter& writer) {
    const std::uint64_t pending_count = static_cast<std::uint64_t>(pending_.size());
    const std::uint64_t points_written = static_cast<std::uint64_t>(point_count());
    const std::uint64_t tri_count = static_cast<std::uint64_t>(triangles_.size());
    auto w0 = writer.write_bytes(kStateMarker.data(), kStateMarker.size());
    auto w1 = writer.write_pod(kStateVersion);
    auto w2 = writer.write_pod(frames_fused_);
    auto w3 = writer.write_pod(last_timestamp_ns_);
    auto w4 = writer.write_pod(pending_count);
    auto w5 = writer.write_pod(points_written);
    auto w6 = writer.write_pod(tri_count);
    if (!w0) return w0;
    if (!w1) return w1;
    if (!w2) return w2;
    if (!w3) return w3;
    if (!w4) return w4;
    if (!w5) return w5;
    if (!w6) return w6;
    if (pending_count != 0) {
        auto w7 = writer.write_bytes(pending_.data(), pending_.size());
        if (!w7) return w7;
    }
    if (points_written != 0) {
        auto w8 = writer.write_bytes(points_.data(), points_.size() * sizeof(double));
        auto w9 = writer.write_bytes(normals_.data(), normals_.size() * sizeof(double));
        if (!w8) return w8;
        if (!w9) return w9;
    }
    if (tri_count != 0) {
        return writer.write_bytes(triangles_.data(),
                                  triangles_.size() * sizeof(std::uint32_t));
    }
    return {};
}

Result<void, Error> FusionStage::on_resume(pipeline::CheckpointReader& reader) {
    std::array<std::uint8_t, 4> marker{};
    std::uint32_t version = 0;
    std::uint32_t frames = 0;
    std::uint64_t last_ts = 0;
    std::uint64_t pending_count = 0;
    std::uint64_t point_count = 0;
    std::uint64_t tri_count = 0;

    auto r1 = reader.read_bytes(marker.data(), marker.size());
    auto r2 = reader.read_pod(version);
    auto r3 = reader.read_pod(frames);
    auto r4 = reader.read_pod(last_ts);
    auto r5 = reader.read_pod(pending_count);
    auto r6 = reader.read_pod(point_count);
    auto r7 = reader.read_pod(tri_count);
    if (!r1) return r1;
    if (!r2) return r2;
    if (!r3) return r3;
    if (!r4) return r4;
    if (!r5) return r5;
    if (!r6) return r6;
    if (!r7) return r7;
    if (std::memcmp(marker.data(), kStateMarker.data(), marker.size()) != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 20});
    }
    if (version != kStateVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 21});
    }
    if (pending_count > kMaxPendingBytes || point_count > kMaxCloudPoints ||
        tri_count > kMaxTriangleIndices || tri_count % 3 != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 22});
    }

    std::vector<std::uint8_t> pending(static_cast<std::size_t>(pending_count));
    if (pending_count != 0) {
        auto r8 = reader.read_bytes(pending.data(), pending.size());
        if (!r8) return r8;
    }
    std::vector<double> points(static_cast<std::size_t>(point_count) * 3);
    std::vector<double> normals(static_cast<std::size_t>(point_count) * 3);
    if (point_count != 0) {
        auto r9 = reader.read_bytes(points.data(), points.size() * sizeof(double));
        auto r10 = reader.read_bytes(normals.data(), normals.size() * sizeof(double));
        if (!r9) return r9;
        if (!r10) return r10;
    }
    std::vector<std::uint32_t> triangles(static_cast<std::size_t>(tri_count));
    if (tri_count != 0) {
        auto r11 = reader.read_bytes(triangles.data(), triangles.size() * sizeof(std::uint32_t));
        if (!r11) return r11;
        // Index bounds: every index must reference a restored point.
        for (const std::uint32_t idx : triangles) {
            if (static_cast<std::size_t>(idx) >= point_count) {
                return make_unexpected(Error{CoreError::CheckpointMismatch, 25});
            }
        }
    }

    pending_ = std::move(pending);
    points_ = std::move(points);
    normals_ = std::move(normals);
    triangles_ = std::move(triangles);
    frames_fused_ = frames;
    last_timestamp_ns_ = last_ts;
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

geometry::Mesh FusionStage::build_mesh() const {
    geometry::Mesh mesh;
    const std::size_t count = point_count();
    mesh.reserve(count, triangles_.size() / 3);
    for (std::size_t i = 0; i < count; ++i) {
        geometry::MeshVertex v;
        v.position = Eigen::Vector3f(static_cast<float>(points_[i * 3 + 0]),
                                     static_cast<float>(points_[i * 3 + 1]),
                                     static_cast<float>(points_[i * 3 + 2]));
        v.normal = Eigen::Vector3f(static_cast<float>(normals_[i * 3 + 0]),
                                   static_cast<float>(normals_[i * 3 + 1]),
                                   static_cast<float>(normals_[i * 3 + 2]));
        mesh.add_vertex(v);
    }
    for (std::size_t t = 0; t < triangles_.size(); t += 3) {
        mesh.add_triangle(triangles_[t + 0], triangles_[t + 1], triangles_[t + 2]);
    }
    // F2.9 post-processing; all flags off leaves the mesh untouched.
    const MeshCleanupConfig& cleanup = options_.cleanup;
    if (cleanup.components_enabled || cleanup.outliers_enabled ||
        cleanup.shells_enabled || cleanup.fins_enabled ||
        (cleanup.smoothing_enabled && cleanup.smoothing_iterations > 0)) {
        (void)MeshCleanup::apply(cleanup, mesh);
    }
    return mesh;
}

}  // namespace capture
}  // namespace camlidar
