#include "camlidar/capture/FusionStage.h"

#include <algorithm>
#include <cstring>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

namespace {
// On-disk stage state layout (after the runner block):
//   [0..3]   marker "FST1"
//   [4..7]   format version (1)
//   [8..11]  frames_fused
//   [12..19] last_timestamp_ns
//   [20..27] pending byte count
//   [28..]   pending bytes (partial frame prefix)
constexpr std::array<std::uint8_t, 4> kStateMarker = {'F', 'S', 'T', '1'};
constexpr std::uint32_t kStateVersion = 1;
constexpr std::size_t kStateFixedBytes = 28;
constexpr std::size_t kMaxPendingBytes = 64u * 1024u * 1024u;  // sanity bound
}  // namespace

FusionStage::FusionStage(FusionOptions options) noexcept : options_(options) {}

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

        // Full frame in pending_: decode pixels and fuse.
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
        auto cloud = DepthUnprojector::unproject(depth.data(), pixels, header.value(),
                                                 unproject_options);
        if (!cloud) {
            return make_unexpected(cloud.error());
        }
        points_.insert(points_.end(), cloud.value().points.begin(),
                       cloud.value().points.end());
        ++frames_fused_;
        last_timestamp_ns_ = header.value().timestamp_ns;

        pending_.clear();
        current_frame_size_ = 0;
    }
    return {};
}

Result<void, Error> FusionStage::on_pause(pipeline::CheckpointWriter& writer) {
    const std::uint32_t pending_count = static_cast<std::uint32_t>(pending_.size());
    auto w1 = writer.write_bytes(kStateMarker.data(), kStateMarker.size());
    auto w2 = writer.write_pod(kStateVersion);
    auto w3 = writer.write_pod(frames_fused_);
    auto w4 = writer.write_pod(last_timestamp_ns_);
    auto w5 = writer.write_pod(pending_count);
    if (!w1) return w1;
    if (!w2) return w2;
    if (!w3) return w3;
    if (!w4) return w4;
    if (!w5) return w5;
    if (pending_count != 0) {
        return writer.write_bytes(pending_.data(), pending_.size());
    }
    return {};
}

Result<void, Error> FusionStage::on_resume(pipeline::CheckpointReader& reader) {
    std::array<std::uint8_t, 4> marker{};
    std::uint32_t version = 0;
    std::uint32_t frames = 0;
    std::uint64_t last_ts = 0;
    std::uint32_t pending_count = 0;

    auto r1 = reader.read_bytes(marker.data(), marker.size());
    auto r2 = reader.read_pod(version);
    auto r3 = reader.read_pod(frames);
    auto r4 = reader.read_pod(last_ts);
    auto r5 = reader.read_pod(pending_count);
    if (!r1) return r1;
    if (!r2) return r2;
    if (!r3) return r3;
    if (!r4) return r4;
    if (!r5) return r5;
    if (std::memcmp(marker.data(), kStateMarker.data(), marker.size()) != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 20});
    }
    if (version != kStateVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 21});
    }
    if (pending_count > kMaxPendingBytes) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 22});
    }

    std::vector<std::uint8_t> pending(pending_count);
    if (pending_count != 0) {
        auto r6 = reader.read_bytes(pending.data(), pending.size());
        if (!r6) {
            return r6;
        }
    }

    pending_ = std::move(pending);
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
    const std::size_t count = points_.size() / 3;
    mesh.reserve(count, count);
    for (std::size_t i = 0; i < count; ++i) {
        geometry::MeshVertex v;
        v.position = Eigen::Vector3f(static_cast<float>(points_[i * 3 + 0]),
                                     static_cast<float>(points_[i * 3 + 1]),
                                     static_cast<float>(points_[i * 3 + 2]));
        // Normal along the camera ray is unknown post-unprojection; surfel
        // normals land with the meshing increment. Zero normals are valid
        // PLY/OBJ content.
        v.normal = Eigen::Vector3f::Zero();
        mesh.add_vertex(v);
        // Degenerate triangle keeps face counts aligned with vertex counts
        // for existing exporters.
        const geometry::Mesh::Index idx = static_cast<geometry::Mesh::Index>(i);
        mesh.add_triangle(idx, idx, idx);
    }
    return mesh;
}

}  // namespace capture
}  // namespace camlidar
