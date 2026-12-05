#pragma once

// Fusion pipeline stage (docs/architecture.md): consumes a CDF1 frame
// stream (capture/FrameCodec) through the chunked pipeline contract
// (pipeline/IPipelineStage), unprojects each frame to a world-space point
// cloud (capture/DepthUnprojector) and merges points into a Mesh as
// surfels: one vertex per accepted point, normal from the sensor ray,
// one degenerate triangle per point so existing exporters work unchanged.
//
// Chunking: frames may straddle chunk boundaries; the stage buffers partial
// bytes and only decodes complete frames. The canonical byte stream is
// therefore "concatenation of encode_frame_bytes() outputs" - the same
// bytes whether or not chunk borders align with frame borders.
//
// Pause/resume: on_pause/on_resume persist the partial-frame buffer and
// counters with a format marker and bounds checks; mismatched state
// returns CheckpointMismatch (PipelineRunner contract).
//
// Determinism: points are appended in stream order; identical frame
// streams yield bit-identical meshes on every platform.

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/DepthUnprojector.h"
#include "camlidar/geometry/Mesh.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace capture {

struct FusionOptions {
    // Depth validity window in meters (pixel filter before unprojection).
    float min_depth = 0.0f;
    float max_depth = 0.0f;
    // Drop frames whose header timestamp is older than the accepted one
    // (monotonic stream guard; 0 disables).
    std::uint64_t require_min_timestamp_ns = 0;
};

class FusionStage final : public pipeline::IPipelineStage {
public:
    // Stable stage id for checkpoints ("FUS1" as u32).
    static constexpr std::uint32_t kStageTypeId = 0x31535546u;

    explicit FusionStage(FusionOptions options) noexcept;

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept override {
        return kStageTypeId;
    }

    [[nodiscard]] Result<pipeline::StageStatus, Error> process_chunk(
        pipeline::ChunkView chunk) override;

    [[nodiscard]] Result<void, Error> on_pause(pipeline::CheckpointWriter& writer) override;
    [[nodiscard]] Result<void, Error> on_resume(pipeline::CheckpointReader& reader) override;

    // Accumulated cloud; grows monotonically in stream order.
    [[nodiscard]] const std::vector<double>& points() const noexcept { return points_; }
    [[nodiscard]] std::size_t point_count() const noexcept { return points_.size() / 3; }
    [[nodiscard]] std::uint32_t frames_fused() const noexcept { return frames_fused_; }

    // Builds a surfel Mesh from the accumulated cloud (fresh allocation on
    // every call; the stage keeps ownership of nothing it lends).
    [[nodiscard]] geometry::Mesh build_mesh() const;

private:
    // Feeds raw bytes through the frame splitter; returns the error of the
    // first malformed frame, if any.
    [[nodiscard]] Result<void, Error> consume_bytes(const std::byte* data, std::size_t size);

    FusionOptions options_;

    // Frame splitter state.
    std::vector<std::uint8_t> pending_;  // partial frame bytes across chunks
    std::size_t current_frame_size_ = 0; // 0 = header not yet seen

    // Fusion state.
    std::vector<double> points_;
    std::uint32_t frames_fused_ = 0;
    std::uint64_t last_timestamp_ns_ = 0;
};

}  // namespace capture
}  // namespace camlidar
