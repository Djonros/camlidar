#pragma once

// Fusion pipeline stage (docs/architecture.md): consumes a CDF2 frame
// stream (capture/FrameCodec) through the chunked pipeline contract
// (pipeline/IPipelineStage), unprojects each frame to a world-space
// surfel cloud (capture/DepthUnprojector: points + screen-space normals)
// and triangulates each frame's grid (capture/ScreenSpaceMesher).
//
// Chunking: frames may straddle chunk boundaries; the stage buffers partial
// bytes and only decodes complete frames. The canonical byte stream is
// therefore "concatenation of encode_frame_bytes() outputs" - the same
// bytes whether or not chunk borders align with frame borders.
//
// Pause/resume: on_pause/on_resume persist the whole accumulated cloud
// (points + normals + triangles) plus the splitter state with a format
// marker, version and bounds checks; mismatched state returns
// CheckpointMismatch. Resume in a fresh process reproduces the
// uninterrupted result bit-for-bit.
//
// Determinism: points, normals and triangles are appended in stream order;
// identical frame streams yield bit-identical meshes on every platform.

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/DepthUnprojector.h"
#include "camlidar/capture/MeshCleanup.h"
#include "camlidar/geometry/Mesh.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace capture {

// Front-gate on fused world points (sphere). Disabled by default so FST2
// checkpoints stay bit-identical: the clip is not serialized.
struct VolumeClip {
    bool enabled = false;
    double center[3] = {0.0, 0.0, 0.0};
    double radius = 0.5;
};

struct FusionOptions {
    // Depth validity window in meters (pixel filter before unprojection).
    float min_depth = 0.0f;
    float max_depth = 0.0f;
    // Depth discontinuity guard (meters); see UnprojectOptions. Pixels on a
    // step this large lose their normal and their triangles.
    float max_depth_step = 0.0f;
    // Drop frames whose header timestamp is older than the accepted one
    // (monotonic stream guard; 0 disables).
    std::uint64_t require_min_timestamp_ns = 0;
    VolumeClip volume_clip{};
    // F2.9 post-processing applied by build_mesh() (all flags off ->
    // bit-identical output; the default keeps FST2 replay equivalence).
    MeshCleanupConfig cleanup{};
};

class FusionStage final : public pipeline::IPipelineStage {
public:
    // Stable stage id for checkpoints ("FUS1" as u32).
    static constexpr std::uint32_t kStageTypeId = 0x31535546u;

    explicit FusionStage(FusionOptions options) noexcept;

    // Replaces the volume clip; the next decoded frame reads the new value.
    // InvalidArgument when enabled and radius is non-positive or any field
    // is non-finite.
    [[nodiscard]] Result<void, Error> set_volume_clip(VolumeClip clip) noexcept;
    [[nodiscard]] VolumeClip volume_clip() const noexcept {
        return options_.volume_clip;
    }

    // Replaces the F2.9 cleanup config; build_mesh() reads the new value on
    // the next call (the platform re-centers the components step when the
    // scan sphere moves).
    void set_cleanup(MeshCleanupConfig cleanup) noexcept {
        options_.cleanup = cleanup;
    }
    [[nodiscard]] const MeshCleanupConfig& cleanup() const noexcept {
        return options_.cleanup;
    }

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept override {
        return kStageTypeId;
    }

    [[nodiscard]] Result<pipeline::StageStatus, Error> process_chunk(
        pipeline::ChunkView chunk) override;

    [[nodiscard]] Result<void, Error> on_pause(pipeline::CheckpointWriter& writer) override;
    [[nodiscard]] Result<void, Error> on_resume(pipeline::CheckpointReader& reader) override;

    // Accumulated cloud; grows monotonically in stream order.
    [[nodiscard]] const std::vector<double>& points() const noexcept { return points_; }
    [[nodiscard]] const std::vector<double>& normals() const noexcept { return normals_; }
    // Triangle vertex indices (flat, 3 per face, across all fused frames).
    [[nodiscard]] const std::vector<std::uint32_t>& triangles() const noexcept {
        return triangles_;
    }
    [[nodiscard]] std::size_t point_count() const noexcept { return points_.size() / 3; }
    [[nodiscard]] std::size_t triangle_count() const noexcept {
        return triangles_.size() / 3;
    }
    [[nodiscard]] std::uint32_t frames_fused() const noexcept { return frames_fused_; }

    // Builds the fused Mesh (fresh allocation on every call).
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
    std::vector<double> normals_;
    std::vector<std::uint32_t> triangles_;
    std::uint32_t frames_fused_ = 0;
    std::uint64_t last_timestamp_ns_ = 0;
};

}  // namespace capture
}  // namespace camlidar
