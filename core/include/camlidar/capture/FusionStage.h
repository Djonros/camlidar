#pragma once

// Fusion stage (v0.1.18, TSDF): consumes a CDF2 frame stream (capture/
// FrameCodec) through the chunked pipeline contract (pipeline/
// IPipelineStage), ray-integrates each frame into a truncated signed
// distance field (capture/TsdfVolume) and extracts the fused surface with
// marching tetrahedra (capture/SurfaceExtractor). Overlapping views of one
// surface now average into one coherent surface instead of stacking
// pose-accuracy layers (v0.1.17-and-earlier screen-space cloud accumulation
// is gone).
//
// Chunking: frames may straddle chunk boundaries; the stage buffers partial
// bytes and only decodes complete frames. The canonical byte stream is
// therefore "concatenation of encode_frame_bytes() outputs" - the same
// bytes whether or not chunk borders align with frame borders.
//
// Pause/resume: on_pause/on_resume persist the whole TSDF volume (blocks)
// with a format marker, version and bounds checks; mismatched state returns
// CheckpointMismatch. Resume in a fresh process reproduces the
// uninterrupted result bit-for-bit.
//
// Determinism: integration and extraction iterate in fixed order
// (sorted block keys); identical frame streams yield bit-identical meshes on
// every platform.

#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/MeshCleanup.h"
#include "camlidar/capture/ObjectMask.h"
#include "camlidar/capture/SurfaceExtractor.h"
#include "camlidar/capture/TsdfVolume.h"
#include "camlidar/capture/VolumeClip.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/geometry/Mesh.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace capture {

// Scan-size presets: the observation gate and the temporal-median speed
// limit must scale with the volume being fused. A small sphere scanned at a
// comfortable distance barely overlaps itself per frame, so a fixed 8-ray
// gate suppresses most of the surface ("рваный" mesh); a large sphere gets
// many overlapping rays per voxel and tolerates (and needs) a higher gate.
enum class QualityPreset : std::uint32_t {
    Small = 0,   // clip radius < ~0.3 m (hand-held objects)
    Medium = 1,  // ~0.3..0.7 m
    Large = 2,  // > 0.7 m (furniture and up)
};

// Preset -> extraction gate (FusionOptions/SurfaceExtractorConfig
// min_observation_count). Deterministic table shared by the core tests and
// the platform apps.
[[nodiscard]] constexpr std::uint32_t min_observations_for(QualityPreset preset) noexcept {
    switch (preset) {
        case QualityPreset::Small:
            return 2;
        case QualityPreset::Large:
            return 8;
        case QualityPreset::Medium:
            break;
    }
    return 4;
}

// Preset -> depth-filter temporal_max_speed_mps (DepthFilterStage keeps the
// 3-frame median active below this camera speed; bypassing it on every
// modest move leaves single-frame depth-from-motion noise in the fusion).
[[nodiscard]] constexpr float temporal_max_speed_for(QualityPreset preset) noexcept {
    switch (preset) {
        case QualityPreset::Small:
            return 0.6f;
        case QualityPreset::Large:
            return 1.0f;
        case QualityPreset::Medium:
            break;
    }
    return 0.8f;
}

// Maps a scan-sphere radius (meters) to a preset. Non-finite or
// non-positive radii fall back to Medium (the historical default behavior).
[[nodiscard]] constexpr QualityPreset preset_for_radius(double radius_m) noexcept {
    if (!(radius_m > 0.0) || !std::isfinite(radius_m)) {
        return QualityPreset::Medium;
    }
    if (radius_m < 0.3) {
        return QualityPreset::Small;
    }
    if (radius_m > 0.7) {
        return QualityPreset::Large;
    }
    return QualityPreset::Medium;
}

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
    // bit-identical output; the default keeps replay equivalence).
    MeshCleanupConfig cleanup{};
    // TSDF voxel size in meters. 8 mm default; the platform raises it on
    // low-RAM devices (smaller volume, coarser mesh).
    float voxel_size = 0.008f;
    // Extraction gate (SurfaceExtractorConfig): a cell corner meshes only
    // after this many integrating rays observed it. 1 = the historical
    // behavior; the platform sets 8 so single-frame noise cannot mint a
    // surface.
    std::uint32_t min_observation_count = 1;
};

class FusionStage final : public pipeline::IPipelineStage {
public:
    // Stable stage id for checkpoints ("FUS1" as u32).
    static constexpr std::uint32_t kStageTypeId = 0x31535546u;

    explicit FusionStage(FusionOptions options) noexcept;

    // Replaces the volume clip; applies from the next frame (already
    // integrated voxels are NOT re-gated: the clip prunes new samples only).
    // InvalidArgument when enabled and radius is non-positive or any field
    // is non-finite.
    [[nodiscard]] Result<void, Error> set_volume_clip(VolumeClip clip) noexcept;
    [[nodiscard]] VolumeClip volume_clip() const noexcept { return options_.volume_clip; }

    // Replaces the F2.9 cleanup config; build_mesh() reads the new value on
    // the next call (the platform re-centers the components step when the
    // scan sphere moves).
    void set_cleanup(MeshCleanupConfig cleanup) noexcept {
        options_.cleanup = cleanup;
    }
    [[nodiscard]] const MeshCleanupConfig& cleanup() const noexcept { return options_.cleanup; }

    // Runtime quality retune (scan-size adaptation): replaces the extraction
    // gate and returns the effective value. The volume itself is untouched,
    // so already-integrated voxels keep their sdf/weight/obs; the new gate
    // applies to every subsequent extraction (build_mesh / legacy accessors)
    // and is carried by pause/resume and scanReprocess. The platform calls
    // this from the volume hook whenever the clip radius crosses a preset
    // boundary, so small volumes stop losing most of their surface to an
    // 8-ray gate while large volumes stay noise-gated.
    std::uint32_t set_min_observation_count(std::uint32_t count) noexcept {
        options_.min_observation_count = count == 0 ? 1 : count;
        return options_.min_observation_count;
    }
    [[nodiscard]] std::uint32_t min_observation_count() const noexcept {
        return options_.min_observation_count;
    }

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept override {
        return kStageTypeId;
    }

    [[nodiscard]] Result<pipeline::StageStatus, Error> process_chunk(
        pipeline::ChunkView chunk) override;

    [[nodiscard]] Result<void, Error> on_pause(pipeline::CheckpointWriter& writer) override;
    [[nodiscard]] Result<void, Error> on_resume(pipeline::CheckpointReader& reader) override;

    // Frame counter (monotonic; feeds the edited-mesh cache revision key).
    [[nodiscard]] std::uint32_t frames_fused() const noexcept { return frames_fused_; }

    // TSDF volume block count (memory accounting: one block is
    // 4096 voxels x (4 B sdf + 2 B weight) = 24 KiB).
    [[nodiscard]] std::size_t volume_block_count() const noexcept {
        return volume_.block_count();
    }

    // ---- Object mask (v0.1.19) ----
    // Sets a 3D object seed (world-space tap hit): every subsequent frame
    // integrates ONLY the depth-continuity region around the point where
    // the seed reprojects in that frame's depth grid (ObjectMaskBuilder,
    // depth grid = the frame's own grid, no resampling). The mask follows
    // the object as the camera moves; the seed survives until
    // clear_object_seed() or scanReset. A frame whose seed reprojects onto
    // an invalid depth pixel (hole / out of frame / behind the camera), or
    // whose flood fill fails (tap on noise), is SKIPPED: integrating
    // unmasked would swamp the object's volume with the static background.
    void set_object_seed(const Eigen::Vector3d& seed) noexcept;
    void clear_object_seed() noexcept;
    [[nodiscard]] bool has_object_seed() const noexcept { return object_seed_.has_value(); }
    [[nodiscard]] const std::optional<Eigen::Vector3d>& object_seed() const noexcept {
        return object_seed_;
    }

    // Builds the fused Mesh (fresh allocation on every call): extracts the
    // isosurface from the TSDF volume and applies the F2.9 cleanup steps.
    // All-cleanup-off keeps extraction output byte-identical.
    [[nodiscard]] Result<geometry::Mesh, Error> build_mesh();

    // Gate counters of the last extraction (0 until the first successful
    // extraction): observed_cells = all observed cells, gate_suppressed_cells
    // = the share min_observation_count removed. Platform diagnostics only;
    // the observation gate share = suppressed / observed.
    [[nodiscard]] const SurfaceExtractorStats& last_gate_stats() const noexcept {
        return gate_stats_;
    }

    // ---- Legacy accessors (v0.1.17 API surface) ----
    // Backed by the last extraction; lazily rebuilt when the volume changed
    // (frames_fused moved since the last build). Returns the extraction
    // error when the volume cannot be meshed.
    [[nodiscard]] const std::vector<double>& points() noexcept;
    [[nodiscard]] const std::vector<double>& normals() noexcept;
    [[nodiscard]] const std::vector<std::uint32_t>& triangles() noexcept;
    [[nodiscard]] std::size_t point_count() noexcept;
    [[nodiscard]] std::size_t triangle_count() noexcept;

private:
    // Feeds raw bytes through the frame splitter; returns the error of the
    // first malformed frame, if any.
    [[nodiscard]] Result<void, Error> consume_bytes(const std::byte* data, std::size_t size);

    // Decodes and integrates one complete frame (pending_ holds the bytes).
    [[nodiscard]] Result<void, Error> integrate_frame();

    // Re-extracts the isosurface into the legacy arrays when the volume
    // changed since the last refresh.
    void refresh_extraction_locked() noexcept;

    FusionOptions options_;
    TsdfVolume volume_;

    // Object seed storage (v0.1.19): nullopt = no masking.
    std::optional<Eigen::Vector3d> object_seed_;
    // Cached config for the per-frame rebuild.
    ObjectMaskConfig object_mask_config_{};

    // Frame splitter state.
    std::vector<std::uint8_t> pending_;  // partial frame bytes across chunks
    std::size_t current_frame_size_ = 0; // 0 = header not yet seen

    std::uint32_t frames_fused_ = 0;
    std::uint64_t last_timestamp_ns_ = 0;

    // Legacy accessor cache: extraction of the current volume.
    std::uint32_t extracted_for_frames_ = 0;
    bool extracted_valid_ = false;
    geometry::Mesh extracted_mesh_;
    SurfaceExtractorStats gate_stats_{};
    std::vector<double> points_;
    std::vector<double> normals_;
    std::vector<std::uint32_t> triangles_;
};

}  // namespace capture
}  // namespace camlidar
