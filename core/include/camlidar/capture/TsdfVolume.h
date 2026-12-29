#pragma once

// TSDF volume (v0.1.18, docs/architecture.md fusion increment): spatially
// hashed truncated signed distance field over world-space voxels.
// Replaces the per-frame screen-space cloud stacking in FusionStage: depth
// frames are ray-integrated into the volume, so overlapping views of one
// surface average into ONE coherent surface instead of pose-accuracy layers.
//
// Design:
//   - Voxel size 8 mm; blocks are 16^3 voxels, allocated on demand into a
//     flat std::vector with stable block indices (block identity never
//     changes, so pause/resume can serialize the volume by block).
//   - Integration follows each valid depth pixel's camera ray from the
//     camera position through the measured surface point (t in
//     [depth - mu, depth + mu]) with linear weights (1 at the measured
//     surface, falling to 0 at the truncation boundary). The measured depth
//     IS the reference surface, so voxels at the surface read sdf ~ 0 and
//     the extracted isosurface sits at the measured depth.
//   - SDF truncation mu = truncation_distance (32 mm = 4 voxels). Weights
//     saturate at kMaxWeight (uint16) so a stationary camera cannot
//     overflow.
//   - Observation count: every integrating ray bumps the per-voxel u16
//     n_obs counter (one ray per frame per voxel, independent of the
//     blend weight), so "seen by N frames" stays readable after the
//     weight saturates. SurfaceExtractor gates cells on n_obs instead of
//     a weight threshold: the count is the real number of observations,
//     not a confidence proxy.
//
// Sign convention: sdf < 0 = free space (toward the camera), sdf > 0 =
// behind the surface, sdf = 0 = the surface. Truncated to [-mu, +mu].
// Unobserved voxels carry weight 0 and sdf NaN; marching cubes skips any
// cell with an unobserved corner, so the extracted surface ends at the
// observed-region boundary (open where the scan coverage ends).
//
// Determinism: integration accumulates float64 sdf/weight in fixed order
// (pixel order per frame, fixed sub-step order per ray); identical frame
// streams produce bit-identical volumes on every platform - the same rules
// DepthUnprojector uses for cloud determinism. Block iteration for
// meshing/serialization is sorted by packed block key.

#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/VolumeClip.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

struct TsdfConfig {
    // Voxel edge length in meters.
    float voxel_size = 0.008f;
    // SDF truncation distance in meters (sdf clamped to [-mu, +mu]; rays
    // integrate over [depth - mu, depth + mu]).
    float truncation_distance = 0.032f;
    // Voxels per block edge (blocks are kBlockDim^3 voxels).
    static constexpr std::uint32_t kBlockDim = 16;
};

class TsdfVolume {
public:
    // Voxels per block.
    static constexpr std::uint32_t kBlockVoxels = TsdfConfig::kBlockDim *
                                                  TsdfConfig::kBlockDim *
                                                  TsdfConfig::kBlockDim;
    // Weight saturation (uint16): 64 full-weight integrations (255 each).
    // The previous 4095 saturated after 16 frames, so the volume kept only
    // the latest pass and followed pose drift instead of averaging it.
    static constexpr std::uint16_t kMaxWeight = 64 * 255;
    // Per-voxel observation counter saturation (uint16): 65535 frames on
    // one voxel is beyond any real scan length.
    static constexpr std::uint16_t kMaxObs = 65535;

    explicit TsdfVolume(TsdfConfig config = {}) noexcept;

    // Already observed voxels in front of a measured surface (z < d - mu)
    // are pulled towards free space, which clears floating sheets.
    //
    // Voxel-centric integration of one depth frame (KinectFusion-style):
    // every voxel whose center projects into the frame's depth range band
    // [d - mu, d + mu] accumulates sdf = z_voxel - d_pixel with a linear
    // weight. Produces a solid band along the whole observed surface
    // regardless of pixel spacing. InvalidArgument on a malformed
    // intrinsics header.
    //
    // object_mask (optional): per-pixel 0/1 flags in the same depth grid
    // (ObjectMaskBuilder output). Voxels projecting into a cleared pixel
    // (0) are skipped - only the masked object integrates. nullptr = no
    // masking.
    [[nodiscard]] Result<void, Error> integrate(
        const float* depth_meters, std::size_t size_pixels,
        const geometry::DepthFrameHeader& header,
        const VolumeClip& clip,
        const std::uint8_t* object_mask = nullptr) noexcept;

    [[nodiscard]] std::size_t block_count() const noexcept { return blocks_.size(); }

    // Observed voxels (weight > 0) across all blocks.
    [[nodiscard]] std::size_t observed_voxels() const noexcept;

    // Sorted block keys (packed origin, lexicographic x,y,z) - deterministic
    // iteration order for meshing and serialization.
    [[nodiscard]] std::vector<std::uint64_t> sorted_block_keys() const noexcept;

    // Block payload by sorted key; valid for any key returned by
    // sorted_block_keys().
    [[nodiscard]] const float* block_sdf(std::uint64_t key) const noexcept;
    [[nodiscard]] const std::uint16_t* block_weight(std::uint64_t key) const noexcept;
    [[nodiscard]] const std::uint16_t* block_obs(std::uint64_t key) const noexcept;

    // Direct voxel write (tests, offline tools): sets one voxel's sdf and
    // weight, allocating the containing block on demand (OutOfMemory past
    // the block cap). n_obs of the touched voxel becomes 1 (one synthetic
    // observation), weight>0 entries only.
    [[nodiscard]] Result<void, Error> set_voxel(std::int32_t gx, std::int32_t gy,
                                                std::int32_t gz, float sdf,
                                                std::uint16_t weight) noexcept;

    // Serialized-block restore (on_resume): writes one voxel of an already
    // packed block by key + flat index, allocating on demand. Key semantics
    // match pack_block_key.
    [[nodiscard]] Result<void, Error> set_voxel_serialized(
        std::uint64_t key, std::uint32_t in_block, float sdf,
        std::uint16_t weight, std::uint16_t obs) noexcept;

    // Packed block key from integer block coordinates.
    [[nodiscard]] static std::uint64_t pack_block_key(std::int32_t bx, std::int32_t by,
                                                      std::int32_t bz) noexcept;
    // Unpacks a block key into integer block coordinates.
    [[nodiscard]] static std::array<std::int32_t, 3> unpack_block_key(
        std::uint64_t key) noexcept;

    // Direct voxel access (integration scratch): returns pointers into the
    // block containing the voxel, allocating it on demand. Voxel index is
    // the flat per-block index (z * 16^2 + y * 16 + x) of the voxel's
    // in-block coordinates.
    [[nodiscard]] float* voxel_sdf_at(std::int32_t bx, std::int32_t by, std::int32_t bz,
                                      std::uint32_t in_block) noexcept;
    [[nodiscard]] std::uint16_t* voxel_weight_at(std::int32_t bx, std::int32_t by,
                                                 std::int32_t bz,
                                                 std::uint32_t in_block) noexcept;
    [[nodiscard]] std::uint16_t* voxel_obs_at(std::int32_t bx, std::int32_t by,
                                              std::int32_t bz,
                                              std::uint32_t in_block) noexcept;

    [[nodiscard]] const TsdfConfig& config() const noexcept { return config_; }
    [[nodiscard]] double voxel_size() const noexcept { return voxel_size_; }
    [[nodiscard]] double truncation_distance() const noexcept { return truncation_; }

    // Hard cap on allocated blocks (memory guard; integrate fails with
    // OutOfMemory past this).
    static constexpr std::size_t kMaxBlocks = 65536;

private:
    struct Block {
        std::array<float, kBlockVoxels> sdf{};
        std::array<std::uint16_t, kBlockVoxels> weight{};
        std::array<std::uint16_t, kBlockVoxels> obs{};
    };

    TsdfConfig config_;
    double voxel_size_ = 0.008;
    double truncation_ = 0.032;
    double inv_voxel_size_ = 125.0;
    std::unordered_map<std::uint64_t, std::size_t> block_index_;
    std::vector<Block> blocks_;
};

}  // namespace capture
}  // namespace camlidar
