#pragma once

// Depth-to-point-cloud unprojection (docs/architecture.md, fusion).
//
// Pinhole model, ARKit/ARCore image-plane conventions (see Intrinsics):
// for pixel (x, y) with depth d:
//   camera = ((x - cx) * d / fx, (y - cy) * d / fy, d)
//   world  = pose.matrix() * camera   (pose: world <- camera)
//
// Determinism rules: all math is float64, single pass, no reordering - the
// same frame+pose+intrinsics produce bit-identical points on every platform
// (the meshing increment relies on this for byte-identical exports).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

struct UnprojectOptions {
    // Depth validity window in meters (pixels outside are skipped).
    float min_depth = 0.0f;
    float max_depth = 0.0f;
    // Pixels whose depth differs from any 4-neighbour by more than this
    // (meters) get no normal and no triangles: depth discontinuity guard.
    // 0 disables the check (tests with synthetic planes stay intact).
    float max_depth_step = 0.0f;
};

struct UnprojectedFrame {
    // xyz triples, world space, meters, float64. size == point_count() * 3.
    std::vector<double> points;
    // Unit normals in world space, xyz per point (same order as points).
    std::vector<double> normals;
    // Row-major pixel index of each point (provenance for meshing).
    std::vector<std::uint32_t> pixel_indices;
    // Screen-space grid position of each point, packed as (y << 32) | x.
    std::vector<std::uint64_t> pixel_xy;

    [[nodiscard]] std::size_t point_count() const noexcept { return points.size() / 3; }
};

class DepthUnprojector {
public:
    DepthUnprojector() = delete;

    // header.intrinsics defines the camera; header.camera_pose positions it.
    // Invalid header (zero dimensions, zero fx/fy) is InvalidArgument.
    [[nodiscard]] static Result<UnprojectedFrame, Error> unproject(
        const float* depth_meters, std::size_t size_pixels,
        const geometry::DepthFrameHeader& header,
        const UnprojectOptions& options) noexcept;
};

}  // namespace capture
}  // namespace camlidar
