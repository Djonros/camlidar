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
    // Pixels outside [min_depth, max_depth] are skipped (sensor noise and
    // sky/hole pixels). Both are meters; 0 disables the bound.
    float min_depth = 0.0f;
    float max_depth = 0.0f;
};

struct UnprojectedFrame {
    // xyz triples, world space, meters, float64. size == point_count() * 3.
    std::vector<double> points;
    // Mirror of the accepted pixel indices (row-major), for consumers that
    // need provenance (meshing, per-point frames).
    std::vector<std::uint32_t> pixel_indices;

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
