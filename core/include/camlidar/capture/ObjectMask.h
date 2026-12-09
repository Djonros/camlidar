#pragma once

// Depth-continuity object mask (v0.1.19 increment): flood fill over the
// depth grid from one tap seed. A neighbor pixel joins the object when its
// depth is locally smooth (within slope tolerance of the current pixel) and
// globally near the seed distance (within range tolerance of the seed
// depth). The object must be depth-separated from the background for the
// mask to stop there - the primary scan scenario (a thing on a table / in
// front of a wall).
//
// No third-party dependencies: pure C++20, deterministic (fixed neighbor
// order, no heap allocations beyond the two work arrays), exception-free
// (core rule). The mask is in the DEPTH GRID of the frame it was computed
// from; TsdfVolume::integrate consumes it directly - mask and depth share
// one grid, so no resampling step exists at all.
//
// The platform recomputes the mask per keyframe by reprojecting the tap
// seed through the pose (the seed is a 3D point, not a pixel); this header
// only fills a given depth frame.

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace capture {

struct ObjectMaskConfig {
    // A neighbor joins when |d_neighbor - d_current| <= slope_tolerance.
    // 25 mm at 1 m ~ 1.4 deg surface slope per pixel: keeps stair noise
    // out, lets smooth surfaces through.
    float slope_tolerance = 0.025f;
    // A neighbor joins only while |d_neighbor - d_seed| <= range_tolerance.
    // Bounds the region against slow leak through long smooth ramps.
    float range_tolerance = 0.10f;
    // Reject the mask when fewer pixels than this (tap on noise / sky).
    std::uint32_t min_pixels = 64;
};

struct ObjectMask {
    // Per-pixel 0/1 flags, width * height entries (depth grid layout).
    std::vector<std::uint8_t> pixels;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    // Number of set pixels; 0 = empty mask (nothing integrated when active).
    std::size_t active_count = 0;
};

// Flood fill from a depth-grid seed pixel.
class ObjectMaskBuilder {
public:
    // seed_xy: (x << 16) | y packed pixel coords, depth grid coordinates.
    // The seed must sit on a valid (finite, positive) depth pixel;
    // InvalidArgument otherwise. depth_meters covers size_pixels entries.
    [[nodiscard]] static Result<ObjectMask, Error> build(
        const float* depth_meters, std::size_t size_pixels,
        std::uint32_t width, std::uint32_t height,
        std::uint64_t seed_xy, const ObjectMaskConfig& config) noexcept;
};

}  // namespace capture
}  // namespace camlidar
