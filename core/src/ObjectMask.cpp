#include "camlidar/capture/ObjectMask.h"

#include <cmath>

namespace camlidar {
namespace capture {

Result<ObjectMask, Error> ObjectMaskBuilder::build(
    const float* depth_meters, std::size_t size_pixels, std::uint32_t width,
    std::uint32_t height, std::uint64_t seed_xy, const ObjectMaskConfig& config) noexcept {
    if (depth_meters == nullptr || size_pixels == 0 ||
        width == 0 || height == 0 ||
        static_cast<std::size_t>(width) * height != size_pixels) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const std::uint32_t seed_x = static_cast<std::uint32_t>(seed_xy >> 16);
    const std::uint32_t seed_y = static_cast<std::uint32_t>(seed_xy & 0xFFFFu);
    if (seed_x >= width || seed_y >= height) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    const std::size_t seed_idx =
        static_cast<std::size_t>(seed_y) * width + seed_x;
    const float seed_depth = depth_meters[seed_idx];
    if (!std::isfinite(seed_depth) || seed_depth <= 0.0f) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    if (config.slope_tolerance < 0.0f || config.range_tolerance < 0.0f) {
        return make_unexpected(Error{CoreError::InvalidArgument, 4});
    }

    ObjectMask mask;
    mask.width = width;
    mask.height = height;
    mask.pixels.assign(size_pixels, 0);

    // BFS over 4-connected pixels; the two work vectors double as the
    // visited flag (mask.pixels is set at enqueue time, so no pixel is
    // enqueued twice).
    std::vector<std::uint32_t> queue;
    queue.reserve(1024);
    queue.push_back(static_cast<std::uint32_t>(seed_idx));
    mask.pixels[seed_idx] = 1;
    std::size_t head = 0;
    // Slope tolerance scales with the seed depth: at 2 m the same physical
    // edge covers twice the millimeters of one pixel vs 1 m, and a fixed
    // threshold fragments the mask on steep-but-continuous surfaces. The
    // configured value anchors the 1 m reference distance.
    const double slope = static_cast<double>(config.slope_tolerance) *
                         static_cast<double>(seed_depth);
    const double range = static_cast<double>(config.range_tolerance) +
                         static_cast<double>(config.slope_tolerance) *
                             static_cast<double>(seed_depth);
    const double seed_d = static_cast<double>(seed_depth);

    while (head < queue.size()) {
        const std::uint32_t idx = queue[head++];
        const std::uint32_t x = idx % width;
        const std::uint32_t y = idx / width;
        const double d_cur = static_cast<double>(depth_meters[idx]);
        if (!std::isfinite(d_cur) || d_cur <= 0.0) {
            continue;  // seed neighbors wiped mid-queue: impossible, but safe
        }
        // Fixed neighbor order (left, right, up, down) for determinism.
        for (std::int32_t n = 0; n < 4; ++n) {
            const std::int32_t dx = n == 0 ? -1 : (n == 1 ? 1 : 0);
            const std::int32_t dy = n == 2 ? -1 : (n == 3 ? 1 : 0);
            const std::int64_t nx = static_cast<std::int64_t>(x) + dx;
            const std::int64_t ny = static_cast<std::int64_t>(y) + dy;
            if (nx < 0 || ny < 0 ||
                nx >= static_cast<std::int64_t>(width) ||
                ny >= static_cast<std::int64_t>(height)) {
                continue;
            }
            const std::size_t nidx =
                static_cast<std::size_t>(ny) * width + static_cast<std::size_t>(nx);
            if (mask.pixels[nidx] != 0) {
                continue;
            }
            const double d_n = static_cast<double>(depth_meters[nidx]);
            if (!std::isfinite(d_n) || d_n <= 0.0) {
                continue;
            }
            // Local smoothness: the step between adjacent pixels must stay
            // within the slope tolerance (a depth jump = a different
            // surface).
            if (std::fabs(d_n - d_cur) > slope) {
                continue;
            }
            // Global range: the region stays near the seed distance.
            if (std::fabs(d_n - seed_d) > range) {
                continue;
            }
            mask.pixels[nidx] = 1;
            queue.push_back(static_cast<std::uint32_t>(nidx));
        }
    }

    mask.active_count = queue.size();
    if (mask.active_count < config.min_pixels) {
        return make_unexpected(Error{CoreError::InvalidArgument, 5});
    }
    return mask;
}

}  // namespace capture
}  // namespace camlidar
