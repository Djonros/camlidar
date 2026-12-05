#include "camlidar/capture/SyntheticFrameSource.h"

#include <algorithm>

#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

SyntheticFrameSource::SyntheticFrameSource(Config config) noexcept
    : config_(config), buffer_(static_cast<std::size_t>(config.width) * config.height) {}

std::uint32_t SyntheticFrameSource::source_id() const noexcept {
    return 3;  // synthetic; mirrors geometry::DepthSource::None slot for tests
}

geometry::Intrinsics SyntheticFrameSource::intrinsics() const noexcept {
    geometry::Intrinsics intrinsics;
    // Pinhole facing a [0,1]x[0,1] plane at 1 meter: fx=fy=w, centered
    // principal point. Deterministic, good enough for consumers that only
    // need plausible geometry.
    intrinsics.fx = static_cast<double>(config_.width);
    intrinsics.fy = static_cast<double>(config_.width);
    intrinsics.cx = static_cast<double>(config_.width) * 0.5;
    intrinsics.cy = static_cast<double>(config_.height) * 0.5;
    intrinsics.width = config_.width;
    intrinsics.height = config_.height;
    return intrinsics;
}

float SyntheticFrameSource::pattern(std::uint32_t frame, std::uint32_t x,
                                    std::uint32_t y) const noexcept {
    const float u = static_cast<float>(x) / static_cast<float>(config_.width);
    const float v = static_cast<float>(y) / static_cast<float>(config_.height);
    const float travel = static_cast<float>(frame) * 0.05f;
    const float depth = config_.min_depth + (config_.max_depth - config_.min_depth) *
                                                     ((u + v) * 0.5f + travel);
    return std::clamp(depth, config_.min_depth, config_.max_depth);
}

Result<DepthFrame, Error> SyntheticFrameSource::next_frame(FrameRequest request) {
    if (request == FrameRequest::Latest) {
        // Synthetic streams have no real-time clock; Latest is Next.
        request = FrameRequest::Next;
    }
    if (served_ >= config_.frame_count) {
        return make_unexpected(Error{CoreError::None, 0});  // end of stream
    }
    const std::uint32_t frame = served_;
    for (std::uint32_t y = 0; y < config_.height; ++y) {
        for (std::uint32_t x = 0; x < config_.width; ++x) {
            buffer_[static_cast<std::size_t>(y) * config_.width + x] =
                pattern(frame, x, y);
        }
    }
    DepthFrame frame_view;
    frame_view.header.width = config_.width;
    frame_view.header.height = config_.height;
    frame_view.header.depth_scale = 1.0f;  // values are already meters
    frame_view.header.min_depth = config_.min_depth;
    frame_view.header.max_depth = config_.max_depth;
    frame_view.header.timestamp_ns =
        static_cast<std::uint64_t>(frame) * 33'000'000u;  // nominal 30 fps
    frame_view.header.source = config_.tag;
    // Identity pose: synthetic world == camera space.
    frame_view.header.intrinsics = intrinsics();
    frame_view.depth_meters = buffer_.data();
    frame_view.size_pixels = buffer_.size();
    ++served_;
    has_current_ = true;
    return frame_view;
}

}  // namespace capture
}  // namespace camlidar
