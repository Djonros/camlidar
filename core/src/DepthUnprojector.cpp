#include "camlidar/capture/DepthUnprojector.h"

#include <cmath>

namespace camlidar {
namespace capture {

Result<UnprojectedFrame, Error> DepthUnprojector::unproject(
    const float* depth_meters, std::size_t size_pixels,
    const geometry::DepthFrameHeader& header, const UnprojectOptions& options) noexcept {
    const std::size_t expected =
        static_cast<std::size_t>(header.width) * header.height;
    if (depth_meters == nullptr || size_pixels != expected ||
        header.width == 0 || header.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (!(header.intrinsics.fx > 0.0) || !(header.intrinsics.fy > 0.0)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }

    const Eigen::Matrix4d world_from_camera = header.camera_pose.matrix();

    UnprojectedFrame out;
    out.points.reserve(expected * 3);
    out.pixel_indices.reserve(expected);

    for (std::uint32_t y = 0; y < header.height; ++y) {
        for (std::uint32_t x = 0; x < header.width; ++x) {
            const std::size_t i = static_cast<std::size_t>(y) * header.width + x;
            const float d = depth_meters[i];
            if (!std::isfinite(d)) {
                continue;
            }
            if (options.min_depth > 0.0f && d < options.min_depth) {
                continue;
            }
            if (options.max_depth > 0.0f && d > options.max_depth) {
                continue;
            }

            const double df = static_cast<double>(d);
            const double px = (static_cast<double>(x) - header.intrinsics.cx) * df /
                              header.intrinsics.fx;
            const double py = (static_cast<double>(y) - header.intrinsics.cy) * df /
                              header.intrinsics.fy;
            const double pz = df;

            // world = R * camera + t, via the pose matrix (column-major
            // Eigen; [i] indexing stays explicit for determinism).
            const double wx = world_from_camera(0, 0) * px + world_from_camera(0, 1) * py +
                              world_from_camera(0, 2) * pz + world_from_camera(0, 3);
            const double wy = world_from_camera(1, 0) * px + world_from_camera(1, 1) * py +
                              world_from_camera(1, 2) * pz + world_from_camera(1, 3);
            const double wz = world_from_camera(2, 0) * px + world_from_camera(2, 1) * py +
                              world_from_camera(2, 2) * pz + world_from_camera(2, 3);

            out.points.push_back(wx);
            out.points.push_back(wy);
            out.points.push_back(wz);
            out.pixel_indices.push_back(static_cast<std::uint32_t>(i));
        }
    }
    return out;
}

}  // namespace capture
}  // namespace camlidar
