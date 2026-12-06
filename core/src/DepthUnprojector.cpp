#include "camlidar/capture/DepthUnprojector.h"

#include <cmath>

namespace camlidar {
namespace capture {

namespace {

// True when the pixel depth differs from any accepted 4-neighbour by more
// than max_depth_step (discontinuity). Neighbours outside the image count
// as continuous; missing neighbours (0 = no estimate) are holes and never
// mark the pixel discontinuous (a hole is not a depth step); non-finite
// neighbours mark the pixel discontinuous.
bool near_discontinuity(const float* depth, std::uint32_t width, std::uint32_t height,
                        std::uint32_t x, std::uint32_t y, float max_step) {
    const float d = depth[static_cast<std::size_t>(y) * width + x];
    const float neighbours[4] = {
        x > 0 ? depth[static_cast<std::size_t>(y) * width + (x - 1)] : d,
        x + 1 < width ? depth[static_cast<std::size_t>(y) * width + (x + 1)] : d,
        y > 0 ? depth[static_cast<std::size_t>(y - 1) * width + x] : d,
        y + 1 < height ? depth[static_cast<std::size_t>(y + 1) * width + x] : d,
    };
    for (const float n : neighbours) {
        if (n == 0.0f) {
            continue;  // missing estimate: a hole in the depth map
        }
        if (!std::isfinite(n)) {
            return true;
        }
        if (std::fabs(n - d) > max_step) {
            return true;
        }
    }
    return false;
}

}  // namespace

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
    const Eigen::Matrix3d rotation = world_from_camera.block<3, 3>(0, 0);

    // Camera-space neighbour offsets for the two triangle axes, in world
    // space; normals come from their cross product.
    auto camera_point = [&](std::uint32_t x, std::uint32_t y, float d) {
        const double df = static_cast<double>(d);
        return Eigen::Vector3d((static_cast<double>(x) - header.intrinsics.cx) * df /
                                   header.intrinsics.fx,
                               (static_cast<double>(y) - header.intrinsics.cy) * df /
                                   header.intrinsics.fy,
                               df);
    };

    UnprojectedFrame out;
    out.points.reserve(expected * 3);
    out.normals.reserve(expected * 3);
    out.pixel_indices.reserve(expected);
    out.pixel_xy.reserve(expected);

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
            if (options.max_depth_step > 0.0f &&
                near_discontinuity(depth_meters, header.width, header.height, x, y,
                                   options.max_depth_step)) {
                continue;
            }

            const Eigen::Vector3d camera = camera_point(x, y, d);
            // Homogeneous transform: [R|t] * [camera; 1] == R * camera + t.
            const Eigen::Vector3d world =
                world_from_camera.block<3, 3>(0, 0) * camera +
                world_from_camera.block<3, 1>(0, 3);

            // Normal: cross product of the neighbouring pixel rays, in
            // camera space first, then rotated into world space (rotation
            // only - normals are directions). The operand order makes the
            // constant-depth normal -z: toward the camera, matching the
            // mesher winding ("diag -> left -> i", whose right-hand-rule
            // normal is also -z), so exported meshes light correctly.
            // Border pixels and pixels next to filtered neighbours keep a
            // zero normal (no triangles are built across them either way).
            Eigen::Vector3d world_normal = Eigen::Vector3d::Zero();
            const bool has_left = x > 0;
            const bool has_up = y > 0;
            if (has_left && has_up) {
                const float dl = depth_meters[i - 1];
                const float du = depth_meters[i - header.width];
                if (std::isfinite(dl) && std::isfinite(du)) {
                    const Eigen::Vector3d cam_left = camera_point(x - 1, y, dl);
                    const Eigen::Vector3d cam_up = camera_point(x, y - 1, du);
                    Eigen::Vector3d n = (cam_up - camera).cross(cam_left - camera);
                    const double len = n.norm();
                    if (len > 1e-12) {
                        n /= len;
                        world_normal = rotation * n;
                    }
                }
            }

            out.points.push_back(world.x());
            out.points.push_back(world.y());
            out.points.push_back(world.z());
            out.normals.push_back(world_normal.x());
            out.normals.push_back(world_normal.y());
            out.normals.push_back(world_normal.z());
            out.pixel_indices.push_back(static_cast<std::uint32_t>(i));
            out.pixel_xy.push_back((static_cast<std::uint64_t>(y) << 32) | x);
        }
    }
    return out;
}

}  // namespace capture
}  // namespace camlidar
