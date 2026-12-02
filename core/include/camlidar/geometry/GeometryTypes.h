#pragma once

// Camera intrinsics and pose types. Fixed-size, no heap allocation.
// Eigen is used for math; storage types are plain structs so they can be
// passed over the Swift/JNI bridges and serialized to checkpoints.

#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace camlidar {
namespace geometry {

// Pinhole intrinsics in pixels, matching ARKit/ARCore image-plane conventions
// (fx, fy focal lengths; cx, cy principal point; w, h frame dimensions).
struct Intrinsics {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
};

// Frame tag: which capture pipeline produced a depth buffer.
enum class DepthSource : int {
    None = 0,
    LidarSceneDepth = 1,  // ARKit sceneDepth (iPhone Pro 12+ / iPad Pro)
    AresCoreDepth = 2,    // ARCore Depth API (depth-from-motion)
    Stereo = 3,
};

// Rigid transform: world (or session) space to camera space.
// Stored as quaternion + translation for checkpoint stability.
struct Pose {
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};

    // 4x4 homogeneous matrix view.
    [[nodiscard]] Eigen::Matrix4d matrix() const noexcept {
        Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
        m.template block<3, 3>(0, 0) = rotation.toRotationMatrix();
        m.template block<3, 1>(0, 3) = translation;
        return m;
    }
};

// Depth metadata header only: pixel data travels as non-owning views
// (see IFrameSource contract in docs/architecture.md).
struct DepthFrameHeader {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    float depth_scale = 1.0f;   // meters per raw unit
    float min_depth = 0.0f;     // meters, trusted range start
    float max_depth = 0.0f;     // meters, trusted range end
    std::uint64_t timestamp_ns = 0;
    DepthSource source = DepthSource::None;
    Pose camera_pose{};
    Intrinsics intrinsics{};
};

}  // namespace geometry
}  // namespace camlidar
