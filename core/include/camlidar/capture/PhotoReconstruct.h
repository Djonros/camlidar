#pragma once

// On-device photogrammetry: keyframe photos + approximate ARCore poses ->
// metric mesh. Exists because ARCore depth-from-motion fails on smooth
// objects while the same photos hold enough detail (docs/scan-quality.md
// section 8).
//
// Steps:
//   1. corners + binary descriptors, oriented by the gravity direction the
//      pose prior gives (no scale/rotation search needed);
//   2. matching between neighbouring views, gated by the prior epipolar
//      line, verified with an 8-point RANSAC;
//   3. bundle adjustment of all poses, shared focal lengths and one radial
//      term. Weak pose priors keep the ARCore world frame and metric scale;
//   4. plane-sweep depth (NCC cost, semi-global smoothing) per reference
//      view, cross-checked between views;
//   5. TsdfVolume fusion, SurfaceExtractor, MeshCleanup.
//
// Own code on Eigen only (LICENSES.md: OpenMVS is AGPL and cannot ship).
// Deterministic for a fixed thread count and input. Takes tens of seconds:
// call from a worker thread.

#include <atomic>
#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

// One grayscale photo. Pose is world->camera (KeyframeRecord convention),
// camera axes X right, Y down, Z forward; world Y up (ARCore).
struct PhotoFrame {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> gray;  // width * height, row-major
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double quat_wxyz[4] = {1.0, 0.0, 0.0, 0.0};
    double translation[3] = {0.0, 0.0, 0.0};
};

struct PhotoReconstructConfig {
    std::uint32_t max_frames = 100;     // evenly thinned above this
    std::uint32_t max_depth_views = 30; // reference views for plane sweep
    std::uint32_t depth_width = 480;    // depth map long side, pixels
    std::uint32_t threads = 4;          // ~50 MB of scratch per thread
    float voxel_size = 0.0f;            // meters; 0 = from the distance
};

struct PhotoReconstructStats {
    std::uint32_t frames_used = 0;
    std::uint32_t tracks = 0;
    double reprojection_px = 0.0;  // mean, in input photo pixels
    double focal_prior = 0.0;
    double focal_refined = 0.0;
    double mean_center_shift_m = 0.0;  // refined vs prior camera centers
};

// Shared with the UI thread while reconstruct_photos runs.
struct PhotoReconstructControl {
    std::atomic<int> permille{0};
    std::atomic<bool> cancel{false};
};

inline constexpr std::uint32_t kPhotoMinFrames = 12;

// InvalidArgument: fewer than kPhotoMinFrames usable frames or malformed
// input. Unsupported: the photos do not match each other well enough (too
// little texture, blur, moved object). Cancelled: control->cancel.
[[nodiscard]] Result<geometry::Mesh, Error> reconstruct_photos(
    const std::vector<PhotoFrame>& photos, const PhotoReconstructConfig& config,
    PhotoReconstructStats* stats = nullptr, PhotoReconstructControl* control = nullptr);

}  // namespace capture
}  // namespace camlidar
