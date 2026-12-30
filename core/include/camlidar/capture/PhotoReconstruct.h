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
//   5. TsdfVolume fusion, SurfaceExtractor, MeshCleanup: the coarse scene;
//   6. the floor plane and the object standing on it are located in the
//      scene, steps 4-5 repeat on full-resolution crops around the object
//      with a finer voxel, and everything at floor level is cut away;
//   7. the object is closed: what no photo saw is completed smoothly, the
//      underside becomes a flat cut. The result is watertight;
//   8. vertex colours, when the photos carry chroma.
//
// Own code on Eigen only (LICENSES.md: OpenMVS is AGPL and cannot ship).
// Deterministic for a fixed thread count and input. Takes tens of seconds:
// call from a worker thread.

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

// One photo: full-size luma, optional half-size chroma for colours. Pose is world->camera (KeyframeRecord convention),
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
    std::vector<std::uint8_t> chroma;  // Cb, Cr pairs, ceil(w/2) x ceil(h/2)

    // Fills size, luma and chroma from packed 0xAARRGGBB pixels.
    void set_argb(const std::uint32_t* argb, std::uint32_t w, std::uint32_t h);
    [[nodiscard]] bool has_chroma() const noexcept {
        return chroma.size() == static_cast<std::size_t>((width + 1) / 2) * ((height + 1) / 2) * 2;
    }
    // Bilinear Y, Cb, Cr (JPEG range) at pixel coordinates; needs chroma.
    [[nodiscard]] std::array<float, 3> sample(double x, double y) const;
};

struct PhotoReconstructConfig {
    std::uint32_t max_frames = 100;     // evenly thinned above this
    std::uint32_t max_depth_views = 24;  // reference views, scene pass
    std::uint32_t depth_width = 400;     // scene depth map long side, pixels
    bool isolate_object = true;          // step 6
    std::uint32_t object_views = 36;     // reference views, object pass
    std::uint32_t object_pixels = 160000;  // crop area limit per view
    std::uint32_t color_views = 48;      // photos used for vertex colours
    std::uint32_t threads = 4;           // ~55 MB of scratch per thread
    float voxel_size = 0.0f;            // meters; 0 = from the distance
};

struct PhotoReconstructStats {
    std::uint32_t frames_used = 0;
    std::uint32_t tracks = 0;
    double reprojection_px = 0.0;  // mean, in input photo pixels
    double focal_prior = 0.0;
    double focal_refined = 0.0;
    double mean_center_shift_m = 0.0;  // refined vs prior camera centers
    bool object_isolated = false;      // step 6 succeeded
    double floor_rms_m = 0.0;
    double voxel_m = 0.0;              // of the returned mesh
    // Share of the object surface no photo measured (step 7), underside
    // excluded. 0 for a whole scene.
    double completed_share = 0.0;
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
//
// Returns the object without the floor when it could be isolated, the whole
// scene otherwise (stats->object_isolated tells which). `scene` receives the
// whole scene in both cases.
[[nodiscard]] Result<geometry::Mesh, Error> reconstruct_photos(
    const std::vector<PhotoFrame>& photos, const PhotoReconstructConfig& config,
    PhotoReconstructStats* stats = nullptr, PhotoReconstructControl* control = nullptr,
    geometry::Mesh* scene = nullptr);

}  // namespace capture
}  // namespace camlidar
