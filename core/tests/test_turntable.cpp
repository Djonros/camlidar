// TurntableStage tests: rotation recovery on a synthetic turntable (phone
// fixed, object rotates around +Y), emission gating, over-range rejection,
// disabled passthrough, fusion composition, and pause/resume bit-exactness.

#include "doctest.h"

#include <cmath>
#include <cstring>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/TurntableStage.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/pipeline/PipelineRunner.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::capture::DepthFrame;
using camlidar::capture::TurntableConfig;
using camlidar::capture::TurntableStage;
using camlidar::capture::encode_frame_bytes;
using camlidar::capture::kFrameHeaderBytes;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Pose;
using camlidar::pipeline::ChunkView;
using camlidar::pipeline::PipelineRunConfig;
using camlidar::pipeline::PipelineRunner;
using camlidar::pipeline::StageStatus;

constexpr std::uint64_t kFrameNs = 33333333;  // ~30 fps
constexpr double kPi = 3.14159265358979323846;

std::string turntable_checkpoint_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_turntable_test.ckpt";
#else
    return std::string("/tmp/camlidar_turntable_test.ckpt");
#endif
}

// A synthetic turntable scene: a tilted plane ("the object") at ~0.5 m in
// front of a fixed identity camera, rotating around the vertical axis
// through its own centroid (0, *, 0.5) - the realistic lazy-susan setup
// where the object centre sits on the rotation axis. A static background
// wall at 1.2 m surrounds it (the realistic failure case that used to pin
// the ICP to zero motion). The encoded frame keeps the unchanged camera
// pose, exactly like a real turntable capture.
struct Scene {
    std::uint32_t width = 24;
    std::uint32_t height = 18;
    Intrinsics intrinsics{};
    Eigen::Vector3d plane_point{0.0, 0.0, 0.5};
    Eigen::Vector3d plane_normal{0.0, 0.25, 1.0};
    // Rotation axis anchor (horizontal centre of the object).
    Eigen::Vector2d axis{0.0, 0.5};
    // Static background wall depth.
    double wall_depth = 1.2;
    // Object disc radius on the plane (10 = whole frame is object).
    double object_radius = 0.2;
};

Scene make_scene()
{
    Scene s;
    const double fx = 30.0;  // wide FOV so the plane fills the frame at 0.5 m
    s.intrinsics = Intrinsics{fx, fx, s.width * 0.5, s.height * 0.5, s.width, s.height};
    s.plane_normal.normalize();
    return s;
}

// Depth frame for the object rotated by angle a: pixels whose ray hits the
// rotating plane disc see the object; everything else sees the static wall.
// Forward simulation - the rotated plane has normal R(a) n0 and anchor
// c + R(a)(p0 - c); each pixel ray intersects it directly. The intersection
// parameter along the (unnormalized, z-forward) ray is the pinhole depth,
// matching DepthUnprojector's convention.
std::vector<float> render(const Scene& s, double angle) {
    std::vector<float> depth(static_cast<std::size_t>(s.width) * s.height, 0.0f);
    const Eigen::AngleAxisd rot(angle, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d n_a = rot * s.plane_normal;
    const Eigen::Vector3d c(s.axis.x(), 0.0, s.axis.y());
    const Eigen::Vector3d p0_a = c + rot * (s.plane_point - c);
    for (std::uint32_t y = 0; y < s.height; ++y) {
        for (std::uint32_t x = 0; x < s.width; ++x) {
            const Eigen::Vector3d ray((static_cast<double>(x) + 0.5 - s.intrinsics.cx) /
                                          s.intrinsics.fx,
                                      (static_cast<double>(y) + 0.5 - s.intrinsics.cy) /
                                          s.intrinsics.fy,
                                      1.0);
            const double denom = n_a.dot(ray);
            if (std::fabs(denom) < 1e-9) {
                continue;
            }
            const double t = n_a.dot(p0_a) / denom;
            if (t <= 0.0) {
                depth[static_cast<std::size_t>(y) * s.width + x] =
                    static_cast<float>(s.wall_depth);
                continue;
            }
            const Eigen::Vector3d hit = t * ray;
            const Eigen::Vector2d dxz(hit.x() - c.x(), hit.z() - c.z());
            if (dxz.norm() <= s.object_radius) {
                depth[static_cast<std::size_t>(y) * s.width + x] = static_cast<float>(t);
            } else {
                depth[static_cast<std::size_t>(y) * s.width + x] =
                    static_cast<float>(s.wall_depth);
            }
        }
    }
    return depth;
}

// World-space position observed at pixel (x, y) when the object sits at
// rotation a (same forward intersection as render(); the pixel must be one
// that sees the object disc, not the wall).
Eigen::Vector3d observed_point(const Scene& s, std::uint32_t x, std::uint32_t y, double angle) {
    const Eigen::AngleAxisd rot(angle, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d n_a = rot * s.plane_normal;
    const Eigen::Vector3d c(s.axis.x(), 0.0, s.axis.y());
    const Eigen::Vector3d p0_a = c + rot * (s.plane_point - c);
    const Eigen::Vector3d ray((static_cast<double>(x) + 0.5 - s.intrinsics.cx) /
                                  s.intrinsics.fx,
                              (static_cast<double>(y) + 0.5 - s.intrinsics.cy) /
                                  s.intrinsics.fy,
                              1.0);
    const double t = n_a.dot(p0_a) / n_a.dot(ray);
    return t * ray;
}

// Base-space position (rotation undone) of the object point observed at
// world position p when the object sits at rotation a. The virtual pose
// must map p back here.
Eigen::Vector3d base_point(const Scene& s, const Eigen::Vector3d& p, double angle) {
    const Eigen::AngleAxisd undo(-angle, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d c(s.axis.x(), 0.0, s.axis.y());
    return c + undo * (p - c);
}

DepthFrame frame_from(const Scene& s, const std::vector<float>& depth, std::uint64_t ts) {
    DepthFrame frame;
    frame.header.width = s.width;
    frame.header.height = s.height;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = ts;
    frame.header.source = DepthSource::LidarSceneDepth;
    frame.header.intrinsics = s.intrinsics;
    frame.header.camera_pose = Pose{Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero()};
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    return frame;
}

std::vector<std::uint8_t> encode2(const DepthFrame& frame) {
    auto bytes = encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());
    return bytes.value();
}

std::size_t frame_bytes(std::uint32_t width, std::uint32_t height) {
    return kFrameHeaderBytes + static_cast<std::size_t>(width) * height * sizeof(float);
}

// Decodes the pose of the LAST frame in the accumulated CDF2 output.
Eigen::Matrix4d last_pose(const std::vector<std::uint8_t>& bytes, std::uint32_t width,
                          std::uint32_t height) {
    const std::size_t size = frame_bytes(width, height);
    REQUIRE(bytes.size() >= size);
    const std::size_t offset = bytes.size() - size;
    auto header = camlidar::capture::peek_frame_header(bytes.data() + offset,
                                                       bytes.size() - offset);
    REQUIRE(header.is_ok());
    return header.value().camera_pose.matrix();
}

void feed(TurntableStage& stage, const std::vector<std::uint8_t>& bytes) {
    auto status = stage.process_chunk(
        ChunkView{reinterpret_cast<const std::byte*>(bytes.data()), bytes.size(), 0, 1});
    REQUIRE(status.is_ok());
}

}  // namespace

TEST_CASE("disabled stage passes frames through unchanged") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = false;
    TurntableStage stage(config);
    const auto depth = render(s, 0.0);
    const auto bytes = encode2(frame_from(s, depth, kFrameNs));
    feed(stage, bytes);
    CHECK(stage.frames_in() == 1);
    CHECK(stage.frames_emitted() == 1);
    REQUIRE(stage.output().size() == bytes.size());
    CHECK(std::memcmp(stage.output().data(), bytes.data(), bytes.size()) == 0);
}

TEST_CASE("first frame emits and seeds the pivot") {
    Scene s = make_scene();
    // Whole-frame object: the first frame has no gate reference, so every
    // sample counts as foreground and the pivot is the scene centroid.
    s.object_radius = 10.0;
    TurntableConfig config;
    config.enabled = true;
    TurntableStage stage(config);
    const auto depth = render(s, 0.0);
    feed(stage, encode2(frame_from(s, depth, kFrameNs)));
    CHECK(stage.frames_in() == 1);
    CHECK(stage.frames_emitted() == 1);
    CHECK(stage.has_pivot());
    CHECK(stage.angle_total() == doctest::Approx(0.0));
    // The visible plane's horizontal centroid sits near x=0, z=0.5.
    CHECK(stage.pivot_x() == doctest::Approx(0.0).epsilon(0.04));
    CHECK(stage.pivot_z() == doctest::Approx(0.5).epsilon(0.04));
}

TEST_CASE("rotation is measured and the virtual pose keeps the object fixed") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 1.0 * kPi / 180.0;  // below the per-frame step
    config.max_step_rad = 15.0 * kPi / 180.0;
    config.max_skip_frames = 0;  // gate purely by angle
    config.max_corr_m = 0.15;    // 10 deg at 0.5 m moves points ~0.087 m
    // Fast synthetic gate: the depth reference refreshes every frame, so
    // the 2 deg per-frame object motion (7 mm at the 0.2 m disc radius)
    // clears the 5 mm foreground threshold while the wall cancels exactly.
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.fg_depth_min_m = 0.003;
    config.target_samples = 64;
    TurntableStage stage(config);

    const int kSteps = 6;
    // A realistic turntable pace: ~2 deg per frame at 30 fps (~0.5 rev per
    // 15 s). Large per-frame steps are outside the point-to-plane
    // linearization and are intentionally not asserted here.
    const double kStepAngle = 2.0 * kPi / 180.0;
    std::vector<Eigen::Matrix4d> poses;
    for (int i = 0; i < kSteps; ++i) {
        const auto depth = render(s, kStepAngle * i);
        feed(stage, encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs)));
        REQUIRE(stage.frames_emitted() == i + 1);
        poses.push_back(last_pose(stage.output(), s.width, s.height));
        static_cast<void>(stage.take_output());
    }
    // The measured total angle tracks the physical rotation. The scene now
    // includes a static wall: only the foreground-gated object samples
    // drive the ICP, which is the v0.1.27 fix under test.
    CHECK(stage.angle_total() == doctest::Approx(-kSteps * kStepAngle).epsilon(0.04));

    const Eigen::Vector3d w0 = observed_point(s, s.width / 2, s.height / 2, 0.0);
    const Eigen::Vector3d base0 = base_point(s, w0, 0.0);
    for (int i = 1; i < kSteps; ++i) {
        const double angle = kStepAngle * i;
        // The same object point observed at rotation i, mapped by the stored
        // virtual pose, must land at its base position (undo the rotation).
        const Eigen::Vector3d observed = observed_point(s, s.width / 2, s.height / 2, angle);
        const Eigen::Vector3d expect = base_point(s, observed, angle);
        const Eigen::Vector4d mapped =
            poses[static_cast<std::size_t>(i)] * Eigen::Vector4d(observed.x(), observed.y(),
                                                                 observed.z(), 1.0);
        CHECK((mapped.head<3>() - expect).norm() < 0.015);
        // The virtual rotation is exactly the accumulated inverse angle.
        const Eigen::Matrix4d& v = poses[static_cast<std::size_t>(i)];
        const double restored = std::atan2(-v(0, 2), v(0, 0));
        CHECK(restored == doctest::Approx(angle).epsilon(0.01));
    }
}

TEST_CASE("static background does not cancel the measured rotation") {
    // v0.1.27 regression: with the pre-gate ICP the static wall dominated
    // the matching with zero-motion pairs and the measured angle collapsed
    // to ~0 (the "carousel does not work" failure). The foreground gate
    // must recover the full physical rotation against the wall.
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 3.0 * kPi / 180.0;
    config.max_step_rad = 15.0 * kPi / 180.0;
    config.max_skip_frames = 0;
    config.max_corr_m = 0.15;
    config.gate_ref_interval = 3;
    config.fg_depth_ratio = 0.001;
    config.fg_depth_min_m = 0.003;
    config.target_samples = 64;
    TurntableStage stage(config);

    const int kSteps = 24;
    const double kStepAngle = 2.0 * kPi / 180.0;
    for (int i = 0; i < kSteps; ++i) {
        const auto depth = render(s, kStepAngle * i);
        feed(stage, encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs)));
    }
    // Emissions happen only on measured foreground steps (48 deg total).
    CHECK(stage.frames_emitted() >= 2);
    CHECK(stage.angle_total() == doctest::Approx(-kSteps * kStepAngle).epsilon(0.15));
}

TEST_CASE("zero rotation never emits past the first frame") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.max_skip_frames = 0;
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.target_samples = 64;
    TurntableStage stage(config);
    for (int i = 0; i < 4; ++i) {
        const auto depth = render(s, 0.0);
        feed(stage, encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs)));
    }
    CHECK(stage.frames_in() == 4);
    CHECK(stage.frames_emitted() == 1);
    CHECK(stage.angle_total() == doctest::Approx(0.0));
}

TEST_CASE("fallback emission after max_skip_frames") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 30.0 * kPi / 180.0;
    config.max_skip_frames = 3;
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.target_samples = 64;
    TurntableStage stage(config);
    for (int i = 0; i < 8; ++i) {
        const auto depth = render(s, 0.0);
        feed(stage, encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs)));
    }
    // Emits: frame 0 (seed), frame 3 and frame 6 (fallback every 3 skips;
    // the empty foreground set keeps the zero step and still emits).
    CHECK(stage.frames_emitted() == 3);
}

TEST_CASE("over-range step is rejected and a full streak re-keys") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 0.5 * kPi / 180.0;
    config.max_step_rad = 2.0 * kPi / 180.0;
    config.max_skip_frames = 0;
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.fg_depth_min_m = 0.003;
    config.target_samples = 64;
    TurntableStage stage(config);
    const auto depth0 = render(s, 0.0);
    feed(stage, encode2(frame_from(s, depth0, 0)));
    REQUIRE(stage.frames_emitted() == 1);

    // 5 deg per frame measures above the 2 deg trust limit: dropped.
    const auto depth5 = render(s, 5.0 * kPi / 180.0);
    for (int i = 1; i <= 10; ++i) {
        feed(stage,
             encode2(frame_from(s, depth5, static_cast<std::uint64_t>(i) * kFrameNs)));
    }
    CHECK(stage.frames_rejected() == 10);
    CHECK(stage.frames_emitted() == 1);
    CHECK(stage.angle_total() == doctest::Approx(0.0));

    // The streak re-keyed onto the rotated scene: the same frame now
    // measures ~0 rotation and is accepted (skipped, max_skip_frames = 0).
    feed(stage, encode2(frame_from(s, depth5, 11 * kFrameNs)));
    CHECK(stage.frames_rejected() == 10);
    CHECK(stage.frames_emitted() == 1);
}

TEST_CASE("composes with FusionStage: virtual poses fuse a static object") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 5.0 * kPi / 180.0;
    config.max_step_rad = 15.0 * kPi / 180.0;
    config.max_skip_frames = 0;
    config.max_corr_m = 0.15;
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.fg_depth_min_m = 0.003;
    config.target_samples = 64;
    TurntableStage turntable(config);

    camlidar::capture::FusionStage fusion(camlidar::capture::FusionOptions{});
    const int kSteps = 4;
    const double kStepAngle = 10.0 * kPi / 180.0;
    for (int i = 0; i < kSteps; ++i) {
        const auto depth = render(s, kStepAngle * i);
        feed(turntable,
             encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs)));
        auto out = turntable.take_output();
        REQUIRE(out.size() == frame_bytes(s.width, s.height));
        auto fused = fusion.process_chunk(ChunkView{
            reinterpret_cast<const std::byte*>(out.data()), out.size(), 0, 1});
        REQUIRE(fused.is_ok());
    }
    CHECK(fusion.frames_fused() == kSteps);
    // TSDF semantics: every pixel of every frame maps onto the same base
    // plane, so all views integrate into the SAME voxels and extract one
    // surface (the old per-frame stacking asserted kSteps * w * h points).
    const auto mesh = fusion.build_mesh();
    REQUIRE(mesh.is_ok());
    CHECK(mesh.value().vertex_count() > 0);
    CHECK(mesh.value().triangle_count() > 0);
}

TEST_CASE("pause/resume reproduces the uninterrupted output bit-for-bit") {
    const Scene s = make_scene();
    TurntableConfig config;
    config.enabled = true;
    config.min_step_rad = 5.0 * kPi / 180.0;
    config.max_skip_frames = 0;
    config.max_corr_m = 0.15;
    config.gate_ref_interval = 1;
    config.fg_depth_ratio = 0.001;
    config.fg_depth_min_m = 0.003;
    config.target_samples = 64;

    std::vector<std::uint8_t> stream;
    for (int i = 0; i < 6; ++i) {
        const auto depth = render(s, 8.0 * kPi / 180.0 * i);
        auto bytes = encode2(frame_from(s, depth, static_cast<std::uint64_t>(i) * kFrameNs));
        stream.insert(stream.end(), bytes.begin(), bytes.end());
    }

    TurntableStage reference(config);
    feed(reference, stream);
    REQUIRE(reference.frames_in() == 6);
    CHECK(reference.frames_emitted() >= 2);

    TurntableStage split(config);
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = frame_bytes(s.width, s.height);
    pause_config.pause_after_chunks = 2;
    // The keyframe samples exceed the runner's default 4 KiB payload.
    pause_config.checkpoint_capacity_bytes = 4u * 1024u * 1024u;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   turntable_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);
    CHECK(split.frames_in() == 2);

    TurntableStage resumed_stage(config);
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(stream.data(), stream.size(),
                                         PipelineRunConfig{pause_config.chunk_size_bytes, 0},
                                         turntable_checkpoint_path().c_str());
    REQUIRE_MESSAGE(resumed.is_ok(), "resume error code: ", static_cast<int>(resumed.error().code),
                    " native: ", resumed.error().native);
    CHECK(resumed.value().final_status == StageStatus::Completed);
    CHECK(resumed_stage.frames_in() == reference.frames_in());
    CHECK(resumed_stage.frames_emitted() == reference.frames_emitted());
    CHECK(resumed_stage.frames_rejected() == reference.frames_rejected());
    CHECK(resumed_stage.angle_total() == reference.angle_total());
    REQUIRE(resumed_stage.output().size() == reference.output().size());
    CHECK(std::memcmp(resumed_stage.output().data(), reference.output().data(),
                      reference.output().size()) == 0);
}
