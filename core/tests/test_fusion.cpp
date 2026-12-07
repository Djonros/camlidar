// Fusion increment tests: unprojection math, the CDF1 chunk splitter with
// pause/resume through PipelineRunner, and malformed-input rejection.

#include "doctest.h"

#include <cstring>
#include <string>
#include <vector>

#include "camlidar/capture/DepthUnprojector.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/SyntheticFrameSource.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/pipeline/PipelineRunner.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::capture::DepthFrame;
using camlidar::capture::DepthUnprojector;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::capture::VolumeClip;
using camlidar::capture::FrameRequest;
using camlidar::capture::SyntheticFrameSource;
using camlidar::capture::UnprojectOptions;
using camlidar::geometry::DepthFrameHeader;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Pose;
using camlidar::pipeline::PipelineRunConfig;
using camlidar::pipeline::PipelineRunner;
using camlidar::pipeline::StageStatus;

std::string fusion_checkpoint_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_fusion_test.ckpt";
#else
    return std::string("/tmp/camlidar_fusion_test.ckpt");
#endif
}

// Encodes `count` synthetic frames into one canonical byte stream.
std::vector<std::uint8_t> make_stream(std::uint32_t count, std::uint32_t width = 8,
                                      std::uint32_t height = 6) {
    SyntheticFrameSource::Config config;
    config.width = width;
    config.height = height;
    config.frame_count = count;
    config.tag = DepthSource::LidarSceneDepth;
    SyntheticFrameSource source(config);

    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < count; ++i) {
        auto frame = source.next_frame(FrameRequest::Next);
        REQUIRE(frame.is_ok());
        auto bytes = camlidar::capture::encode_frame_bytes(frame.value());
        REQUIRE(bytes.is_ok());
        stream.insert(stream.end(), bytes.value().begin(), bytes.value().end());
    }
    return stream;
}

// One CDF2 frame: constant-depth plane, identity pose, pinhole with the
// principal point at the image centre. Pixel (x,y) unprojects to
// ((x-cx)*d/fx, (y-cy)*d/fy, d).
std::vector<std::uint8_t> make_plane_frame(std::uint32_t width, std::uint32_t height,
                                           float depth_m, std::uint64_t timestamp_ns) {
    std::vector<float> pixels(static_cast<std::size_t>(width) * height, depth_m);
    camlidar::capture::DepthFrame frame;
    frame.header.width = width;
    frame.header.height = height;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = timestamp_ns;
    frame.header.source = DepthSource::LidarSceneDepth;
    frame.header.intrinsics =
        Intrinsics{static_cast<double>(width), static_cast<double>(width),
                   static_cast<double>(width) * 0.5, static_cast<double>(height) * 0.5, width,
                   height};
    frame.depth_meters = pixels.data();
    frame.size_pixels = pixels.size();
    auto bytes = camlidar::capture::encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());
    return bytes.value();
}

void feed_bytes(FusionStage& stage, const std::vector<std::uint8_t>& bytes) {
    auto status = stage.process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(bytes.data()), bytes.size(), 0, 1});
    REQUIRE(status.is_ok());
}

}  // namespace

TEST_CASE("unproject: identity pose maps center pixel to (0,0,d)") {
    DepthFrameHeader header;
    header.width = 4;
    header.height = 4;
    header.intrinsics = Intrinsics{4.0, 4.0, 2.0, 2.0, 4, 4};  // cx=cy=center
    header.camera_pose = Pose{};                               // identity

    std::vector<float> depth(16, 2.0f);
    auto cloud =
        DepthUnprojector::unproject(depth.data(), depth.size(), header, UnprojectOptions{});
    REQUIRE(cloud.is_ok());
    REQUIRE(cloud.value().point_count() == 16);

    // Center pixel (x=2, y=2): ((2-2)*2/4, (2-2)*2/4, 2) = (0, 0, 2).
    const std::size_t center = 2 * 4 + 2;
    CHECK(cloud.value().pixel_indices[center] == center);
    CHECK(cloud.value().points[center * 3 + 0] == 0.0);
    CHECK(cloud.value().points[center * 3 + 1] == 0.0);
    CHECK(cloud.value().points[center * 3 + 2] == 2.0);

    // Pixel (0,0): ((0-2)*2/4, (0-2)*2/4, 2) = (-1, -1, 2).
    CHECK(cloud.value().points[0] == -1.0);
    CHECK(cloud.value().points[1] == -1.0);
    CHECK(cloud.value().points[2] == 2.0);
}

TEST_CASE("unproject: pose translates the cloud; range filter drops pixels") {
    DepthFrameHeader header;
    header.width = 2;
    header.height = 1;
    header.intrinsics = Intrinsics{2.0, 2.0, 0.0, 0.0, 2, 1};
    Pose pose;
    pose.translation = Eigen::Vector3d(10.0, 0.0, 0.0);
    header.camera_pose = pose;

    std::vector<float> depth = {1.0f, std::nanf("")};
    UnprojectOptions options;
    options.max_depth = 5.0f;

    auto cloud = DepthUnprojector::unproject(depth.data(), depth.size(), header, options);
    REQUIRE(cloud.is_ok());
    REQUIRE(cloud.value().point_count() == 1);
    // ((0-0)*1/2, 0, 1) + translation x=10.
    CHECK(cloud.value().points[0] == 10.0);
    CHECK(cloud.value().points[1] == 0.0);
    CHECK(cloud.value().points[2] == 1.0);
}

TEST_CASE("unproject rejects malformed inputs") {
    DepthFrameHeader header;
    header.width = 2;
    header.height = 2;
    header.intrinsics = Intrinsics{2.0, 2.0, 1.0, 1.0, 2, 2};

    std::vector<float> depth(4, 1.0f);
    auto r1 = DepthUnprojector::unproject(nullptr, 4, header, UnprojectOptions{});
    CHECK(r1.error().code == CoreError::InvalidArgument);

    auto r2 = DepthUnprojector::unproject(depth.data(), 3, header, UnprojectOptions{});
    CHECK(r2.error().code == CoreError::InvalidArgument);

    DepthFrameHeader bad_intrinsics = header;
    bad_intrinsics.intrinsics.fx = 0.0;
    auto r3 = DepthUnprojector::unproject(depth.data(), 4, bad_intrinsics, UnprojectOptions{});
    CHECK(r3.error().code == CoreError::InvalidArgument);
}

TEST_CASE("fusion over aligned chunks accumulates all frames") {
    const std::vector<std::uint8_t> stream = make_stream(3);
    FusionStage stage(FusionOptions{});

    PipelineRunner runner(stage);
    PipelineRunConfig config;
    config.chunk_size_bytes = stream.size();  // one chunk, frames aligned

    auto run = runner.run(stream.data(), stream.size(), config,
                          fusion_checkpoint_path().c_str());
    REQUIRE_MESSAGE(run.is_ok(), "run error code: ", static_cast<int>(run.error().code), " native: ", run.error().native);
    CHECK(run.value().final_status == StageStatus::Completed);
    CHECK(run.value().chunks_completed == 1);
    CHECK(stage.frames_fused() == 3);
    CHECK(stage.point_count() == 3 * 48);
}

TEST_CASE("fusion with frame-straddling chunks equals the aligned run") {
    const std::vector<std::uint8_t> stream = make_stream(3);

    FusionStage aligned(FusionOptions{});
    PipelineRunner aligned_runner(aligned);
    PipelineRunConfig aligned_config;
    aligned_config.chunk_size_bytes = stream.size();
    auto aligned_run = aligned_runner.run(stream.data(), stream.size(), aligned_config,
                                          fusion_checkpoint_path().c_str());
    REQUIRE(aligned_run.is_ok());
    CHECK(aligned_run.value().final_status == StageStatus::Completed);

    FusionStage split(FusionOptions{});
    PipelineRunner split_runner(split);
    PipelineRunConfig split_config;
    split_config.chunk_size_bytes = 37;  // deliberately odd, cuts frames
    auto split_run = split_runner.run(stream.data(), stream.size(), split_config,
                                      fusion_checkpoint_path().c_str());
    REQUIRE(split_run.is_ok());
    CHECK(split_run.value().final_status == StageStatus::Completed);
    CHECK(split_run.value().chunks_completed ==
          (stream.size() + 36) / 37);

    CHECK(split.frames_fused() == aligned.frames_fused());
    REQUIRE(split.points().size() == aligned.points().size());
    CHECK(std::memcmp(split.points().data(), aligned.points().data(),
                      split.points().size() * sizeof(double)) == 0);
}

TEST_CASE("fusion pause/resume produces the uninterrupted result") {
    const std::vector<std::uint8_t> stream = make_stream(4);

    // Reference: uninterrupted run.
    FusionStage reference(FusionOptions{});
    PipelineRunner reference_runner(reference);
    PipelineRunConfig ref_config;
    ref_config.chunk_size_bytes = 53;
    auto ref_outcome = reference_runner.run(stream.data(), stream.size(), ref_config,
                                            fusion_checkpoint_path().c_str());
    REQUIRE(ref_outcome.is_ok());

    // Split run: pause after the first chunk, then resume.
    FusionStage split(FusionOptions{});
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = 53;
    pause_config.pause_after_chunks = 1;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   fusion_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);

    FusionStage resumed_stage(FusionOptions{});
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(stream.data(), stream.size(),
                                         PipelineRunConfig{pause_config.chunk_size_bytes, 0},
                                         fusion_checkpoint_path().c_str());
    REQUIRE_MESSAGE(resumed.is_ok(), "resume error code: ", static_cast<int>(resumed.error().code),
                    " native: ", resumed.error().native);
    CHECK(resumed.value().final_status == StageStatus::Completed);
    CHECK(resumed_stage.frames_fused() == reference.frames_fused());
    REQUIRE(resumed_stage.points().size() == reference.points().size());
    CHECK(std::memcmp(resumed_stage.points().data(), reference.points().data(),
                      resumed_stage.points().size() * sizeof(double)) == 0);
}

TEST_CASE("fusion rejects non-CDF bytes") {
    // Must exceed one CDF2 header so the splitter actually reaches the
    // magic check instead of silently buffering a too-short tail.
    std::vector<std::uint8_t> garbage(256, std::uint8_t{0xAB});
    FusionStage stage(FusionOptions{});

    PipelineRunner runner(stage);
    PipelineRunConfig config;
    config.chunk_size_bytes = 64;
    auto run = runner.run(garbage.data(), garbage.size(), config,
                          fusion_checkpoint_path().c_str());
    REQUIRE_FALSE(run.is_ok());
    CHECK(run.error().code == CoreError::InvalidArgument);
}

TEST_CASE("build_mesh yields vertices for every point and screen triangles") {
    const std::vector<std::uint8_t> stream = make_stream(2);
    FusionOptions options;
    options.max_depth_step = 10.0f;  // enable normals so quads survive gating
    FusionStage stage(options);
    PipelineRunner runner(stage);
    PipelineRunConfig config;
    config.chunk_size_bytes = stream.size();
    REQUIRE(runner.run(stream.data(), stream.size(), config,
                       fusion_checkpoint_path().c_str())
                .is_ok());

    const camlidar::geometry::Mesh mesh = stage.build_mesh();
    CHECK(mesh.vertex_count() == stage.point_count());
    CHECK(mesh.triangle_count() == stage.triangle_count());
    CHECK(stage.triangle_count() > 0);
}

TEST_CASE("volume disabled matches the default fusion output bit-for-bit") {
    const std::vector<std::uint8_t> stream = make_stream(3);
    FusionStage baseline(FusionOptions{});
    FusionOptions with_clip;
    with_clip.volume_clip.enabled = false;
    FusionStage disabled(with_clip);

    auto feed = [&](FusionStage& stage) {
        REQUIRE(stage
                    .process_chunk(camlidar::pipeline::ChunkView{
                        reinterpret_cast<const std::byte*>(stream.data()), stream.size(), 0, 1})
                    .is_ok());
    };
    feed(baseline);
    feed(disabled);
    CHECK(disabled.frames_fused() == baseline.frames_fused());
    REQUIRE(disabled.points().size() == baseline.points().size());
    CHECK(std::memcmp(disabled.points().data(), baseline.points().data(),
                      disabled.points().size() * sizeof(double)) == 0);
    REQUIRE(disabled.triangles().size() == baseline.triangles().size());
    CHECK(std::memcmp(disabled.triangles().data(), baseline.triangles().data(),
                      disabled.triangles().size() * sizeof(std::uint32_t)) == 0);
}

TEST_CASE("volume sphere keeps interior points and drops exterior ones") {
    // 4x4, d=2, fx=fy=4, cx=cy=2 → pixel (x,y) at ((x-2)*0.5, (y-2)*0.5, 2).
    // Sphere at (0,0,2) r=0.6 keeps the centre and its 4-neighbours (dist 0.5)
    // and drops corners (dist ≥ 0.707).
    const auto frame = make_plane_frame(4, 4, 2.0f, 1);
    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[0] = 0.0;
    options.volume_clip.center[1] = 0.0;
    options.volume_clip.center[2] = 2.0;
    options.volume_clip.radius = 0.6;
    FusionStage clipped(options);
    feed_bytes(clipped, frame);
    CHECK(clipped.frames_fused() == 1);
    CHECK(clipped.point_count() == 5);
    for (std::size_t i = 0; i < clipped.point_count(); ++i) {
        const double dx = clipped.points()[i * 3 + 0];
        const double dy = clipped.points()[i * 3 + 1];
        const double dz = clipped.points()[i * 3 + 2] - 2.0;
        CHECK(dx * dx + dy * dy + dz * dz <= 0.6 * 0.6 + 1e-12);
    }

    FusionStage full(FusionOptions{});
    feed_bytes(full, frame);
    CHECK(full.point_count() == 16);
}

TEST_CASE("volume clip set at runtime applies from the next frame") {
    const auto a = make_plane_frame(4, 4, 2.0f, 1);
    const auto b = make_plane_frame(4, 4, 2.0f, 2);
    FusionStage stage(FusionOptions{});
    feed_bytes(stage, a);
    CHECK(stage.point_count() == 16);

    VolumeClip clip;
    clip.enabled = true;
    clip.center[0] = 0.0;
    clip.center[1] = 0.0;
    clip.center[2] = 2.0;
    clip.radius = 0.6;
    REQUIRE(stage.set_volume_clip(clip).is_ok());
    feed_bytes(stage, b);
    CHECK(stage.frames_fused() == 2);
    CHECK(stage.point_count() == 16 + 5);
}

TEST_CASE("volume pause/resume matches an uninterrupted clipped run") {
    const auto a = make_plane_frame(4, 4, 2.0f, 1);
    const auto b = make_plane_frame(4, 4, 2.0f, 2);
    std::vector<std::uint8_t> stream = a;
    stream.insert(stream.end(), b.begin(), b.end());

    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[2] = 2.0;
    options.volume_clip.radius = 0.6;

    FusionStage reference(options);
    PipelineRunner reference_runner(reference);
    PipelineRunConfig ref_config;
    ref_config.chunk_size_bytes = a.size();
    REQUIRE(reference_runner.run(stream.data(), stream.size(), ref_config,
                                 fusion_checkpoint_path().c_str())
                .is_ok());

    FusionStage split(options);
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = a.size();
    pause_config.pause_after_chunks = 1;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   fusion_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);

    FusionStage resumed_stage(options);
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(stream.data(), stream.size(),
                                         PipelineRunConfig{pause_config.chunk_size_bytes, 0},
                                         fusion_checkpoint_path().c_str());
    REQUIRE(resumed.is_ok());
    CHECK(resumed_stage.frames_fused() == reference.frames_fused());
    REQUIRE(resumed_stage.points().size() == reference.points().size());
    CHECK(std::memcmp(resumed_stage.points().data(), reference.points().data(),
                      resumed_stage.points().size() * sizeof(double)) == 0);
    REQUIRE(resumed_stage.triangles().size() == reference.triangles().size());
    CHECK(std::memcmp(resumed_stage.triangles().data(), reference.triangles().data(),
                      resumed_stage.triangles().size() * sizeof(std::uint32_t)) == 0);
}

TEST_CASE("volume replay of the same chunk stream is bit-identical") {
    const auto a = make_plane_frame(4, 4, 2.0f, 1);
    const auto b = make_plane_frame(4, 4, 2.0f, 2);
    std::vector<std::uint8_t> stream = a;
    stream.insert(stream.end(), b.begin(), b.end());

    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[2] = 2.0;
    options.volume_clip.radius = 0.6;

    FusionStage first(options);
    FusionStage second(options);
    feed_bytes(first, stream);
    feed_bytes(second, stream);
    CHECK(first.frames_fused() == second.frames_fused());
    REQUIRE(first.points().size() == second.points().size());
    CHECK(std::memcmp(first.points().data(), second.points().data(),
                      first.points().size() * sizeof(double)) == 0);
    REQUIRE(first.triangles().size() == second.triangles().size());
    CHECK(std::memcmp(first.triangles().data(), second.triangles().data(),
                      first.triangles().size() * sizeof(std::uint32_t)) == 0);
}
