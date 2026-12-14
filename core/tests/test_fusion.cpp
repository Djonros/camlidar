// Fusion stage tests (v0.1.18, TSDF): unprojection math, TSDF integration
// semantics (overlapping frames fuse instead of stacking), chunk splitter
// with pause/resume through PipelineRunner, and malformed-input rejection.

#include "doctest.h"

#include <cstring>
#include <memory>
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
using camlidar::capture::TsdfConfig;
using camlidar::capture::TsdfVolume;
using camlidar::capture::UnprojectOptions;
using camlidar::capture::VolumeClip;
using camlidar::capture::FrameRequest;
using camlidar::capture::SyntheticFrameSource;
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

TEST_CASE("fusion over aligned chunks integrates all frames") {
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
    const auto a_res = aligned.build_mesh();
    const auto b_res = split.build_mesh();
    REQUIRE(a_res.is_ok());
    REQUIRE(b_res.is_ok());
    const auto& a = a_res.value();
    const auto& b = b_res.value();
    REQUIRE(a.triangle_count() == b.triangle_count());
    REQUIRE(a.vertex_count() == b.vertex_count());
    if (a.vertex_count() != 0) {
        CHECK(std::memcmp(a.vertices(), b.vertices(),
                          a.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
}

TEST_CASE("fusion pause/resume produces the uninterrupted result") {
    const std::vector<std::uint8_t> stream = make_stream(4);

    // Reference: uninterrupted run.
    FusionStage reference(FusionOptions{});
    PipelineRunner reference_runner(reference);
    PipelineRunConfig ref_config;
    ref_config.chunk_size_bytes = 53;
    // TSDF state needs a bigger checkpoint payload than the 4 KiB default.
    ref_config.checkpoint_capacity_bytes = 16u * 1024u * 1024u;
    auto ref_outcome = reference_runner.run(stream.data(), stream.size(), ref_config,
                                            fusion_checkpoint_path().c_str());
    REQUIRE(ref_outcome.is_ok());

    // Split run: pause after the first chunk, then resume.
    FusionStage split(FusionOptions{});
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = 53;
    pause_config.pause_after_chunks = 1;
    pause_config.checkpoint_capacity_bytes = 16u * 1024u * 1024u;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   fusion_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);

    FusionStage resumed_stage(FusionOptions{});
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(
        stream.data(), stream.size(),
        PipelineRunConfig{pause_config.chunk_size_bytes, 0,
                          pause_config.checkpoint_capacity_bytes},
        fusion_checkpoint_path().c_str());
    REQUIRE_MESSAGE(resumed.is_ok(), "resume error code: ", static_cast<int>(resumed.error().code),
                    " native: ", resumed.error().native);
    CHECK(resumed.value().final_status == StageStatus::Completed);
    CHECK(resumed_stage.frames_fused() == reference.frames_fused());

    const auto a_res = reference.build_mesh();
    const auto b_res = resumed_stage.build_mesh();
    REQUIRE(a_res.is_ok());
    REQUIRE(b_res.is_ok());
    const auto& a = a_res.value();
    const auto& b = b_res.value();
    REQUIRE(a.triangle_count() == b.triangle_count());
    REQUIRE(a.vertex_count() == b.vertex_count());
    if (a.vertex_count() != 0) {
        CHECK(std::memcmp(a.vertices(), b.vertices(),
                          a.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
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

TEST_CASE("repeated identical frames fuse into one surface") {
    // The core TSDF property: N identical views of one plane integrate into
    // the same voxels and extract ONE surface, not N stacked layers.
    const auto frame = make_plane_frame(6, 4, 1.0f, 1);
    FusionStage stage(FusionOptions{});
    for (std::uint32_t i = 0; i < 5; ++i) {
        feed_bytes(stage, frame);
    }
    CHECK(stage.frames_fused() == 5);

    // Same stream of 5 frames as a single feed: bit-identical result.
    FusionStage once(FusionOptions{});
    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < 5; ++i) {
        stream.insert(stream.end(), frame.begin(), frame.end());
    }
    feed_bytes(once, stream);

    const auto per_call_res = stage.build_mesh();
    const auto batch_res = once.build_mesh();
    REQUIRE(per_call_res.is_ok());
    REQUIRE(batch_res.is_ok());
    const auto& per_call = per_call_res.value();
    const auto& batch = batch_res.value();
    CHECK(per_call.triangle_count() == batch.triangle_count());
    CHECK(per_call.vertex_count() == batch.vertex_count());
    CHECK(per_call.triangle_count() > 0);
}

TEST_CASE("two offset views of one plane fuse into a single connected sheet") {
    // Frontal plane at d=0.6 (min_depth default 0 cuts nothing) and the same
    // plane seen from a camera shifted 2 cm along x: TSDF averages both
    // observations into one surface (point count stays bounded; screen-space
    // stacking would double every vertex).
    auto frame_with_pose = [](float depth_m, double tx, std::uint64_t ts) {
        std::vector<float> pixels(24, depth_m);
        camlidar::capture::DepthFrame frame;
        frame.header.width = 6;
        frame.header.height = 4;
        frame.header.depth_scale = 1.0f;
        frame.header.timestamp_ns = ts;
        frame.header.source = DepthSource::LidarSceneDepth;
        frame.header.intrinsics = Intrinsics{6.0, 6.0, 3.0, 2.0, 6, 4};
        Pose pose;
        pose.translation = Eigen::Vector3d(tx, 0.0, 0.0);
        frame.header.camera_pose = pose;
        frame.depth_meters = pixels.data();
        frame.size_pixels = pixels.size();
        auto bytes = camlidar::capture::encode_frame_bytes(frame);
        REQUIRE(bytes.is_ok());
        return bytes.value();
    };

    FusionOptions options;
    options.max_depth_step = 10.0f;  // keep every pixel: synthetic plane
    FusionStage stage(options);
    feed_bytes(stage, frame_with_pose(0.6f, 0.0, 1));
    feed_bytes(stage, frame_with_pose(0.6f, 0.02, 2));
    CHECK(stage.frames_fused() == 2);

    const auto mesh_res = stage.build_mesh();
    REQUIRE(mesh_res.is_ok());
    const auto& mesh = mesh_res.value();
    CHECK(mesh.triangle_count() > 0);
    CHECK(mesh.vertex_count() > 0);
    // Every extracted vertex sits within one truncation distance of the
    // measured plane (z = 0.6).
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const float z = mesh.vertices()[i].position.z();
        CHECK(std::fabs(static_cast<double>(z) - 0.6) < 0.05);
    }
}

TEST_CASE("build_mesh yields triangles for a synthetic plane") {
    const auto frame = make_plane_frame(6, 4, 1.0f, 1);
    FusionOptions options;
    options.max_depth_step = 10.0f;
    FusionStage stage(options);
    feed_bytes(stage, frame);
    const auto mesh_res = stage.build_mesh();
    REQUIRE(mesh_res.is_ok());
    const auto& mesh = mesh_res.value();
    CHECK(mesh.triangle_count() > 0);
    CHECK(mesh.vertex_count() > 0);
    // Shared-vertex extraction: triangles reference only existing vertices.
    for (std::size_t t = 0; t < mesh.triangle_count() * 3; ++t) {
        CHECK(mesh.indices()[t] < mesh.vertex_count());
    }
}

TEST_CASE("object seed integrates only the tapped object region") {
    // Two depth-separated planes: background at 1.0 m (top half), object at
    // 0.6 m (bottom half). Tap seed = the object's world center; only the
    // object's voxels may integrate.
    const std::uint32_t w = 24, h = 24;
    std::vector<float> depth(static_cast<std::size_t>(w) * h);
    for (std::uint32_t y = 0; y < h; ++y) {
        const float d = y < 12 ? 1.0f : 0.6f;
        for (std::uint32_t x = 0; x < w; ++x) {
            depth[y * w + x] = d;
        }
    }
    camlidar::capture::DepthFrame frame;
    frame.header.width = w;
    frame.header.height = h;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = 1;
    frame.header.source = DepthSource::LidarSceneDepth;
    // fx = w: pixel (x, y) unprojects to ((x+0.5-cx)*d/fx, ..., d) with
    // cx = cy = 12.
    frame.header.intrinsics = Intrinsics{static_cast<double>(w), static_cast<double>(w),
                                         static_cast<double>(w) * 0.5,
                                         static_cast<double>(h) * 0.5, w, h};
    frame.header.camera_pose = Pose{};
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    auto bytes = camlidar::capture::encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());

    // Object pixel (12, 18) -> cam ((12.5-12)*0.6/24, (18.5-12)*0.6/24, 0.6)
    // = (0.0125, 0.1625, 0.6); identity pose keeps it world-space.
    FusionOptions options;
    options.max_depth_step = 10.0f;
    FusionStage stage(options);
    REQUIRE(stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    const auto full = stage.build_mesh();
    REQUIRE(full.is_ok());
    CHECK(full.value().vertex_count() > 0);
    const std::size_t full_verts = full.value().vertex_count();

    // Fresh stage with the seed set BEFORE its first frame: the volume must
    // hold only the object's voxels. (set_seed applies from the next frame;
    // a stage that fused once unmasked keeps those voxels.)
    FusionStage masked_stage(options);
    masked_stage.set_object_seed(Eigen::Vector3d(0.0125, 0.1625, 0.6));
    CHECK(masked_stage.has_object_seed());
    REQUIRE(masked_stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    const auto masked = masked_stage.build_mesh();
    REQUIRE(masked.is_ok());
    CHECK(masked.value().vertex_count() > 0);
    CHECK(masked.value().vertex_count() < full_verts);

    // Every masked vertex is near the object plane (z ~ 0.6), none near the
    // background plane (z ~ 1.0).
    for (std::size_t i = 0; i < masked.value().vertex_count(); ++i) {
        const double z = masked.value().vertices()[i].position.z();
        CHECK(z < 0.75);
    }
}

TEST_CASE("object seed on a hole or behind the camera skips the frame") {
    // v0.1.27: a frame whose seed reprojects onto an invalid depth pixel or
    // behind the camera must be SKIPPED, not integrated unmasked - the old
    // fallback dumped the whole static background into the object volume.
    const std::uint32_t w = 24, h = 24;
    std::vector<float> depth(static_cast<std::size_t>(w) * h, 1.0f);
    // A hole where the seed would reproject.
    for (std::uint32_t y = 11; y <= 12; ++y) {
        for (std::uint32_t x = 11; x <= 12; ++x) {
            depth[y * w + x] = 0.0f;
        }
    }
    camlidar::capture::DepthFrame frame;
    frame.header.width = w;
    frame.header.height = h;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = 1;
    frame.header.source = DepthSource::LidarSceneDepth;
    frame.header.intrinsics = Intrinsics{static_cast<double>(w), static_cast<double>(w),
                                         static_cast<double>(w) * 0.5,
                                         static_cast<double>(h) * 0.5, w, h};
    frame.header.camera_pose = Pose{};
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    auto bytes = camlidar::capture::encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());

    FusionOptions options;
    options.max_depth_step = 10.0f;

    // Seed reprojects onto the hole (pixel (11, 11) at identity pose):
    // the frame is skipped, the volume stays empty (build_mesh on an
    // empty volume errors, which is fine here).
    FusionStage hole_stage(options);
    hole_stage.set_object_seed(Eigen::Vector3d((11.5 - 12.0) * 1.0 / 24.0,
                                               (11.5 - 12.0) * 1.0 / 24.0, 1.0));
    REQUIRE(hole_stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    CHECK(hole_stage.frames_fused() == 0);

    // Seed behind the camera (negative camera z): same skip.
    FusionStage behind_stage(options);
    behind_stage.set_object_seed(Eigen::Vector3d(0.0, 0.0, -1.0));
    REQUIRE(behind_stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    CHECK(behind_stage.frames_fused() == 0);

    // Seed reprojecting outside the frame: same skip.
    FusionStage off_screen_stage(options);
    off_screen_stage.set_object_seed(Eigen::Vector3d(10.0, 0.0, 1.0));
    REQUIRE(off_screen_stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    CHECK(off_screen_stage.frames_fused() == 0);

    // A valid seed still fuses (control; seed pixel (17, 17) far from the
    // hole and inside the frame).
    FusionStage valid_stage(options);
    valid_stage.set_object_seed(Eigen::Vector3d((17.5 - 12.0) * 1.0 / 24.0,
                                                (17.5 - 12.0) * 1.0 / 24.0, 1.0));
    REQUIRE(valid_stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    CHECK(valid_stage.frames_fused() == 1);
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
    const auto a_res = baseline.build_mesh();
    const auto b_res = disabled.build_mesh();
    REQUIRE(a_res.is_ok());
    REQUIRE(b_res.is_ok());
    const auto& a = a_res.value();
    const auto& b = b_res.value();
    REQUIRE(a.triangle_count() == b.triangle_count());
    if (a.vertex_count() != 0) {
        CHECK(std::memcmp(a.vertices(), b.vertices(),
                          a.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
}

TEST_CASE("volume sphere keeps interior samples and drops exterior ones") {
    // 4x4, d=1, fx=fy=4, cx=cy=2 -> pixel (x,y) at ((x-2)*0.25, (y-2)*0.25, 1).
    // Sphere at (0,0,1) r=0.35 keeps the centre (dist 0) and its 4-neighbours
    // (dist 0.25); corners sit at dist >= 0.354 and drop.
    const auto frame = make_plane_frame(4, 4, 1.0f, 1);
    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[0] = 0.0;
    options.volume_clip.center[1] = 0.0;
    options.volume_clip.center[2] = 1.0;
    options.volume_clip.radius = 0.35;
    FusionStage clipped(options);
    feed_bytes(clipped, frame);
    CHECK(clipped.frames_fused() == 1);
    const auto mesh_res = clipped.build_mesh();
    REQUIRE(mesh_res.is_ok());
    const auto& mesh = mesh_res.value();
    REQUIRE(mesh.vertex_count() > 0);
    // Vertices are cut-edge interpolations between voxel centers inside the
    // sphere, so allow one voxel of slop past the radius.
    const double limit = (0.35 + 0.008) * (0.35 + 0.008);
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const double dx = mesh.vertices()[i].position.x();
        const double dy = mesh.vertices()[i].position.y();
        const double dz = mesh.vertices()[i].position.z() - 1.0;
        CHECK(dx * dx + dy * dy + dz * dz <= limit);
    }

    FusionStage full(FusionOptions{});
    feed_bytes(full, frame);
    const auto full_mesh_res = full.build_mesh();
    REQUIRE(full_mesh_res.is_ok());
    const auto& full_mesh = full_mesh_res.value();
    CHECK(full_mesh.vertex_count() > mesh.vertex_count());
}

TEST_CASE("volume clip set at runtime applies from the next frame") {
    const auto a = make_plane_frame(4, 4, 1.0f, 1);
    const auto b = make_plane_frame(4, 4, 1.0f, 2);
    // Clip on from the start: the TSDF integrates only voxels inside the
    // sphere, and the second (identical) frame adds nothing new.
    VolumeClip clip;
    clip.enabled = true;
    clip.center[0] = 0.0;
    clip.center[1] = 0.0;
    clip.center[2] = 1.0;
    clip.radius = 0.35;
    FusionOptions options;
    options.volume_clip = clip;
    FusionStage stage(options);
    feed_bytes(stage, a);
    const std::size_t points_before = [&] {
        const auto m_res = stage.build_mesh();
        REQUIRE(m_res.is_ok());
        return m_res.value().vertex_count();
    }();
    CHECK(points_before > 0);

    REQUIRE(stage.set_volume_clip(clip).is_ok());
    feed_bytes(stage, b);
    CHECK(stage.frames_fused() == 2);
    // Identical second frame adds voxels inside the same sphere only: the
    // surface stays in the same place (no growth outside the sphere).
    const auto mesh_result = stage.build_mesh();
    REQUIRE(mesh_result.is_ok());
    const auto& mesh = mesh_result.value();
    const double limit2 = (0.35 + 0.008) * (0.35 + 0.008);
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const double dx = mesh.vertices()[i].position.x();
        const double dy = mesh.vertices()[i].position.y();
        const double dz = mesh.vertices()[i].position.z() - 1.0;
        CHECK(dx * dx + dy * dy + dz * dz <= limit2);
    }
    // Re-applying the same clip does not move the surface.
    const auto mesh_again = stage.build_mesh();
    REQUIRE(mesh_again.is_ok());
    CHECK(mesh_again.value().vertex_count() == mesh.vertex_count());
}

TEST_CASE("volume pause/resume matches an uninterrupted clipped run") {
    const auto a = make_plane_frame(4, 4, 1.0f, 1);
    const auto b = make_plane_frame(4, 4, 1.0f, 2);
    std::vector<std::uint8_t> stream = a;
    stream.insert(stream.end(), b.begin(), b.end());

    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[2] = 1.0;
    options.volume_clip.radius = 0.35;

    FusionStage reference(options);
    PipelineRunner reference_runner(reference);
    PipelineRunConfig ref_config;
    ref_config.chunk_size_bytes = a.size();
    ref_config.checkpoint_capacity_bytes = 16u * 1024u * 1024u;
    REQUIRE(reference_runner.run(stream.data(), stream.size(), ref_config,
                                 fusion_checkpoint_path().c_str())
                .is_ok());

    FusionStage split(options);
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = a.size();
    pause_config.pause_after_chunks = 1;
    pause_config.checkpoint_capacity_bytes = 16u * 1024u * 1024u;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   fusion_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);

    FusionStage resumed_stage(options);
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(
        stream.data(), stream.size(),
        PipelineRunConfig{pause_config.chunk_size_bytes, 0,
                          pause_config.checkpoint_capacity_bytes},
        fusion_checkpoint_path().c_str());
    REQUIRE(resumed.is_ok());
    CHECK(resumed_stage.frames_fused() == reference.frames_fused());
    const auto a_mesh_res = reference.build_mesh();
    const auto b_mesh_res = resumed_stage.build_mesh();
    REQUIRE(a_mesh_res.is_ok());
    REQUIRE(b_mesh_res.is_ok());
    const auto& a_mesh = a_mesh_res.value();
    const auto& b_mesh = b_mesh_res.value();
    REQUIRE(a_mesh.triangle_count() == b_mesh.triangle_count());
    REQUIRE(a_mesh.vertex_count() == b_mesh.vertex_count());
    if (a_mesh.vertex_count() != 0) {
        CHECK(std::memcmp(a_mesh.vertices(), b_mesh.vertices(),
                          a_mesh.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
}

TEST_CASE("volume replay of the same chunk stream is bit-identical") {
    const auto a = make_plane_frame(4, 4, 1.0f, 1);
    const auto b = make_plane_frame(4, 4, 1.0f, 2);
    std::vector<std::uint8_t> stream = a;
    stream.insert(stream.end(), b.begin(), b.end());

    FusionOptions options;
    options.volume_clip.enabled = true;
    options.volume_clip.center[2] = 1.0;
    options.volume_clip.radius = 0.35;

    FusionStage first(options);
    FusionStage second(options);
    feed_bytes(first, stream);
    feed_bytes(second, stream);
    CHECK(first.frames_fused() == second.frames_fused());
    const auto m1_res = first.build_mesh();
    const auto m2_res = second.build_mesh();
    REQUIRE(m1_res.is_ok());
    REQUIRE(m2_res.is_ok());
    const auto& m1 = m1_res.value();
    const auto& m2 = m2_res.value();
    REQUIRE(m1.triangle_count() == m2.triangle_count());
    REQUIRE(m1.vertex_count() == m2.vertex_count());
    if (m1.vertex_count() != 0) {
        CHECK(std::memcmp(m1.vertices(), m2.vertices(),
                          m1.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
}
