// Meshing increment tests: screen-space normals from neighbour rays, quad
// triangulation connectivity, discontinuity gating, budget failure.

#include "doctest.h"

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "camlidar/capture/DepthUnprojector.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/ScreenSpaceMesher.h"
#include "camlidar/capture/SyntheticFrameSource.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/memory/MemoryBudget.h"
#include "camlidar/pipeline/PipelineRunner.h"

#include <Eigen/Geometry>

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::capture::DepthUnprojector;
using camlidar::capture::FrameRequest;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::capture::ScreenSpaceMesher;
using camlidar::capture::SyntheticFrameSource;
using camlidar::capture::UnprojectOptions;
using camlidar::capture::UnprojectedFrame;
using camlidar::geometry::DepthFrameHeader;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Pose;
using camlidar::pipeline::PipelineRunConfig;
using camlidar::pipeline::PipelineRunner;
using camlidar::pipeline::StageStatus;

std::string meshing_checkpoint_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_meshing_test.ckpt";
#else
    return std::string("/tmp/camlidar_meshing_test.ckpt");
#endif
}

// Constant-depth frame: the unprojected plane z = d in camera space.
std::vector<float> constant_depth(std::uint32_t width, std::uint32_t height, float d) {
    return std::vector<float>(static_cast<std::size_t>(width) * height, d);
}

UnprojectedFrame unproject_one(const std::vector<float>& depth, std::uint32_t width,
                               std::uint32_t height, const UnprojectOptions& options) {
    DepthFrameHeader header;
    header.width = width;
    header.height = height;
    header.intrinsics = Intrinsics{static_cast<double>(width), static_cast<double>(width),
                                   static_cast<double>(width) / 2.0,
                                   static_cast<double>(height) / 2.0, width, height};
    header.camera_pose = Pose{};
    auto cloud = DepthUnprojector::unproject(depth.data(), depth.size(), header, options);
    REQUIRE(cloud.is_ok());
    return std::move(cloud.value());
}

}  // namespace

TEST_CASE("planar depth produces consistent normals pointing at the sensor") {
    const std::uint32_t w = 6;
    const std::uint32_t h = 5;
    const float d = 2.0f;
    const auto cloud = unproject_one(constant_depth(w, h, d), w, h, UnprojectOptions{});

    REQUIRE(cloud.point_count() == static_cast<std::size_t>(w) * h);
    // Interior points (x>0, y>0) carry normals; borders are zero.
    for (std::size_t i = 0; i < cloud.point_count(); ++i) {
        const std::uint64_t packed = cloud.pixel_xy[i];
        const std::uint32_t x = static_cast<std::uint32_t>(packed & 0xFFFFFFFFull);
        const std::uint32_t y = static_cast<std::uint32_t>(packed >> 32);
        const double nx = cloud.normals[i * 3 + 0];
        const double ny = cloud.normals[i * 3 + 1];
        const double nz = cloud.normals[i * 3 + 2];
        if (x == 0 || y == 0) {
            CHECK(nx == 0.0);
            CHECK(ny == 0.0);
            CHECK(nz == 0.0);
            continue;
        }
        // Unit length.
        const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
        CHECK(std::fabs(len - 1.0) < 1e-12);
        // Constant-depth plane's normal in camera space is exactly (0,0,-1):
        // toward the camera, matching the winding's geometric normal.
        CHECK(std::fabs(nx) < 1e-12);
        CHECK(std::fabs(ny) < 1e-12);
        CHECK(nz == -1.0);
    }
}

TEST_CASE("pose rotates normals with the points") {
    const std::uint32_t w = 4;
    const std::uint32_t h = 4;
    auto depth = constant_depth(w, h, 1.5f);
    DepthFrameHeader header;
    header.width = w;
    header.height = h;
    header.intrinsics = Intrinsics{4.0, 4.0, 2.0, 2.0, w, h};
    Pose pose;
    pose.rotation = Eigen::Quaterniond(
        Eigen::AngleAxisd(3.14159265358979323846 / 2.0, Eigen::Vector3d::UnitX()));
    header.camera_pose = pose;

    auto cloud = DepthUnprojector::unproject(depth.data(), depth.size(), header,
                                             UnprojectOptions{});
    REQUIRE(cloud.is_ok());

    // Interior point (x=1,y=1): camera-space normal (0,0,-1) rotated by +90
    // degrees around X becomes (0,1,0).
    const std::size_t idx = 1 * w + 1;
    bool found = false;
    for (std::size_t i = 0; i < cloud.value().point_count(); ++i) {
        if (cloud.value().pixel_indices[i] == idx) {
            found = true;
            CHECK(std::fabs(cloud.value().normals[i * 3 + 0]) < 1e-12);
            CHECK(std::fabs(cloud.value().normals[i * 3 + 1] - 1.0) < 1e-12);
            CHECK(std::fabs(cloud.value().normals[i * 3 + 2]) < 1e-12);
        }
    }
    CHECK(found);
}

TEST_CASE("vertex normals agree with triangle winding") {
    // The exported mesh lights correctly only when every vertex normal has
    // a positive dot product with its triangles' winding normal (outward,
    // toward the sensor). Pin that invariant on a planar frame.
    const std::uint32_t w = 6;
    const std::uint32_t h = 6;
    UnprojectOptions options;
    options.max_depth_step = 10.0f;
    const auto cloud = unproject_one(constant_depth(w, h, 2.0f), w, h, options);

    std::vector<std::uint32_t> indices;
    auto tri = ScreenSpaceMesher::append_triangles(cloud, 0, indices);
    REQUIRE(tri.is_ok());
    REQUIRE(indices.size() >= 6);

    // Geometric normal of the first triangle from its winding (right-hand
    // rule): cross(e1, e2) in camera space (identity pose => world).
    const std::size_t a = static_cast<std::size_t>(indices[0]) * 3;
    const std::size_t b = static_cast<std::size_t>(indices[1]) * 3;
    const std::size_t c = static_cast<std::size_t>(indices[2]) * 3;
    const Eigen::Vector3d p0(cloud.points[a], cloud.points[a + 1], cloud.points[a + 2]);
    const Eigen::Vector3d p1(cloud.points[b], cloud.points[b + 1], cloud.points[b + 2]);
    const Eigen::Vector3d p2(cloud.points[c], cloud.points[c + 1], cloud.points[c + 2]);
    const Eigen::Vector3d winding = (p1 - p0).cross(p2 - p0).normalized();

    for (int k = 0; k < 3; ++k) {
        const std::size_t s = static_cast<std::size_t>(indices[k]) * 3;
        const Eigen::Vector3d n(cloud.normals[s], cloud.normals[s + 1],
                                cloud.normals[s + 2]);
        MESSAGE("winding normal: ", winding.transpose(), " vertex normal: ",
                n.transpose());
        CHECK(winding.dot(n) > 0.0);
    }
}

TEST_CASE("depth discontinuity strips normals and triangles across the step") {
    const std::uint32_t w = 4;
    const std::uint32_t h = 3;
    std::vector<float> depth(static_cast<std::size_t>(w) * h, 2.0f);
    // Vertical cliff between column 1 and 2: step of 1 m.
    for (std::uint32_t y = 0; y < h; ++y) {
        depth[static_cast<std::size_t>(y) * w + 2] = 3.0f;
        depth[static_cast<std::size_t>(y) * w + 3] = 3.0f;
    }

    UnprojectOptions options;
    options.max_depth_step = 0.5f;
    const auto cloud = unproject_one(depth, w, h, options);

    // Pixels on the step lose their cloud membership: the discontinuity
    // filter drops them in the unprojector.
    std::size_t stepped = 0;
    for (std::size_t i = 0; i < cloud.point_count(); ++i) {
        const std::uint64_t packed = cloud.pixel_xy[i];
        const std::uint32_t x = static_cast<std::uint32_t>(packed & 0xFFFFFFFFull);
        if (x == 1 || x == 2) {
            ++stepped;
        }
    }
    CHECK(stepped == 0);

    // Quads spanning x in {1,2} must not exist.
    std::vector<std::uint32_t> indices;
    auto tri = ScreenSpaceMesher::append_triangles(cloud, 0, indices);
    REQUIRE(tri.is_ok());
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        for (int k = 0; k < 3; ++k) {
            const std::uint64_t packed = cloud.pixel_xy[indices[t + k]];
            const std::uint32_t x = static_cast<std::uint32_t>(packed & 0xFFFFFFFFull);
            CHECK(x != 2u);  // no triangle touches the cliff column
        }
    }
}

TEST_CASE("missing depth neighbours are holes, not discontinuities") {
    // A 0 (no estimate) neighbour is a hole in the depth map, not a real
    // depth step: pixels bordering it must keep their cloud membership.
    const std::uint32_t w = 4;
    const std::uint32_t h = 3;
    std::vector<float> depth(static_cast<std::size_t>(w) * h, 2.0f);
    // Hole column 2: every pixel in it is missing.
    for (std::uint32_t y = 0; y < h; ++y) {
        depth[static_cast<std::size_t>(y) * w + 2] = 0.0f;
    }

    UnprojectOptions options;
    options.min_depth = 0.3f;  // production config: 0-depth pixels are holes
    options.max_depth_step = 0.5f;
    const auto cloud = unproject_one(depth, w, h, options);

    // Column 1 pixels survive next to the hole; column 2 is filtered out
    // only by its own zero depth.
    std::size_t col1 = 0;
    std::size_t col2 = 0;
    for (std::size_t i = 0; i < cloud.point_count(); ++i) {
        const std::uint64_t packed = cloud.pixel_xy[i];
        const std::uint32_t x = static_cast<std::uint32_t>(packed & 0xFFFFFFFFull);
        if (x == 1) {
            ++col1;
        }
        if (x == 2) {
            ++col2;
        }
    }
    CHECK(col1 == h);
    CHECK(col2 == 0);
}

TEST_CASE("full interior is triangulated exactly as 2 triangles per quad") {
    const std::uint32_t w = 8;
    const std::uint32_t h = 6;
    UnprojectOptions options;
    options.max_depth_step = 10.0f;  // keep normals everywhere possible
    const auto cloud = unproject_one(constant_depth(w, h, 2.0f), w, h, options);

    std::vector<std::uint32_t> indices;
    auto tri = ScreenSpaceMesher::append_triangles(cloud, 0, indices);
    REQUIRE(tri.is_ok());

    // Interior quads: (w-1)*(h-1) minus border-stripped rows/columns. With
    // zero normals on x==0 and y==0 pixels, quads need all four corners
    // with normals, so only x>=1 and y>=1 corner quads survive: for an
    // 8x6 grid that's 5*4 = 20 quads? No: quad anchored at (x,y) needs
    // corners (x-1,y-1),(x,y-1),(x-1,y),(x,y); all have x-1>=1 or can be
    // x-1==0 which is zero-normal. Recount: corners with x==0 or y==0 are
    // zero-normal, so anchored quads need x>=2 and y>=2 => (w-2)*(h-2).
    const std::size_t expected_quads =
        static_cast<std::size_t>(w - 2) * (h - 2);
    CHECK(indices.size() == expected_quads * 6);

    // Every triangle is non-degenerate on screen (three distinct pixels).
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        CHECK(indices[t + 0] != indices[t + 1]);
        CHECK(indices[t + 1] != indices[t + 2]);
        CHECK(indices[t + 0] != indices[t + 2]);
    }
}

TEST_CASE("mesher rejects size-inconsistent frames") {
    UnprojectedFrame broken;
    broken.points = {0.0, 0.0, 1.0};
    broken.normals = {};  // wrong size
    broken.pixel_indices = {0};
    broken.pixel_xy = {0};
    std::vector<std::uint32_t> indices;
    auto r = ScreenSpaceMesher::append_triangles(broken, 0, indices);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::InvalidArgument);
}

TEST_CASE("exhausted budget stops meshing with OutOfMemory") {
    auto& budget = camlidar::memory::global_memory_budget();
    budget.reset();
    budget.set_total_ram_bytes(1024);  // 40% = 408 bytes of budget

    const std::uint32_t w = 8;
    const std::uint32_t h = 6;
    const auto cloud =
        unproject_one(constant_depth(w, h, 2.0f), w, h, UnprojectOptions{});

    std::vector<std::uint32_t> indices;
    auto tri = ScreenSpaceMesher::append_triangles(cloud, 0, indices);
    REQUIRE_FALSE(tri.is_ok());
    CHECK(tri.error().code == CoreError::OutOfMemory);
    CHECK(indices.empty());

    // Restore a generous budget so later tests keep accounting enabled
    // without tripping the tiny test cap.
    budget.reset();
    budget.set_total_ram_bytes(8ull * 1024 * 1024 * 1024);
}

TEST_CASE("fused mesh with meshing survives pause/resume bit-exactly") {
    SyntheticFrameSource::Config config;
    config.width = 6;
    config.height = 5;
    config.frame_count = 3;
    config.tag = DepthSource::LidarSceneDepth;
    SyntheticFrameSource source(config);

    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < config.frame_count; ++i) {
        auto frame = source.next_frame(FrameRequest::Next);
        REQUIRE(frame.is_ok());
        auto bytes = camlidar::capture::encode_frame_bytes(frame.value());
        REQUIRE(bytes.is_ok());
        stream.insert(stream.end(), bytes.value().begin(), bytes.value().end());
    }

    FusionOptions options;
    options.max_depth_step = 10.0f;

    // Reference.
    FusionStage reference(options);
    PipelineRunner reference_runner(reference);
    PipelineRunConfig ref_config;
    ref_config.chunk_size_bytes = stream.size();
    auto ref = reference_runner.run(stream.data(), stream.size(), ref_config,
                                    meshing_checkpoint_path().c_str());
    REQUIRE(ref.is_ok());

    // Pause after chunk 1, resume in a fresh stage to completion.
    FusionStage split(options);
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = 97;
    pause_config.pause_after_chunks = 1;
    pause_config.checkpoint_capacity_bytes = 16u * 1024u * 1024u;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   meshing_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);

    auto resumed = split_runner.resume(
        stream.data(), stream.size(),
        PipelineRunConfig{pause_config.chunk_size_bytes, 0,
                          16u * 1024u * 1024u},
        meshing_checkpoint_path().c_str());
    REQUIRE(resumed.is_ok());
    CHECK(resumed.value().final_status == StageStatus::Completed);

    const auto ref_mesh = reference.build_mesh();
    const auto split_mesh = split.build_mesh();
    REQUIRE(ref_mesh.is_ok());
    REQUIRE(split_mesh.is_ok());
    const auto& a = ref_mesh.value();
    const auto& b = split_mesh.value();
    REQUIRE(a.triangle_count() == b.triangle_count());
    REQUIRE(a.vertex_count() == b.vertex_count());
    if (a.vertex_count() != 0) {
        CHECK(std::memcmp(a.vertices(), b.vertices(),
                          a.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }
}
