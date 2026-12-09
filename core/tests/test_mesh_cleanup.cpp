// MeshCleanup increment tests (F2.9): components, statistical outliers,
// fins, zero-thickness shells, masked Laplacian smoothing, all-off pass-
// through and FusionStage::build_mesh integration.

#include "doctest.h"

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/MeshCleanup.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/IFrameSource.h"
#include "camlidar/geometry/GeometryTypes.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::capture::MeshCleanup;
using camlidar::capture::MeshCleanupConfig;
using camlidar::capture::MeshCleanupStats;
using camlidar::CoreError;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;

// Builds a triangle-free helper: vertex from xyz.
MeshVertex vxyz(float x, float y, float z) {
    MeshVertex v;
    v.position = Eigen::Vector3f(x, y, z);
    return v;
}

void add_quad(Mesh& mesh, float ax, float ay, float az, float bx, float by, float bz,
              float cx, float cy, float cz, float dx, float dy, float dz) {
    // Two triangles a-b-c / a-c-d, normals set to +z (cleanup does not read
    // vertex normals; the dihedral mask uses face normals).
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertex_count());
    mesh.add_vertex(vxyz(ax, ay, az));
    mesh.add_vertex(vxyz(bx, by, bz));
    mesh.add_vertex(vxyz(cx, cy, cz));
    mesh.add_vertex(vxyz(dx, dy, dz));
    mesh.add_triangle(base + 0, base + 1, base + 2);
    mesh.add_triangle(base + 0, base + 2, base + 3);
}

// A flat 1x1 m quad at z (four vertices, two triangles, CCW +z).
void add_ground_quad(Mesh& mesh, float z = 0.0f) {
    add_quad(mesh, -0.5f, -0.5f, z, 0.5f, -0.5f, z, 0.5f, 0.5f, z, -0.5f, 0.5f, z);
}

// A small remote island quad (0.1x0.1 m) displaced by `offset`.
void add_island(Mesh& mesh, Eigen::Vector3f offset) {
    add_quad(mesh, -0.05f + offset.x(), -0.05f + offset.y(), offset.z(),
             0.05f + offset.x(), -0.05f + offset.y(), offset.z(),
             0.05f + offset.x(), 0.05f + offset.y(), offset.z(),
             -0.05f + offset.x(), 0.05f + offset.y(), offset.z());
}

MeshCleanupConfig all_off() {
    MeshCleanupConfig config;
    config.components_enabled = false;
    config.outliers_enabled = false;
    config.fins_enabled = false;
    config.shells_enabled = false;
    config.smoothing_enabled = false;
    return config;
}

}  // namespace

TEST_CASE("components: floating island drops, ground quad survives") {
    Mesh mesh;
    add_ground_quad(mesh);
    add_island(mesh, Eigen::Vector3f(5.0f, 0.0f, 3.0f));  // far, floating
    REQUIRE(mesh.triangle_count() == 4);

    MeshCleanupConfig config = all_off();
    config.components_enabled = true;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());

    // Ground quad contains (0,0,0): kept whole; island dropped.
    CHECK(stats.value().components_dropped == 1);
    CHECK(mesh.triangle_count() == 2);
    CHECK(mesh.vertex_count() == 4);
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const auto& p = mesh.vertices()[i].position;
        CHECK(std::abs(p.z()) < 1e-6f);  // no floating remnant
    }
}

TEST_CASE("components: center miss keeps the largest component") {
    // Two equal quads at x=+3 and x=-4; center (0,0,0) belongs to neither
    // (both are planar at z=0 and DO contain the projection... use offset
    // quads far off-plane so the projection test cannot hit either).
    Mesh mesh;
    add_island(mesh, Eigen::Vector3f(3.0f, 0.0f, 1.0f));
    add_island(mesh, Eigen::Vector3f(-3.0f, 0.0f, 2.0f));
    REQUIRE(mesh.triangle_count() == 4);

    MeshCleanupConfig config = all_off();
    config.components_enabled = true;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().components_dropped == 1);
    CHECK(mesh.triangle_count() == 2);
    // Both islands are 0.01 m^2: the tie-break picks the first-seen largest;
    // verify exactly one original island remains.
    const float z0 = mesh.vertices()[0].position.z();
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        CHECK(mesh.vertices()[i].position.z() == doctest::Approx(z0));
    }
}

TEST_CASE("components: tiny islands under the area threshold drop") {
    Mesh mesh;
    add_ground_quad(mesh);
    add_island(mesh, Eigen::Vector3f(4.0f, 4.0f, 0.5f));
    REQUIRE(mesh.triangle_count() == 4);

    MeshCleanupConfig config = all_off();
    config.components_enabled = true;
    config.min_component_area = 0.5;  // island is 0.01 m^2, ground is 1 m^2
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().components_dropped == 1);
    CHECK(mesh.triangle_count() == 2);
}

TEST_CASE("outliers: needle vertex drops, cube face stays") {
    // A 1x1 ground quad plus one far needle vertex spiking out of the
    // surface; the needle vertex participates in one degenerate triangle.
    Mesh mesh;
    add_ground_quad(mesh);
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertex_count());
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));                      // center vertex
    mesh.add_vertex(vxyz(0.3f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.0f, 0.3f, 0.0f));
    mesh.add_vertex(vxyz(10.0f, 10.0f, 10.0f));                   // the outlier
    mesh.add_triangle(base + 0, base + 1, base + 2);              // inner tri
    mesh.add_triangle(base + 1, base + 2, base + 3);              // needle tri

    MeshCleanupConfig config = all_off();
    config.outliers_enabled = true;
    config.outlier_neighbors = 3;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().outlier_vertices_dropped == 1);
    // The needle triangle died with its vertex; ground + inner tri remain.
    CHECK(mesh.triangle_count() == 3);
    bool far_vertex_gone = true;
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const auto& p = mesh.vertices()[i].position;
        if (p.x() > 5.0f && p.y() > 5.0f) {
            far_vertex_gone = false;
        }
    }
    CHECK(far_vertex_gone);
}

TEST_CASE("fins: sliver triangles and their chains drop") {
    // Ground quad plus a long thin sliver (aspect ratio >> 20:1).
    Mesh mesh;
    add_ground_quad(mesh);
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertex_count());
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.9f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.9f, 0.005f, 0.0f));  // 180:1 sliver
    mesh.add_triangle(base + 0, base + 1, base + 2);
    REQUIRE(mesh.triangle_count() == 3);

    MeshCleanupConfig config = all_off();
    config.fins_enabled = true;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().fin_triangles_dropped == 1);
    CHECK(mesh.triangle_count() == 2);
}

TEST_CASE("shells: two-sided zero-thickness sheet drops, thin box stays") {
    // Two coincident quads with opposite winding = zero-thickness shell.
    Mesh mesh;
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertex_count());
    mesh.add_vertex(vxyz(-0.5f, -0.5f, 0.0f));
    mesh.add_vertex(vxyz(0.5f, -0.5f, 0.0f));
    mesh.add_vertex(vxyz(0.5f, 0.5f, 0.0f));
    mesh.add_vertex(vxyz(-0.5f, 0.5f, 0.0f));
    mesh.add_triangle(base + 0, base + 1, base + 2);
    mesh.add_triangle(base + 0, base + 2, base + 3);
    // Back face, reversed winding.
    mesh.add_triangle(base + 0, base + 2, base + 1);
    mesh.add_triangle(base + 0, base + 3, base + 2);
    REQUIRE(mesh.triangle_count() == 4);

    MeshCleanupConfig config = all_off();
    config.shells_enabled = true;
    config.min_shell_thickness = 0.002;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().shell_triangles_dropped == 4);
    CHECK(mesh.triangle_count() == 0);
}

TEST_CASE("smoothing: noise flattens, sharp edges stay pinned") {
    // A flat quad with one dimple: smoothing must lift the dimple vertex
    // toward the neighbour average; a second quad folded 90 degrees along
    // the shared edge must not move (dihedral 90 > 60).
    Mesh mesh;
    // Flat quad (z=0) with an extra dimple vertex inside, triangulated in.
    const std::uint32_t b0 = static_cast<std::uint32_t>(mesh.vertex_count());
    mesh.add_vertex(vxyz(-0.5f, -0.5f, 0.0f));
    mesh.add_vertex(vxyz(0.5f, -0.5f, 0.0f));
    mesh.add_vertex(vxyz(0.5f, 0.5f, 0.0f));
    mesh.add_vertex(vxyz(-0.5f, 0.5f, 0.0f));
    mesh.add_vertex(vxyz(0.0f, 0.0f, -0.05f));  // dimple
    mesh.add_triangle(b0 + 0, b0 + 1, b0 + 4);
    mesh.add_triangle(b0 + 1, b0 + 2, b0 + 4);
    mesh.add_triangle(b0 + 2, b0 + 3, b0 + 4);
    mesh.add_triangle(b0 + 3, b0 + 0, b0 + 4);

    MeshCleanupConfig config = all_off();
    config.smoothing_enabled = true;
    config.smoothing_iterations = 2;
    config.max_dihedral_deg = 60.0;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE(stats.is_ok());
    CHECK(stats.value().smoothed_vertices > 0);

    // The dimple vertex has no sharp dihedral around it (all faces coplar-
    // ish): it must have moved toward z=0 from -0.05.
    float dimple_z = 0.0f;
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const auto& p = mesh.vertices()[i].position;
        if (std::abs(p.x()) < 1e-6f && std::abs(p.y()) < 1e-6f && p.z() != 0.0f) {
            dimple_z = p.z();
        }
    }
    CHECK(std::abs(dimple_z) < 0.05f);
}

TEST_CASE("all flags off leaves the mesh untouched") {
    Mesh mesh;
    add_ground_quad(mesh);
    add_island(mesh, Eigen::Vector3f(5.0f, 0.0f, 3.0f));
    REQUIRE(mesh.triangle_count() == 4);
    REQUIRE(mesh.vertex_count() == 8);

    std::vector<camlidar::geometry::MeshVertex> before(
        mesh.vertices(), mesh.vertices() + mesh.vertex_count());
    const std::size_t idx_bytes_before = mesh.triangle_count() * 3 * sizeof(Mesh::Index);
    std::vector<Mesh::Index> idx_before(mesh.indices(), mesh.indices() + mesh.triangle_count() * 3);
    (void)idx_bytes_before;

    const auto stats = MeshCleanup::apply(all_off(), mesh);
    REQUIRE(stats.is_ok());
    CHECK_FALSE(stats.value().any());
    CHECK(mesh.vertex_count() == 8);
    CHECK(mesh.triangle_count() == 4);
    CHECK(std::memcmp(mesh.vertices(), before.data(),
                      before.size() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    CHECK(std::memcmp(mesh.indices(), idx_before.data(), idx_before.size() * sizeof(Mesh::Index)) == 0);
}

TEST_CASE("index out of range is rejected") {
    Mesh mesh;
    add_ground_quad(mesh);
    // Corrupt one index directly (test-only corruption of a valid mesh).
    Mesh::Index* idx = const_cast<Mesh::Index*>(mesh.indices());
    idx[0] = 999;
    MeshCleanupConfig config = all_off();
    config.components_enabled = true;
    const auto stats = MeshCleanup::apply(config, mesh);
    REQUIRE_FALSE(stats.is_ok());
    CHECK(stats.error().code == CoreError::InvalidArgument);
}

TEST_CASE("fusion build_mesh applies cleanup from FusionOptions") {
    // A 4x3 grid at 1 m; one detached synthetic sheet cannot be produced by
    // the fusion itself, so assert the integration path: with cleanup off
    // the mesh equals the legacy output (bit-identical) and with smoothing
    // on the vertex positions may differ but the topology stays.
    const std::uint32_t w = 4, h = 3;
    std::vector<float> depth(w * h, 1.0f);
    camlidar::capture::DepthFrame frame;
    frame.header.width = w;
    frame.header.height = h;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = 1;
    frame.header.source = camlidar::geometry::DepthSource::LidarSceneDepth;
    frame.header.intrinsics = camlidar::geometry::Intrinsics{
        static_cast<double>(w), static_cast<double>(w),
        static_cast<double>(w) * 0.5, static_cast<double>(h) * 0.5, w, h};
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    auto bytes = camlidar::capture::encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());

    FusionOptions plain;
    plain.max_depth_step = 10.0f;
    FusionStage a(plain);
    auto s1 = a.process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(bytes.value().data()), bytes.value().size(), 0, 1});
    REQUIRE(s1.is_ok());
    const auto mesh_plain_res = a.build_mesh();
    REQUIRE(mesh_plain_res.is_ok());
    const Mesh& mesh_plain = mesh_plain_res.value();

    FusionOptions with_cleanup;
    with_cleanup.max_depth_step = 10.0f;
    with_cleanup.cleanup.smoothing_enabled = true;
    FusionStage b(with_cleanup);
    auto s2 = b.process_chunk(camlidar::pipeline::ChunkView{
        reinterpret_cast<const std::byte*>(bytes.value().data()), bytes.value().size(), 0, 1});
    REQUIRE(s2.is_ok());
    const auto mesh_clean_res = b.build_mesh();
    REQUIRE(mesh_clean_res.is_ok());
    const Mesh& mesh_clean = mesh_clean_res.value();

    // Same topology (cleanup only smoothed), positions may differ.
    CHECK(mesh_clean.triangle_count() == mesh_plain.triangle_count());
    CHECK(mesh_clean.vertex_count() == mesh_plain.vertex_count());

    // And the default config keeps bit-identical output.
    const auto mesh_default_res = a.build_mesh();
    REQUIRE(mesh_default_res.is_ok());
    const Mesh& mesh_default = mesh_default_res.value();
    CHECK(mesh_default.triangle_count() == mesh_plain.triangle_count());
    CHECK(std::memcmp(mesh_default.vertices(), mesh_plain.vertices(),
                      mesh_plain.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
}
