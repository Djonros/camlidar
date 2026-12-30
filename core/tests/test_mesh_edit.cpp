// MeshEdit overlay tests: sphere crop (whole-triangle gate + orphan
// compaction + uv handling), recenter, scale, no-op byte identity, config
// validation and index validation.

#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "camlidar/capture/MeshEdit.h"

namespace {

using camlidar::capture::MeshEdit;
using camlidar::capture::MeshEditConfig;
using camlidar::capture::MeshEditStats;
using camlidar::CoreError;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;

using Eigen::Vector3f;

MeshVertex vxyz(float x, float y, float z) {
    MeshVertex v;
    v.position = Eigen::Vector3f(x, y, z);
    return v;
}

// Two unit quads sharing an edge at x = 0: the left quad spans x in
// [-1, 0], the right one x in [0, 1], both at z = 0. A crop sphere at
// (-1, 0, 0) with radius 1.1 keeps the left quad, drops the right one and
// the two shared-edge vertices drop only if no kept triangle references
// them - here the left quad owns them, so only the far column drops.
Mesh two_quad_mesh() {
    Mesh mesh;
    // Column x = -1 (vertices 0..3), column x = 0 (4..7), column x = +1
    // (8..11); two quads: between columns 0-1 and 1-2.
    const float xs[3] = {-1.0f, 0.0f, 1.0f};
    for (int c = 0; c < 3; ++c) {
        const std::uint32_t base = static_cast<std::uint32_t>(c * 4);
        mesh.add_vertex(vxyz(xs[c], -0.5f, -0.5f));
        mesh.add_vertex(vxyz(xs[c], -0.5f, 0.5f));
        mesh.add_vertex(vxyz(xs[c], 0.5f, 0.5f));
        mesh.add_vertex(vxyz(xs[c], 0.5f, -0.5f));
        if (c > 0) {
            const std::uint32_t left = static_cast<std::uint32_t>((c - 1) * 4);
            mesh.add_triangle(left + 1, base + 1, base + 2);
            mesh.add_triangle(left + 1, base + 2, left + 2);
        }
    }
    return mesh;
}

}  // namespace

TEST_CASE("mesh edit all flags off leaves bytes untouched") {
    Mesh mesh = two_quad_mesh();
    const std::size_t vc = mesh.vertex_count();
    const std::size_t tc = mesh.triangle_count();
    MeshEditConfig config;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK(mesh.vertex_count() == vc);
    CHECK(mesh.triangle_count() == tc);
    CHECK_FALSE(result.value().any());
}

TEST_CASE("mesh edit sphere crop keeps inside triangles and orphans drop") {
    Mesh mesh = two_quad_mesh();
    MeshEditConfig config;
    config.crop_enabled = true;
    // Sphere around the left column: covers columns x = -1 and x = 0
    // (corner distance sqrt(1.5) ~ 1.22 < 1.5); the right column x = +1
    // (distance sqrt(4.5) ~ 2.12) falls outside. Quad B (x = 0..+1) drops.
    config.crop_center[0] = -1.0;
    config.crop_center[1] = 0.0;
    config.crop_center[2] = 0.0;
    config.crop_radius = 1.5;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK(result.value().crop_triangles_dropped == 2);
    // Only the surviving quad's corners stay: old vertices 1, 2, 5, 6.
    // Columns' outer corners (0, 3, 4, 7) and the far column (8..11) are
    // orphaned by the dropped quad.
    CHECK(result.value().crop_vertices_dropped == 8);
    CHECK(mesh.vertex_count() == 4);
    CHECK(mesh.triangle_count() == 2);
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        for (int k = 0; k < 3; ++k) {
            CHECK(mesh.indices()[t * 3 + static_cast<std::size_t>(k)] < 4);
        }
    }
}

TEST_CASE("mesh edit crop keeps colours with their vertices") {
    Mesh mesh = two_quad_mesh();
    std::vector<std::uint8_t> rgb;
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        rgb.insert(rgb.end(), 3, static_cast<std::uint8_t>(10 * i));
    }
    mesh.set_colors(rgb);
    MeshEditConfig config;
    config.crop_enabled = true;
    config.crop_center[0] = -1.0;
    config.crop_radius = 1.5;
    REQUIRE(MeshEdit::apply(config, mesh).is_ok());
    // Survivors are the old vertices 1, 2, 5, 6 (see above).
    REQUIRE(mesh.has_colors());
    REQUIRE(mesh.vertex_count() == 4);
    const int expected[4] = {10, 20, 50, 60};
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(static_cast<int>(mesh.colors()[3 * i + 2]) == expected[i]);
    }
}

TEST_CASE("mesh edit crop keeps boundary vertices exactly on the sphere") {
    Mesh mesh;
    // A single triangle: one vertex at radius exactly R, two at the center.
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(1.0f, 0.0f, 0.0f));
    mesh.add_triangle(0, 1, 2);
    MeshEditConfig config;
    config.crop_enabled = true;
    config.crop_center[0] = 0.0;
    config.crop_radius = 1.0;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    // Boundary counts as inside (<=): triangle survives.
    CHECK(mesh.triangle_count() == 1);
}

TEST_CASE("mesh edit crop drops uvs in lockstep") {
    Mesh mesh = two_quad_mesh();
    for (std::uint32_t i = 0; i < 12; ++i) {
        mesh.add_uv(static_cast<float>(i) * 0.01f, 1.0f - static_cast<float>(i) * 0.01f);
    }
    MeshEditConfig config;
    config.crop_enabled = true;
    config.crop_center[0] = -1.0;
    config.crop_radius = 1.5;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK(mesh.has_uvs());
    CHECK(mesh.vertex_count() == 4);
    // Kept vertex 0 is old vertex 1 (uv 0.01, 0.99).
    CHECK(mesh.uvs()[0] == doctest::Approx(0.01f));
    CHECK(mesh.uvs()[1] == doctest::Approx(0.99f));
    // Kept vertex 1 is old vertex 2 (uv 0.02, 0.98).
    CHECK(mesh.uvs()[2] == doctest::Approx(0.02f));
    CHECK(mesh.uvs()[3] == doctest::Approx(0.98f));
}

TEST_CASE("mesh edit recenter moves the bbox center to the origin") {
    Mesh mesh;
    // Axis-aligned bbox [1, 2] x [-2, 2] x [3, 5]: center (1.5, 0, 4).
    mesh.add_vertex(vxyz(1.0f, -2.0f, 3.0f));
    mesh.add_vertex(vxyz(2.0f, 2.0f, 5.0f));
    mesh.add_vertex(vxyz(1.0f, 2.0f, 3.0f));
    mesh.add_triangle(0, 1, 2);
    MeshEditConfig config;
    config.recenter_enabled = true;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK(result.value().recentered_vertices == 3);
    const MeshVertex& a = mesh.vertices()[0];
    CHECK(a.position.x() == doctest::Approx(-0.5f));
    CHECK(a.position.y() == doctest::Approx(-2.0f));
    CHECK(a.position.z() == doctest::Approx(-1.0f));
    const MeshVertex& b = mesh.vertices()[1];
    CHECK(b.position.x() == doctest::Approx(0.5f));
    CHECK(b.position.z() == doctest::Approx(1.0f));
}

TEST_CASE("mesh edit scale acts after recenter around the mesh center") {
    Mesh mesh;
    mesh.add_vertex(vxyz(1.0f, 0.0f, 3.0f));
    mesh.add_vertex(vxyz(3.0f, 0.0f, 3.0f));
    mesh.add_vertex(vxyz(2.0f, 0.0f, 5.0f));
    mesh.add_triangle(0, 1, 2);
    MeshEditConfig config;
    config.recenter_enabled = true;
    config.scale_enabled = true;
    config.scale_factor = 2.0;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    // Bbox center (2, 0, 4); after recenter vertex 0 sits at (-1, 0, -1);
    // after the 2x scale: (-2, 0, -2).
    const MeshVertex& a = mesh.vertices()[0];
    CHECK(a.position.x() == doctest::Approx(-2.0f));
    CHECK(a.position.z() == doctest::Approx(-2.0f));
    // The bbox center stays at the origin (scale around the center), so
    // the scaled bbox is symmetric: extents doubled.
    Vector3f minc = mesh.vertices()[0].position;
    Vector3f maxc = mesh.vertices()[0].position;
    for (std::size_t i = 1; i < mesh.vertex_count(); ++i) {
        minc = minc.cwiseMin(mesh.vertices()[i].position);
        maxc = maxc.cwiseMax(mesh.vertices()[i].position);
    }
    CHECK(minc.x() == doctest::Approx(-2.0f));
    CHECK(maxc.x() == doctest::Approx(2.0f));
    CHECK(minc.z() == doctest::Approx(-2.0f));
    CHECK(maxc.z() == doctest::Approx(2.0f));
}

TEST_CASE("mesh edit combined crop then recenter then scale") {
    Mesh mesh = two_quad_mesh();
    MeshEditConfig config;
    config.crop_enabled = true;
    config.crop_center[0] = -1.0;
    config.crop_radius = 1.5;
    config.recenter_enabled = true;
    config.scale_enabled = true;
    config.scale_factor = 0.5;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    REQUIRE(mesh.vertex_count() == 4);
    // The crop keeps x in [-1, 0]; the bbox center is x = -0.5; after
    // recenter max x is +0.5; after 0.5x scale max x is 0.25.
    float max_x = -1000.0f;
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        if (mesh.vertices()[i].position.x() > max_x) {
            max_x = mesh.vertices()[i].position.x();
        }
    }
    CHECK(max_x == doctest::Approx(0.25f));
}

TEST_CASE("mesh edit scale factor 1 keeps counters at zero") {
    Mesh mesh = two_quad_mesh();
    MeshEditConfig config;
    config.scale_enabled = true;
    config.scale_factor = 1.0;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK_FALSE(result.value().any());
    CHECK(mesh.vertex_count() == 12);
}

TEST_CASE("mesh edit rejects invalid sphere and scale configs") {
    Mesh mesh = two_quad_mesh();
    MeshEditConfig config;
    config.crop_enabled = true;
    config.crop_radius = 0.0;
    CHECK_FALSE(MeshEdit::apply(config, mesh).is_ok());
    config.crop_radius = -1.0;
    CHECK_FALSE(MeshEdit::apply(config, mesh).is_ok());
    config.crop_radius = std::nan("");
    CHECK_FALSE(MeshEdit::apply(config, mesh).is_ok());
    config.crop_radius = 0.5;
    config.crop_center[1] = std::nan("");
    CHECK_FALSE(MeshEdit::apply(config, mesh).is_ok());

    MeshEditConfig bad_scale;
    bad_scale.scale_enabled = true;
    bad_scale.scale_factor = 0.0;
    CHECK_FALSE(MeshEdit::apply(bad_scale, mesh).is_ok());
    bad_scale.scale_factor = -2.0;
    CHECK_FALSE(MeshEdit::apply(bad_scale, mesh).is_ok());
    bad_scale.scale_factor = std::nan("");
    CHECK_FALSE(MeshEdit::apply(bad_scale, mesh).is_ok());
    CHECK(mesh.vertex_count() == 12);
}

TEST_CASE("mesh edit rejects out-of-range indices") {
    Mesh mesh;
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(1.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.0f, 1.0f, 0.0f));
    mesh.add_triangle(0, 1, 99);
    MeshEditConfig config;
    config.recenter_enabled = true;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE_FALSE(result.is_ok());
    CHECK(result.error().code == CoreError::InvalidArgument);
}

TEST_CASE("mesh edit compact drops orphan vertices and remaps uvs") {
    Mesh mesh;
    mesh.add_vertex(vxyz(0.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(1.0f, 0.0f, 0.0f));
    mesh.add_vertex(vxyz(0.0f, 1.0f, 0.0f));
    mesh.add_vertex(vxyz(9.0f, 9.0f, 9.0f));
    mesh.add_uv(0.0f, 0.0f);
    mesh.add_uv(1.0f, 0.0f);
    mesh.add_uv(0.0f, 1.0f);
    mesh.add_uv(9.9f, 9.9f);
    mesh.add_triangle(0, 1, 2);
    const auto compacted = MeshEdit::compact(mesh);
    REQUIRE(compacted.is_ok());
    CHECK(mesh.vertex_count() == 3);
    CHECK(mesh.has_uvs());
    CHECK(mesh.triangle_count() == 1);
    CHECK(mesh.indices()[2] == 2);
    // Third kept vertex is old vertex 2 (uv 0.0, 1.0).
    CHECK(mesh.uvs()[4] == doctest::Approx(0.0f));
    CHECK(mesh.uvs()[5] == doctest::Approx(1.0f));
}

TEST_CASE("mesh edit empty mesh is a valid no-op") {
    Mesh mesh;
    MeshEditConfig config;
    config.crop_enabled = true;
    config.recenter_enabled = true;
    config.scale_enabled = true;
    config.scale_factor = 3.0;
    const auto result = MeshEdit::apply(config, mesh);
    REQUIRE(result.is_ok());
    CHECK(mesh.vertex_count() == 0);
    CHECK(mesh.triangle_count() == 0);
}
