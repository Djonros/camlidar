// STL writer tests: binary layout (80+4+50n), little-endian float bits,
// facet normals, round-trip through a minimal parser, ASCII determinism,
// validation and the entitlement gate.

#include "doctest.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/export/StlWriter.h"
#include "camlidar/geometry/Mesh.h"
#include "camlidar/license/Entitlement.h"
#include "camlidar/license/LicenseTypes.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::export_::ExportOptions;
using camlidar::export_::Format;
using camlidar::export_::StlFormat;
using camlidar::export_::StlWriter;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;
using camlidar::license::Entitlement;
using camlidar::license::LicensePayload;
using camlidar::license::Product;

std::string stl_path(const char* suffix) {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_test" + suffix + ".stl";
#else
    return std::string("/tmp/camlidar_test") + suffix + ".stl";
#endif
}

std::vector<char> read_all(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    REQUIRE(f != nullptr);
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    std::vector<char> data(static_cast<std::size_t>(size));
    const std::size_t got = std::fread(data.data(), 1, data.size(), f);
    std::fclose(f);
    CHECK(got == data.size());
    return data;
}

bool file_exists(const std::string& path) {
#if defined(_WIN32)
    const DWORD attrs = GetFileAttributesA(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES;
#else
    return access(path.c_str(), F_OK) == 0;
#endif
}

// Right triangle in the z = 0.5 plane, plus a degenerate face (repeated
// vertex) to pin zero-normal handling.
Mesh make_mesh() {
    Mesh mesh;
    mesh.reserve(4, 2);
    const MeshVertex verts[4] = {
        {{0.f, 0.f, 0.5f}, {0.f, 0.f, 1.f}},
        {{2.f, 0.f, 0.5f}, {0.f, 0.f, 1.f}},
        {{0.f, 2.f, 0.5f}, {0.f, 0.f, 1.f}},
        {{1.f, 1.f, 0.5f}, {0.f, 0.f, 1.f}},
    };
    for (const auto& v : verts) {
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(3, 3, 3);  // degenerate
    return mesh;
}

float read_f32le(const std::vector<char>& data, std::size_t offset) {
    std::uint32_t bits = 0;
    for (int i = 0; i < 4; ++i) {
        bits |= static_cast<std::uint32_t>(
                    static_cast<std::uint8_t>(data[offset + static_cast<std::size_t>(i)]))
                << (8 * i);
    }
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

void ensure_test_entitlement() {
    auto& entitlement = Entitlement::instance();
    if (!entitlement.has_license()) {
        LicensePayload payload;
        payload.product = Product::OneTime;
        payload.issued_unix = 100;
        REQUIRE(entitlement.install_verified(payload, 200, nullptr).is_ok());
    }
}

}  // namespace

TEST_CASE("binary STL layout: header, count, exact size") {
    ensure_test_entitlement();
    const std::string path = stl_path("_bin");
    const Mesh mesh = make_mesh();

    StlWriter writer(StlFormat::Binary);
    REQUIRE(writer.format() == Format::Stl);
    auto written = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE(written.is_ok());

    const auto raw = read_all(path);
    // 80-byte header must not start with "solid".
    CHECK(raw.size() == 84 + 2 * 50);
    CHECK(std::memcmp(raw.data(), "solid", 5) != 0);
    CHECK(std::memcmp(raw.data(), "camlidar", 8) == 0);

    const std::uint32_t count =
        static_cast<std::uint32_t>(static_cast<std::uint8_t>(raw[80])) |
        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(raw[81])) << 8) |
        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(raw[82])) << 16) |
        (static_cast<std::uint32_t>(static_cast<std::uint8_t>(raw[83])) << 24);
    CHECK(count == 2);

    // Attribute byte count of every triangle stays zero.
    for (std::size_t t = 0; t < 2; ++t) {
        const std::size_t attr = 84 + t * 50 + 48;
        CHECK(static_cast<std::uint8_t>(raw[attr]) == 0);
        CHECK(static_cast<std::uint8_t>(raw[attr + 1]) == 0);
    }
    std::remove(path.c_str());
}

TEST_CASE("binary STL preserves float32 bits verbatim") {
    ensure_test_entitlement();
    const std::string path = stl_path("_bits");

    Mesh mesh;
    mesh.reserve(3, 1);
    const float xs[3] = {123456.79f, -0.00041937604f, 6.02e23f};
    const float zs[3] = {0.5f, -1.25f, 1.5e-8f};
    for (int i = 0; i < 3; ++i) {
        MeshVertex v;
        v.position = Eigen::Vector3f(xs[i], -xs[i] * 0.5f, zs[i]);
        v.normal = Eigen::Vector3f(0.f, 0.f, 1.f);
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);

    StlWriter writer(StlFormat::Binary);
    REQUIRE(writer.write(mesh, path.c_str(), ExportOptions{}).is_ok());

    const auto raw = read_all(path);
    REQUIRE(raw.size() == 84 + 50);
    // Vertex 0 = first corner of the facet: floats at 84+12 .. 84+12+12.
    // Every stored value must equal the mesh float bit-for-bit.
    const float expect[9] = {
        xs[0], -xs[0] * 0.5f, zs[0],
        xs[1], -xs[1] * 0.5f, zs[1],
        xs[2], -xs[2] * 0.5f, zs[2],
    };
    for (int v = 0; v < 3; ++v) {
        for (int c = 0; c < 3; ++c) {
            const float decoded =
                read_f32le(raw, 84 + 12 + static_cast<std::size_t>(v) * 12 +
                                    static_cast<std::size_t>(c) * 4);
            const float wanted = expect[v * 3 + c];
            CHECK(std::memcmp(&decoded, &wanted, sizeof(float)) == 0);
        }
    }
    std::remove(path.c_str());
}

TEST_CASE("facet normal is the unit cross product; degenerate gets zero") {
    ensure_test_entitlement();
    const std::string path = stl_path("_norm");
    const Mesh mesh = make_mesh();

    StlWriter writer(StlFormat::Binary);
    REQUIRE(writer.write(mesh, path.c_str(), ExportOptions{}).is_ok());
    const auto raw = read_all(path);

    // First facet normal at 84: e1=(2,0,0), e2=(0,2,0) -> (0,0,1).
    const float nx = read_f32le(raw, 84);
    const float ny = read_f32le(raw, 84 + 4);
    const float nz = read_f32le(raw, 84 + 8);
    CHECK(nx == 0.0f);
    CHECK(ny == 0.0f);
    CHECK(nz == 1.0f);

    // Degenerate facet (all corners equal) at 84+50: zero normal.
    const float dx = read_f32le(raw, 84 + 50);
    const float dy = read_f32le(raw, 84 + 50 + 4);
    const float dz = read_f32le(raw, 84 + 50 + 8);
    CHECK(dx == 0.0f);
    CHECK(dy == 0.0f);
    CHECK(dz == 0.0f);
    std::remove(path.c_str());
}

TEST_CASE("binary STL output is byte-identical across repeated writes") {
    ensure_test_entitlement();
    const std::string path_a = stl_path("_det_a");
    const std::string path_b = stl_path("_det_b");
    const Mesh mesh = make_mesh();

    StlWriter w1;
    StlWriter w2;
    REQUIRE(w1.write(mesh, path_a.c_str(), ExportOptions{}).is_ok());
    REQUIRE(w2.write(mesh, path_b.c_str(), ExportOptions{}).is_ok());

    const auto a = read_all(path_a);
    const auto b = read_all(path_b);
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size()) == 0);
    std::remove(path_a.c_str());
    std::remove(path_b.c_str());
}

TEST_CASE("ascii STL is well-formed and deterministic") {
    ensure_test_entitlement();
    const std::string path_a = stl_path("_asc_a");
    const std::string path_b = stl_path("_asc_b");
    const Mesh mesh = make_mesh();

    StlWriter writer(StlFormat::Ascii);
    REQUIRE(writer.write(mesh, path_a.c_str(), ExportOptions{}).is_ok());
    REQUIRE(writer.write(mesh, path_b.c_str(), ExportOptions{}).is_ok());

    const std::string text(read_all(path_a).data(), read_all(path_a).size());
    CHECK(text.rfind("solid camlidar\n", 0) == 0);
    CHECK(text.find("facet normal 0 0 1\n") != std::string::npos);
    CHECK(text.find("vertex 0 0 0.5\n") != std::string::npos);
    CHECK(text.find("vertex 2 0 0.5\n") != std::string::npos);
    CHECK(text.find("endsolid camlidar\n") == text.size() - std::strlen("endsolid camlidar\n"));

    const auto a = read_all(path_a);
    const auto b = read_all(path_b);
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size()) == 0);
    std::remove(path_a.c_str());
    std::remove(path_b.c_str());
}

TEST_CASE("STL writer rejects empty meshes, bad precision, NaN, bad indices") {
    ensure_test_entitlement();
    const std::string path = stl_path("_rej");

    Mesh empty;
    StlWriter writer;
    auto r1 = writer.write(empty, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r1.is_ok());
    CHECK(r1.error().code == CoreError::InvalidArgument);

    const Mesh mesh = make_mesh();
    ExportOptions bad_precision;
    bad_precision.float_precision = 0;
    auto r2 = writer.write(mesh, path.c_str(), bad_precision);
    REQUIRE_FALSE(r2.is_ok());
    CHECK(r2.error().code == CoreError::InvalidArgument);

    Mesh nan_mesh;
    MeshVertex bad;
    bad.position = Eigen::Vector3f(0.f, 0.f, std::nanf(""));
    nan_mesh.add_vertex(bad);
    nan_mesh.add_triangle(0, 0, 0);
    auto r3 = writer.write(nan_mesh, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r3.is_ok());
    CHECK(r3.error().code == CoreError::InvalidArgument);

    // Index out of range must be rejected, not crash.
    Mesh bad_index;
    bad_index.add_vertex(MeshVertex{});
    bad_index.add_triangle(0, 5, 0);
    auto r4 = writer.write(bad_index, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r4.is_ok());
    CHECK(r4.error().code == CoreError::InvalidArgument);

    CHECK_FALSE(file_exists(path));
}

TEST_CASE("STL export is gated behind the entitlement") {
    const std::string path = stl_path("_gate");
    const Mesh mesh = make_mesh();
    StlWriter writer;

    Entitlement::instance().clear();
    if (file_exists(path)) {
        std::remove(path.c_str());
    }

    auto blocked = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(blocked.is_ok());
    CHECK(blocked.error().code == CoreError::LicenseRequired);
    CHECK_FALSE(file_exists(path));

    ensure_test_entitlement();
    REQUIRE(writer.write(mesh, path.c_str(), ExportOptions{}).is_ok());
    CHECK(file_exists(path));
    std::remove(path.c_str());

    Entitlement::instance().clear();
}

TEST_CASE("null path is rejected before the entitlement gate") {
    Entitlement::instance().clear();
    const Mesh mesh = make_mesh();
    StlWriter writer;
    auto r = writer.write(mesh, nullptr, ExportOptions{});
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::InvalidArgument);
}
