#include "doctest.h"

#include "camlidar/geometry/Mesh.h"
#include "camlidar/export/ObjWriter.h"
#include "camlidar/export/PlyWriter.h"
#include "camlidar/license/Entitlement.h"
#include "camlidar/license/LicenseTypes.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;
using camlidar::export_::ExportOptions;
using camlidar::export_::PlyWriter;

std::string ply_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_test.ply";
#else
    return std::string("/tmp/camlidar_test.ply");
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

// Minimal ASCII PLY re-parser for round-trip verification: pulls vertex
// float values back out after the header.
struct ParsedPly {
    std::size_t vertex_count = 0;
    std::size_t face_count = 0;
    std::vector<float> vertex_values;  // 6 per vertex: x y z nx ny nz
    std::vector<int> faces;            // 3 per face
};

ParsedPly parse_ascii_ply(const std::vector<char>& raw) {
    std::string text(raw.data(), raw.size());
    const std::size_t header_end = text.find("end_header\n");
    REQUIRE(header_end != std::string::npos);
    const std::string header = text.substr(0, header_end);
    const std::string body = text.substr(header_end + std::strlen("end_header\n"));

    ParsedPly parsed;
    const std::size_t vpos = header.find("element vertex ");
    REQUIRE(vpos != std::string::npos);
    parsed.vertex_count =
        static_cast<std::size_t>(std::atoi(header.c_str() + vpos + std::strlen("element vertex ")));
    const std::size_t fpos = header.find("element face ");
    REQUIRE(fpos != std::string::npos);
    parsed.face_count =
        static_cast<std::size_t>(std::atoi(header.c_str() + fpos + std::strlen("element face ")));

    parsed.vertex_values.reserve(parsed.vertex_count * 6);
    const char* cursor = body.c_str();
    char* end = nullptr;
    for (std::size_t v = 0; v < parsed.vertex_count * 6; ++v) {
        parsed.vertex_values.push_back(std::strtof(cursor, &end));
        cursor = end;
    }
    parsed.faces.reserve(parsed.face_count * 3);
    for (std::size_t t = 0; t < parsed.face_count; ++t) {
        long prefix = std::strtol(cursor, &end, 10);  // the "3" marker
        cursor = end;
        CHECK(prefix == 3);
        for (int i = 0; i < 3; ++i) {
            parsed.faces.push_back(static_cast<int>(std::strtol(cursor, &end, 10)));
            cursor = end;
        }
    }
    return parsed;
}

// Exports require an active entitlement (docs/monetization.md). Tests here
// exercise the writer itself, so they install a policy-verified license when
// the entitlement is empty. The gate behaviour itself is covered in
// test_license.cpp, which clears the singleton explicitly.
void ensure_test_entitlement() {
    auto& entitlement = camlidar::license::Entitlement::instance();
    if (!entitlement.has_license()) {
        camlidar::license::LicensePayload payload;
        payload.product = camlidar::license::Product::OneTime;
        payload.issued_unix = 100;
        REQUIRE(entitlement.install_verified(payload, 200, nullptr).is_ok());
    }
}

Mesh make_tetrahedron() {
    Mesh mesh;
    mesh.reserve(4, 4);
    const float a = 0.0f, b = 1.0f;
    const MeshVertex verts[4] = {
        {{a, a, a}, {0.f, 0.f, -1.f}},
        {{b, a, a}, {0.f, 0.f, -1.f}},
        {{a, b, a}, {0.f, 0.f, -1.f}},
        {{a, a, b}, {0.f, 0.f, 1.f}},
    };
    for (const auto& v : verts) {
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(0, 1, 3);
    mesh.add_triangle(1, 2, 3);
    mesh.add_triangle(2, 0, 3);
    return mesh;
}

}  // namespace

TEST_CASE("PLY header declares exact counts and properties") {
    ensure_test_entitlement();
    const std::string path = ply_path();
    const Mesh mesh = make_tetrahedron();

    PlyWriter writer;
    auto written = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE(written.is_ok());

    const auto raw = read_all(path);
    const std::string text(raw.data(), raw.size());
    CHECK(text.rfind("ply\n", 0) == 0);
    CHECK(text.find("format ascii 1.0\n") != std::string::npos);
    CHECK(text.find("element vertex 4\n") != std::string::npos);
    CHECK(text.find("element face 4\n") != std::string::npos);
    CHECK(text.find("property float x\n") != std::string::npos);
    CHECK(text.find("property float nx\n") != std::string::npos);
    CHECK(text.find("property list uchar int vertex_indices\n") != std::string::npos);
}

TEST_CASE("PLY and OBJ carry vertex colours only when the mesh has them") {
    ensure_test_entitlement();
    const std::string path = ply_path();
    Mesh mesh = make_tetrahedron();
    const auto dump = [&](auto writer) {
        REQUIRE(writer.write(mesh, path.c_str(), ExportOptions{}).is_ok());
        const auto raw = read_all(path);
        return std::string(raw.data(), raw.size());
    };
    CHECK(dump(PlyWriter{}).find("property uchar red") == std::string::npos);

    mesh.set_colors({255, 128, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
    REQUIRE(mesh.has_colors());
    const std::string ply = dump(PlyWriter{});
    CHECK(ply.find("property float nz\nproperty uchar red\nproperty uchar green\n"
                   "property uchar blue\nelement face") != std::string::npos);
    CHECK(ply.find("0 0 0 0 0 -1 255 128 0\n") != std::string::npos);
    CHECK(ply.find("0 0 1 0 0 1 7 8 9\n") != std::string::npos);
    CHECK(dump(camlidar::export_::ObjWriter{}).find("v 0 0 0 1 0.502 0\n") !=
          std::string::npos);

    // A colour array that does not match the vertices is ignored.
    mesh.add_vertex(MeshVertex{});
    CHECK_FALSE(mesh.has_colors());
    CHECK(dump(PlyWriter{}).find("uchar red") == std::string::npos);
}

TEST_CASE("PLY round trip at precision 9 restores identical float bits") {
    ensure_test_entitlement();
    const std::string path = ply_path();

    // Values chosen to exercise sign, exponent range, and denormal-free tail.
    Mesh mesh;
    mesh.reserve(3, 1);
    const float xs[3] = {123456.79f, -0.00041937604f, 6.02e23f};
    const float nz[3] = {-1.0f, 0.5f, 1.5e-8f};
    for (int i = 0; i < 3; ++i) {
        MeshVertex v;
        v.position = Eigen::Vector3f(xs[i], -xs[i] * 0.5f, 1.0e-7f * xs[i]);
        v.normal = Eigen::Vector3f(0.0f, 0.0f, nz[i]);
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);

    ExportOptions options;
    options.float_precision = 9;
    PlyWriter writer;
    REQUIRE(writer.write(mesh, path.c_str(), options).is_ok());

    const auto parsed = parse_ascii_ply(read_all(path));
    REQUIRE(parsed.vertex_count == 3);
    REQUIRE(parsed.vertex_values.size() == 18);

    const float* src = &mesh.vertices()[0].position.x();
    for (std::size_t i = 0; i < 18; ++i) {
        // Exact bit equality: 9 significant digits is float32 max_digits10.
        CHECK_MESSAGE(std::memcmp(&parsed.vertex_values[i], &src[i], sizeof(float)) == 0,
                      "float mismatch at component ", i);
    }
    REQUIRE(parsed.faces.size() == 3);
    CHECK(parsed.faces[0] == 0);
    CHECK(parsed.faces[1] == 1);
    CHECK(parsed.faces[2] == 2);
}

TEST_CASE("PLY output is byte-identical across repeated writes") {
    ensure_test_entitlement();
    const std::string path_a = ply_path() + ".a";
    const std::string path_b = ply_path() + ".b";
    const Mesh mesh = make_tetrahedron();

    PlyWriter w1;
    PlyWriter w2;
    REQUIRE(w1.write(mesh, path_a.c_str(), ExportOptions{}).is_ok());
    REQUIRE(w2.write(mesh, path_b.c_str(), ExportOptions{}).is_ok());

    const auto a = read_all(path_a);
    const auto b = read_all(path_b);
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size()) == 0);
}

TEST_CASE("PLY writer rejects empty meshes and non-finite geometry") {
    ensure_test_entitlement();
    const std::string path = ply_path();

    Mesh empty;
    PlyWriter writer;
    auto r1 = writer.write(empty, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r1.is_ok());
    CHECK(r1.error().code == CoreError::InvalidArgument);

    Mesh nan_mesh;
    MeshVertex bad;
    bad.position = Eigen::Vector3f(0.f, 0.f, std::nanf(""));
    nan_mesh.add_vertex(bad);
    nan_mesh.add_triangle(0, 0, 0);
    auto r2 = writer.write(nan_mesh, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r2.is_ok());
    CHECK(r2.error().code == CoreError::InvalidArgument);
}

TEST_CASE("null path is rejected without touching the filesystem") {
    const Mesh mesh = make_tetrahedron();
    PlyWriter writer;
    auto r = writer.write(mesh, nullptr, ExportOptions{});
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::InvalidArgument);
}
