// ASCII OBJ writer tests. Round-trip verification parses the produced file
// back and compares float bits at precision 9 (max_digits10), mirroring the
// PLY suite. The export entitlement gate is shared with PLY and covered in
// detail there and in test_license.cpp; here it is pinned once for OBJ.

#include "doctest.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/export/ObjWriter.h"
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
using camlidar::export_::ObjWriter;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;
using camlidar::license::Entitlement;
using camlidar::license::LicensePayload;
using camlidar::license::Product;

std::string obj_path(const char* suffix) {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_test" + suffix + ".obj";
#else
    return std::string("/tmp/camlidar_test") + suffix + ".obj";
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

TEST_CASE("OBJ header, section order and 1-based indices") {
    ensure_test_entitlement();
    const std::string path = obj_path("_header");
    const Mesh mesh = make_tetrahedron();

    ObjWriter writer;
    REQUIRE(writer.format() == camlidar::export_::Format::Obj);
    auto written = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE(written.is_ok());

    const std::string text(read_all(path).data(), read_all(path).size());
    CHECK(text.rfind("# Camlidar deterministic export\n", 0) == 0);
    CHECK(text.find("v 0 0 0\n") != std::string::npos);
    CHECK(text.find("vn 0 0 -1\n") != std::string::npos);
    CHECK(text.find("f 1//1 2//2 3//3\n") != std::string::npos);
    CHECK(text.find("f 3//3 1//1 4//4\n") != std::string::npos);
    // v block before vn block before faces.
    const auto v_pos = text.find("\nv ");
    const auto vn_pos = text.find("\nvn ");
    const auto f_pos = text.find("\nf ");
    REQUIRE(v_pos != std::string::npos);
    REQUIRE(vn_pos != std::string::npos);
    REQUIRE(f_pos != std::string::npos);
    CHECK(v_pos < vn_pos);
    CHECK(vn_pos < f_pos);
    std::remove(path.c_str());
}

TEST_CASE("OBJ round trip at precision 9 restores identical float bits") {
    ensure_test_entitlement();
    const std::string path = obj_path("_roundtrip");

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
    ObjWriter writer;
    REQUIRE(writer.write(mesh, path.c_str(), options).is_ok());

    const std::string text(read_all(path).data(), read_all(path).size());
    const auto v_pos = text.find("v ");
    REQUIRE(v_pos != std::string::npos);

    // Walk the v/vn lines explicitly: strtof cannot skip the "v "/"vn "
    // tokens (2 vs 3 chars), so advance past each marker and line break by
    // hand, parsing exactly 3 floats per line in file order (positions of
    // all vertices, then normals).
    std::vector<float> values;
    values.reserve(mesh.vertex_count() * 6);
    const char* cursor = text.c_str() + v_pos;
    char* end = nullptr;
    const std::size_t total = mesh.vertex_count() * 6;
    for (std::size_t i = 0; i < total; ++i) {
        if (i % 3 == 0) {
            REQUIRE(cursor[0] == 'v');
            cursor += (cursor[1] == 'n') ? 3 : 2;
        }
        values.push_back(std::strtof(cursor, &end));
        cursor = end;
        if (i % 3 == 2 && i + 1 < total) {
            REQUIRE(cursor[0] == '\n');
            cursor += 1;
        }
    }
    REQUIRE(values.size() == total);

    const float* src = &mesh.vertices()[0].position.x();

    // OBJ groups all positions (v) before all normals (vn), while MeshVertex
    // storage interleaves position+normal per vertex. Map accordingly:
    // values[v*3+c] is position, values[N*3+v*3+c] is normal.
    for (std::size_t v = 0; v < mesh.vertex_count(); ++v) {
        for (std::size_t c = 0; c < 3; ++c) {
            const float pos = values[v * 3 + c];
            const float nrm = values[mesh.vertex_count() * 3 + v * 3 + c];
            CHECK_MESSAGE(std::memcmp(&pos, &src[v * 6 + c], sizeof(float)) == 0,
                          "position mismatch at vertex ", v, " component ", c);
            CHECK_MESSAGE(std::memcmp(&nrm, &src[v * 6 + 3 + c], sizeof(float)) == 0,
                          "normal mismatch at vertex ", v, " component ", c);
        }
    }
    std::remove(path.c_str());
}

TEST_CASE("OBJ output is byte-identical across repeated writes") {
    ensure_test_entitlement();
    const std::string path_a = obj_path("_a");
    const std::string path_b = obj_path("_b");
    const Mesh mesh = make_tetrahedron();

    ObjWriter w1;
    ObjWriter w2;
    REQUIRE(w1.write(mesh, path_a.c_str(), ExportOptions{}).is_ok());
    REQUIRE(w2.write(mesh, path_b.c_str(), ExportOptions{}).is_ok());

    const auto a = read_all(path_a);
    const auto b = read_all(path_b);
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size()) == 0);
    std::remove(path_a.c_str());
    std::remove(path_b.c_str());
}

TEST_CASE("OBJ writer rejects empty meshes, bad precision and non-finite geometry") {
    ensure_test_entitlement();
    const std::string path = obj_path("_rej");

    Mesh empty;
    ObjWriter writer;
    auto r1 = writer.write(empty, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(r1.is_ok());
    CHECK(r1.error().code == CoreError::InvalidArgument);

    const Mesh mesh = make_tetrahedron();
    ExportOptions bad_precision;
    bad_precision.float_precision = 10;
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
    CHECK_FALSE(file_exists(path));
}

TEST_CASE("OBJ export is gated behind the entitlement") {
    const std::string path = obj_path("_gate");
    const Mesh mesh = make_tetrahedron();
    ObjWriter writer;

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
    const Mesh mesh = make_tetrahedron();
    ObjWriter writer;
    auto r = writer.write(mesh, nullptr, ExportOptions{});
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::InvalidArgument);
}
