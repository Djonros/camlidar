// Saved models of the app's model list: round trip and damage detection.

#include "doctest.h"

#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "camlidar/export/ModelFile.h"

#if defined(_WIN32)
#include <windows.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::export_::load_model;
using camlidar::export_::ModelInfo;
using camlidar::export_::save_model;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;

std::string model_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_test.cmodel";
#else
    return "/tmp/camlidar_test.cmodel";
#endif
}

Mesh quad(float z) {
    Mesh mesh;
    for (const auto& [x, y] : {std::pair{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}}) {
        MeshVertex v;
        v.position = Eigen::Vector3f(x, y, z);
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(0, 2, 3);
    return mesh;
}

std::vector<char> slurp(const std::string& path) {
    std::vector<char> data;
    std::FILE* f = std::fopen(path.c_str(), "rb");
    REQUIRE(f != nullptr);
    for (int c = std::fgetc(f); c != EOF; c = std::fgetc(f)) {
        data.push_back(static_cast<char>(c));
    }
    std::fclose(f);
    return data;
}

void spit(const std::string& path, const std::vector<char>& data) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    REQUIRE(f != nullptr);
    REQUIRE((data.empty() || std::fwrite(data.data(), 1, data.size(), f) == data.size()));
    std::fclose(f);
}

}  // namespace

TEST_CASE("model file: round trip keeps shape, colours, scene and origin") {
    const std::string path = model_path();
    Mesh mesh = quad(0.5f);
    mesh.set_colors({1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12});
    const Mesh scene = quad(-2.0f);
    ModelInfo info;
    info.photos = 99;
    info.voxel_m = 0.002f;
    info.completed_share = 0.12f;
    REQUIRE(save_model(path.c_str(), info, mesh, &scene).is_ok());

    const auto loaded = load_model(path.c_str());
    REQUIRE(loaded.is_ok());
    const auto& m = loaded.value();
    CHECK(m.info.photos == 99);
    CHECK(m.info.voxel_m == 0.002f);
    CHECK(m.info.completed_share == 0.12f);
    CHECK_FALSE(m.info.from_depth);
    REQUIRE(m.mesh.vertex_count() == 4);
    REQUIRE(m.mesh.triangle_count() == 2);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(m.mesh.vertices()[i].position == mesh.vertices()[i].position);
        CHECK(m.mesh.vertices()[i].normal == Eigen::Vector3f(0.0f, 0.0f, 1.0f));
    }
    for (std::size_t i = 0; i < 6; ++i) {
        CHECK(m.mesh.indices()[i] == mesh.indices()[i]);
    }
    REQUIRE(m.mesh.has_colors());
    CHECK(static_cast<int>(m.mesh.colors()[11]) == 12);
    REQUIRE(m.scene.has_value());
    CHECK_FALSE(m.scene->has_colors());
    CHECK(m.scene->vertices()[0].position.z() == -2.0f);

    // Saving again replaces the file; the scene is optional.
    info.from_depth = true;
    REQUIRE(save_model(path.c_str(), info, scene, nullptr).is_ok());
    const auto second = load_model(path.c_str());
    REQUIRE(second.is_ok());
    CHECK(second.value().info.from_depth);
    CHECK_FALSE(second.value().scene.has_value());
    (void)std::remove(path.c_str());
}

TEST_CASE("model file: damaged files are rejected, never crash") {
    const std::string path = model_path();
    const Mesh mesh = quad(0.0f);
    REQUIRE(save_model(path.c_str(), ModelInfo{}, mesh, &mesh).is_ok());
    const std::vector<char> good = slurp(path);
    for (std::size_t keep = 0; keep < good.size(); keep += 7) {
        spit(path, std::vector<char>(good.begin(),
                                     good.begin() + static_cast<std::ptrdiff_t>(keep)));
        CHECK_FALSE(load_model(path.c_str()).is_ok());
    }
    for (std::size_t at = 0; at < good.size(); ++at) {
        std::vector<char> bad = good;
        bad[at] = static_cast<char>(bad[at] ^ 0x41);
        spit(path, bad);
        CHECK_FALSE(load_model(path.c_str()).is_ok());
    }
    (void)std::remove(path.c_str());
    const auto missing = load_model(path.c_str());
    REQUIRE_FALSE(missing.is_ok());
    CHECK(missing.error().code == CoreError::IoFailure);
    CHECK_FALSE(save_model(path.c_str(), ModelInfo{}, Mesh{}, nullptr).is_ok());
}
