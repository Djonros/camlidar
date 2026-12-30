#include "camlidar/export/ModelFile.h"

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace camlidar {
namespace export_ {

namespace {

constexpr std::array<std::uint8_t, 4> kMagic = {'C', 'M', 'D', 'L'};
constexpr std::uint32_t kVersion = 1;
constexpr std::uint32_t kMaxElements = 50u * 1000u * 1000u;

std::uint64_t fnv1a(const std::uint8_t* data, std::size_t size) {
    std::uint64_t h = 14695981039346656037ull;
    for (std::size_t i = 0; i < size; ++i) {
        h = (h ^ data[i]) * 1099511628211ull;
    }
    return h;
}

// All supported targets are little-endian, same assumption as FrameCodec.
template <typename T>
void put(std::vector<std::uint8_t>& out, const T* values, std::size_t count) {
    const std::size_t at = out.size();
    out.resize(at + count * sizeof(T));
    if (count != 0) {
        std::memcpy(out.data() + at, values, count * sizeof(T));
    }
}

template <typename T>
void put(std::vector<std::uint8_t>& out, T value) {
    put(out, &value, 1);
}

struct Reader {
    const std::vector<std::uint8_t>& data;
    std::size_t end;
    std::size_t at = 0;

    template <typename T>
    bool get(T* values, std::size_t count) {
        const std::size_t bytes = count * sizeof(T);
        if (bytes > end - at) {
            return false;
        }
        if (bytes != 0) {
            std::memcpy(values, data.data() + at, bytes);
        }
        at += bytes;
        return true;
    }
};

void put_mesh(std::vector<std::uint8_t>& out, const geometry::Mesh& mesh) {
    put(out, static_cast<std::uint32_t>(mesh.vertex_count()));
    put(out, static_cast<std::uint32_t>(mesh.triangle_count()));
    put(out, static_cast<std::uint8_t>(mesh.has_colors() ? 1 : 0));
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        put(out, mesh.vertices()[i].position.data(), 3);
    }
    if (mesh.has_colors()) {
        put(out, mesh.colors(), 3 * mesh.vertex_count());
    }
    put(out, mesh.indices(), 3 * mesh.triangle_count());
}

bool get_mesh(Reader& in, geometry::Mesh& mesh) {
    std::uint32_t vertices = 0;
    std::uint32_t triangles = 0;
    std::uint8_t colored = 0;
    if (!in.get(&vertices, 1) || !in.get(&triangles, 1) || !in.get(&colored, 1) ||
        vertices > kMaxElements || triangles > kMaxElements) {
        return false;
    }
    // Sizes against the file before allocating anything.
    const std::size_t need = std::size_t{vertices} * (colored != 0 ? 15u : 12u) +
                             std::size_t{triangles} * 12u;
    if (need > in.end - in.at) {
        return false;
    }
    mesh.reserve(vertices, triangles);
    for (std::uint32_t i = 0; i < vertices; ++i) {
        geometry::MeshVertex v;
        if (!in.get(v.position.data(), 3) || !v.position.allFinite()) {
            return false;
        }
        mesh.add_vertex(v);
    }
    if (colored != 0) {
        std::vector<std::uint8_t> rgb(3 * std::size_t{vertices});
        if (!in.get(rgb.data(), rgb.size())) {
            return false;
        }
        mesh.set_colors(std::move(rgb));
    }
    for (std::uint32_t t = 0; t < triangles; ++t) {
        std::array<std::uint32_t, 3> i{};
        if (!in.get(i.data(), 3) || i[0] >= vertices || i[1] >= vertices || i[2] >= vertices) {
            return false;
        }
        mesh.add_triangle(i[0], i[1], i[2]);
        const Eigen::Vector3f a = mesh.vertices()[i[0]].position;
        const Eigen::Vector3f n = (mesh.vertices()[i[1]].position - a)
                                      .cross(mesh.vertices()[i[2]].position - a);
        for (const std::uint32_t k : i) {
            mesh.vertices_mut()[k].normal += n;
        }
    }
    for (std::uint32_t i = 0; i < vertices; ++i) {
        Eigen::Vector3f& n = mesh.vertices_mut()[i].normal;
        const float len = n.norm();
        n = len > 0.0f ? Eigen::Vector3f(n / len) : Eigen::Vector3f(0.0f, 1.0f, 0.0f);
    }
    return true;
}

}  // namespace

Result<void, Error> save_model(const char* path, const ModelInfo& info,
                               const geometry::Mesh& mesh, const geometry::Mesh* scene) {
    if (path == nullptr || mesh.vertex_count() == 0 || mesh.vertex_count() > kMaxElements ||
        mesh.triangle_count() > kMaxElements) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    std::vector<std::uint8_t> out;
    out.reserve(64 + mesh.vertex_count() * 15 + mesh.triangle_count() * 12);
    put(out, kMagic.data(), kMagic.size());
    put(out, kVersion);
    put(out, static_cast<std::uint8_t>(info.from_depth ? 1 : 0));
    put(out, info.photos);
    put(out, info.voxel_m);
    put(out, info.completed_share);
    put(out, static_cast<std::uint32_t>(scene != nullptr ? 2 : 1));
    put_mesh(out, mesh);
    if (scene != nullptr) {
        put_mesh(out, *scene);
    }
    put(out, fnv1a(out.data(), out.size()));

    const std::string part = std::string(path) + ".part";
    std::FILE* f = std::fopen(part.c_str(), "wb");
    if (f == nullptr) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    const std::size_t written = std::fwrite(out.data(), 1, out.size(), f);
    const int closed = std::fclose(f);
    if (written != out.size() || closed != 0) {
        const int code = errno;
        (void)std::remove(part.c_str());
        return make_unexpected(Error{CoreError::IoFailure, code});
    }
#if defined(_WIN32)
    (void)std::remove(path);  // rename does not replace there
#endif
    if (std::rename(part.c_str(), path) != 0) {
        const int code = errno;
        (void)std::remove(part.c_str());
        return make_unexpected(Error{CoreError::IoFailure, code});
    }
    return {};
}

Result<Model, Error> load_model(const char* path) {
    if (path == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    std::FILE* f = std::fopen(path, "rb");
    if (f == nullptr) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    std::vector<std::uint8_t> data;
    std::array<std::uint8_t, 65536> chunk{};
    for (std::size_t n = std::fread(chunk.data(), 1, chunk.size(), f); n > 0;
         n = std::fread(chunk.data(), 1, chunk.size(), f)) {
        data.insert(data.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(n));
    }
    const bool failed = std::ferror(f) != 0;
    (void)std::fclose(f);
    if (failed) {
        return make_unexpected(Error{CoreError::IoFailure, 0});
    }
    std::uint64_t stored = 0;
    if (data.size() < kMagic.size() + sizeof(stored)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const std::size_t end = data.size() - sizeof(stored);
    std::memcpy(&stored, data.data() + end, sizeof(stored));
    Reader in{data, end};
    std::array<std::uint8_t, 4> magic{};
    std::uint32_t version = 0;
    std::uint8_t from_depth = 0;
    std::uint32_t meshes = 0;
    Model model;
    if (!in.get(magic.data(), 4) || magic != kMagic || fnv1a(data.data(), end) != stored) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    if (!in.get(&version, 1) || version != kVersion) {
        return make_unexpected(Error{CoreError::Unsupported, 0});
    }
    if (!in.get(&from_depth, 1) || !in.get(&model.info.photos, 1) ||
        !in.get(&model.info.voxel_m, 1) || !in.get(&model.info.completed_share, 1) ||
        !in.get(&meshes, 1) || meshes < 1 || meshes > 2 || !get_mesh(in, model.mesh)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    model.info.from_depth = from_depth != 0;
    if (meshes == 2) {
        model.scene.emplace();
        if (!get_mesh(in, *model.scene)) {
            return make_unexpected(Error{CoreError::InvalidArgument, 4});
        }
    }
    if (in.at != end || !std::isfinite(model.info.voxel_m) ||
        !std::isfinite(model.info.completed_share)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 5});
    }
    return model;
}

}  // namespace export_
}  // namespace camlidar
