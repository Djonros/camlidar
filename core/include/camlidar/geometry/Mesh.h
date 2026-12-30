#pragma once

// Mesh container: owning storage for vertices/indices/uvs, exposed to
// algorithms as non-owning views so hot-path kernels never copy mesh data.
// Vertex layout is packed float32; positions are meters in object space.

#include <cstdint>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace camlidar {
namespace geometry {

struct MeshVertex {
    Eigen::Vector3f position{Eigen::Vector3f::Zero()};
    Eigen::Vector3f normal{Eigen::Vector3f::Zero()};
};

// Textured triangle mesh. Indices are triangle-list (3 per face).
class Mesh {
public:
    using Index = std::uint32_t;

    void clear() noexcept {
        vertices_.clear();
        indices_.clear();
        uvs_.clear();
        colors_.clear();
    }

    [[nodiscard]] std::size_t vertex_count() const noexcept { return vertices_.size(); }
    [[nodiscard]] std::size_t triangle_count() const noexcept {
        return indices_.size() / 3;
    }
    [[nodiscard]] bool has_uvs() const noexcept {
        return !uvs_.empty() && uvs_.size() == vertices_.size() * 2;
    }

    [[nodiscard]] const MeshVertex* vertices() const noexcept { return vertices_.data(); }
    [[nodiscard]] MeshVertex* vertices_mut() noexcept { return vertices_.data(); }
    [[nodiscard]] const Index* indices() const noexcept { return indices_.data(); }

    // UV storage: 2 floats per vertex, u then v. Empty when untextured.
    [[nodiscard]] const float* uvs() const noexcept { return uvs_.data(); }

    // Vertex colours: sRGB bytes, r g b per vertex. Empty when uncoloured;
    // ignored (has_colors() false) unless they match the vertex count.
    [[nodiscard]] bool has_colors() const noexcept {
        return !colors_.empty() && colors_.size() == vertices_.size() * 3;
    }
    [[nodiscard]] const std::uint8_t* colors() const noexcept { return colors_.data(); }
    void set_colors(std::vector<std::uint8_t> rgb) { colors_ = std::move(rgb); }

    // Reserve without touching capacity growth policy (callers pre-size).
    void reserve(std::size_t vertices, std::size_t triangles) {
        vertices_.reserve(vertices);
        indices_.reserve(triangles * 3);
    }

    void add_vertex(const MeshVertex& v) { vertices_.push_back(v); }
    void add_triangle(Index a, Index b, Index c) {
        indices_.push_back(a);
        indices_.push_back(b);
        indices_.push_back(c);
    }
    void add_uv(float u, float v) {
        uvs_.push_back(u);
        uvs_.push_back(v);
    }

private:
    std::vector<MeshVertex> vertices_;
    std::vector<Index> indices_;
    std::vector<float> uvs_;
    std::vector<std::uint8_t> colors_;
};

}  // namespace geometry
}  // namespace camlidar
