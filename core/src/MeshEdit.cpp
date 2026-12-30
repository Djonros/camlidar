#include "camlidar/capture/MeshEdit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace camlidar {
namespace capture {

namespace {

using Eigen::Vector3d;
using Eigen::Vector3f;

// Drops every triangle with at least one vertex outside the crop sphere,
// then compacts away the orphaned vertices. UV storage drops in lockstep
// (indices remap, uv floats follow their vertex).
void sphere_crop(const MeshEditConfig& config, geometry::Mesh& mesh,
                 MeshEditStats& stats) {
    const std::size_t vertex_total = mesh.vertex_count();
    std::vector<std::uint8_t> inside(vertex_total, 0);
    std::size_t inside_count = 0;
    for (std::size_t i = 0; i < vertex_total; ++i) {
        const Vector3d p = mesh.vertices()[i].position.cast<double>();
        const double dx = p.x() - config.crop_center[0];
        const double dy = p.y() - config.crop_center[1];
        const double dz = p.z() - config.crop_center[2];
        if (dx * dx + dy * dy + dz * dz <=
            config.crop_radius * config.crop_radius) {
            inside[i] = 1;
            ++inside_count;
        }
    }

    const std::size_t triangle_total = mesh.triangle_count();
    std::vector<std::uint8_t> triangle_dead(triangle_total, 0);
    std::vector<std::uint8_t> used(vertex_total, 0);
    std::size_t kept_triangles = 0;
    for (std::size_t t = 0; t < triangle_total; ++t) {
        const std::uint32_t a = mesh.indices()[t * 3 + 0];
        const std::uint32_t b = mesh.indices()[t * 3 + 1];
        const std::uint32_t c = mesh.indices()[t * 3 + 2];
        if (inside[a] != 0 && inside[b] != 0 && inside[c] != 0) {
            ++kept_triangles;
            used[a] = 1;
            used[b] = 1;
            used[c] = 1;
        } else {
            triangle_dead[t] = 1;
            ++stats.crop_triangles_dropped;
        }
    }

    if (kept_triangles == triangle_total) {
        return;  // nothing dropped: same bytes out
    }

    std::vector<std::uint32_t> remap(vertex_total,
                                     std::numeric_limits<std::uint32_t>::max());
    std::vector<geometry::MeshVertex> vertices;
    std::vector<float> uvs;
    const bool has_uvs = mesh.has_uvs();
    vertices.reserve(inside_count);
    if (has_uvs) {
        uvs.reserve(inside_count * 2);
    }
    std::vector<std::uint8_t> colors;
    const bool has_colors = mesh.has_colors();
    for (std::size_t i = 0; i < vertex_total; ++i) {
        if (used[i] == 0) {
            continue;
        }
        remap[i] = static_cast<std::uint32_t>(vertices.size());
        vertices.push_back(mesh.vertices()[i]);
        if (has_uvs) {
            uvs.push_back(mesh.uvs()[i * 2 + 0]);
            uvs.push_back(mesh.uvs()[i * 2 + 1]);
        }
        if (has_colors) {
            colors.insert(colors.end(), mesh.colors() + i * 3, mesh.colors() + i * 3 + 3);
        }
    }

    std::vector<geometry::Mesh::Index> indices;
    indices.reserve(kept_triangles * 3);
    for (std::size_t t = 0; t < triangle_total; ++t) {
        if (triangle_dead[t] != 0) {
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            indices.push_back(
                remap[mesh.indices()[t * 3 + static_cast<std::size_t>(k)]]);
        }
    }

    stats.crop_vertices_dropped =
        static_cast<std::uint32_t>(vertex_total - vertices.size());
    mesh = geometry::Mesh();
    for (const geometry::MeshVertex& v : vertices) {
        mesh.add_vertex(v);
    }
    for (std::size_t u = 0; u < uvs.size(); u += 2) {
        mesh.add_uv(uvs[u], uvs[u + 1]);
    }
    mesh.set_colors(std::move(colors));
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        mesh.add_triangle(indices[t + 0], indices[t + 1], indices[t + 2]);
    }
}

}  // namespace

Result<void, Error> MeshEdit::compact(geometry::Mesh& mesh) {
    const std::size_t vertex_total = mesh.vertex_count();
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        for (int k = 0; k < 3; ++k) {
            if (mesh.indices()[t * 3 + static_cast<std::size_t>(k)] >=
                vertex_total) {
                return make_unexpected(Error{CoreError::InvalidArgument, 0});
            }
        }
    }

    std::vector<std::uint8_t> used(vertex_total, 0);
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        for (int k = 0; k < 3; ++k) {
            used[mesh.indices()[t * 3 + static_cast<std::size_t>(k)]] = 1;
        }
    }
    std::size_t used_count = 0;
    for (std::size_t i = 0; i < vertex_total; ++i) {
        used_count += used[i];
    }
    if (used_count == vertex_total) {
        return {};  // nothing orphaned: same bytes out
    }

    std::vector<std::uint32_t> remap(vertex_total,
                                     std::numeric_limits<std::uint32_t>::max());
    std::vector<geometry::MeshVertex> vertices;
    std::vector<float> uvs;
    const bool has_uvs = mesh.has_uvs();
    vertices.reserve(used_count);
    if (has_uvs) {
        uvs.reserve(used_count * 2);
    }
    std::vector<std::uint8_t> colors;
    const bool has_colors = mesh.has_colors();
    for (std::size_t i = 0; i < vertex_total; ++i) {
        if (used[i] == 0) {
            continue;
        }
        remap[i] = static_cast<std::uint32_t>(vertices.size());
        vertices.push_back(mesh.vertices()[i]);
        if (has_uvs) {
            uvs.push_back(mesh.uvs()[i * 2 + 0]);
            uvs.push_back(mesh.uvs()[i * 2 + 1]);
        }
        if (has_colors) {
            colors.insert(colors.end(), mesh.colors() + i * 3, mesh.colors() + i * 3 + 3);
        }
    }
    std::vector<geometry::Mesh::Index> indices;
    indices.reserve(mesh.triangle_count() * 3);
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        for (int k = 0; k < 3; ++k) {
            indices.push_back(
                remap[mesh.indices()[t * 3 + static_cast<std::size_t>(k)]]);
        }
    }

    mesh = geometry::Mesh();
    for (const geometry::MeshVertex& v : vertices) {
        mesh.add_vertex(v);
    }
    for (std::size_t u = 0; u < uvs.size(); u += 2) {
        mesh.add_uv(uvs[u], uvs[u + 1]);
    }
    mesh.set_colors(std::move(colors));
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        mesh.add_triangle(indices[t + 0], indices[t + 1], indices[t + 2]);
    }
    return {};
}

Result<MeshEditStats, Error> MeshEdit::apply(const MeshEditConfig& config,
                                             geometry::Mesh& mesh) {
    // Config validity first: a bad sphere or a non-finite scale must fail
    // loudly instead of silently no-oping.
    if (config.crop_enabled &&
        (!(config.crop_radius > 0.0) || !std::isfinite(config.crop_radius) ||
         !std::isfinite(config.crop_center[0]) ||
         !std::isfinite(config.crop_center[1]) ||
         !std::isfinite(config.crop_center[2]))) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (config.scale_enabled && (!std::isfinite(config.scale_factor) ||
                                 config.scale_factor <= 0.0)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }

    MeshEditStats stats{};
    if (!config.crop_enabled && !config.recenter_enabled &&
        !config.scale_enabled) {
        return stats;  // all flags off: untouched mesh, zero counters
    }

    // Mesh consistency (same gate as MeshCleanup).
    const std::size_t vertex_total = mesh.vertex_count();
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        for (int k = 0; k < 3; ++k) {
            if (mesh.indices()[t * 3 + static_cast<std::size_t>(k)] >=
                vertex_total) {
                return make_unexpected(Error{CoreError::InvalidArgument, 0});
            }
        }
    }

    if (config.crop_enabled) {
        sphere_crop(config, mesh, stats);
    }

    if (config.recenter_enabled && mesh.vertex_count() > 0) {
        Vector3f minc = mesh.vertices()[0].position;
        Vector3f maxc = mesh.vertices()[0].position;
        for (std::size_t i = 1; i < mesh.vertex_count(); ++i) {
            minc = minc.cwiseMin(mesh.vertices()[i].position);
            maxc = maxc.cwiseMax(mesh.vertices()[i].position);
        }
        const Vector3f center = (minc + maxc) * 0.5f;
        for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
            mesh.vertices_mut()[i].position -= center;
        }
        stats.recentered_vertices =
            static_cast<std::uint32_t>(mesh.vertex_count());
    }

    if (config.scale_enabled && mesh.vertex_count() > 0 &&
        config.scale_factor != 1.0) {
        const float factor = static_cast<float>(config.scale_factor);
        for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
            mesh.vertices_mut()[i].position *= factor;
        }
        stats.scaled_vertices = static_cast<std::uint32_t>(mesh.vertex_count());
    }

    return stats;
}

}  // namespace capture
}  // namespace camlidar
