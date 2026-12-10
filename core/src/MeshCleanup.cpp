#include "camlidar/capture/MeshCleanup.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace camlidar {
namespace capture {

namespace {

using Eigen::Vector3d;
using Eigen::Vector3f;

constexpr double kDegToRad = 0.017453292519943295;  // pi / 180

// Triangles marked dead during a step, compacted afterwards (indices are
// remapped only once per step by rebuilding the vertex use lists).
struct TriangleEdits {
    std::vector<std::uint8_t> dead;   // 1 = dropped
    std::uint32_t dropped = 0;

    void reset(std::size_t triangles) {
        dead.assign(triangles, 0);
        dropped = 0;
    }

    [[nodiscard]] std::size_t kept() const noexcept { return dead.size() - dropped; }
};

double triangle_area(const Vector3f& a, const Vector3f& b, const Vector3f& c) {
    const Vector3d ad = (b - a).cast<double>();
    const Vector3d bd = (c - a).cast<double>();
    return 0.5 * ad.cross(bd).norm();
}

// Longest-side / altitude ratio: > max_aspect_ratio marks a sliver.
double triangle_aspect_ratio(const Vector3f& a, const Vector3f& b, const Vector3f& c) {
    const double ab = (b - a).cast<double>().norm();
    const double bc = (c - b).cast<double>().norm();
    const double ca = (a - c).cast<double>().norm();
    const double longest = std::max(ab, std::max(bc, ca));
    const double area = triangle_area(a, b, c);
    if (area <= std::numeric_limits<double>::epsilon() || longest <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    // area = 0.5 * base * height -> height = 2*area/base.
    const double altitude = 2.0 * area / longest;
    if (altitude <= std::numeric_limits<double>::epsilon()) {
        return std::numeric_limits<double>::infinity();
    }
    return longest / altitude;
}

void compact_mesh(geometry::Mesh& mesh, const TriangleEdits& edits,
                  const std::vector<std::uint8_t>& vertex_dead) {
    const std::size_t vertex_total = mesh.vertex_count();

    // Vertices that no surviving triangle references drop automatically
    // (orphaned by triangle removal or explicitly dead).
    std::vector<std::uint8_t> used(vertex_total, 0);
    const std::size_t triangle_total = mesh.triangle_count();
    for (std::size_t t = 0; t < triangle_total; ++t) {
        if (edits.dead[t]) {
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            used[mesh.indices()[t * 3 + static_cast<std::size_t>(k)]] = 1;
        }
    }

    std::vector<std::uint32_t> remap(vertex_total, std::numeric_limits<std::uint32_t>::max());
    std::vector<geometry::MeshVertex> vertices;
    std::vector<float> uvs;
    vertices.reserve(vertex_total);
    const bool has_uvs = mesh.has_uvs();
    if (has_uvs) {
        uvs.reserve(vertex_total * 2);
    }
    for (std::size_t i = 0; i < vertex_total; ++i) {
        if (vertex_dead[i] || used[i] == 0) {
            continue;
        }
        remap[i] = static_cast<std::uint32_t>(vertices.size());
        vertices.push_back(mesh.vertices()[i]);
        if (has_uvs) {
            uvs.push_back(mesh.uvs()[i * 2 + 0]);
            uvs.push_back(mesh.uvs()[i * 2 + 1]);
        }
    }

    std::vector<geometry::Mesh::Index> indices;
    indices.reserve(edits.kept() * 3);
    for (std::size_t t = 0; t < triangle_total; ++t) {
        if (edits.dead[t]) {
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t idx = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            if (remap[idx] == std::numeric_limits<std::uint32_t>::max()) {
                // Consistency guard: a live triangle referencing a dead
                // vertex is a caller bug; the mesh is left untouched.
                return;
            }
            indices.push_back(remap[idx]);
        }
    }

    // Move-assign into the mesh through a fresh instance (Mesh has no
    // bulk setters). The rebuild only commits when every live triangle
    // resolved, so a mid-loop bail-out above cannot half-write.
    geometry::Mesh rebuilt;
    rebuilt.reserve(vertices.size(), indices.size() / 3);
    for (const auto& v : vertices) {
        rebuilt.add_vertex(v);
    }
    for (std::size_t i = 0; i < indices.size(); i += 3) {
        rebuilt.add_triangle(indices[i], indices[i + 1], indices[i + 2]);
    }
    if (has_uvs) {
        for (std::size_t i = 0; i < uvs.size(); i += 2) {
            rebuilt.add_uv(uvs[i], uvs[i + 1]);
        }
    }
    mesh = std::move(rebuilt);
}

// ---- Step 1: connected components ----

// Flood fill over edge adjacency. Returns per-triangle component labels.
std::vector<std::uint32_t> label_components(const geometry::Mesh& mesh) {
    const std::size_t triangles = mesh.triangle_count();
    std::vector<std::uint32_t> labels(triangles, std::numeric_limits<std::uint32_t>::max());
    if (triangles == 0) {
        return labels;
    }

    // Edge -> (triangle, endpoint pair). Deterministic order: sorted edges.
    struct EdgeKey {
        std::uint64_t packed;
        bool operator<(const EdgeKey& o) const { return packed < o.packed; }
    };
    std::vector<std::pair<std::uint64_t, std::uint32_t>> edge_owner;
    edge_owner.reserve(triangles * 3);
    for (std::size_t t = 0; t < triangles; ++t) {
        for (int k = 0; k < 3; ++k) {
            const std::uint64_t a = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            const std::uint64_t b =
                mesh.indices()[t * 3 + static_cast<std::size_t>((k + 1) % 3)];
            edge_owner.emplace_back(std::min(a, b) << 32 | std::max(a, b),
                                    static_cast<std::uint32_t>(t));
        }
    }
    std::sort(edge_owner.begin(), edge_owner.end());

    // Adjacency lists via sorted edges (equal keys = shared edge).
    std::vector<std::vector<std::uint32_t>> adjacency(triangles);
    for (std::size_t i = 1; i < edge_owner.size(); ++i) {
        if (edge_owner[i].first == edge_owner[i - 1].first) {
            const std::uint32_t t0 = edge_owner[i - 1].second;
            const std::uint32_t t1 = edge_owner[i].second;
            if (t0 != t1) {
                adjacency[t0].push_back(t1);
                adjacency[t1].push_back(t0);
            }
        }
    }

    // Deterministic BFS in index order.
    std::uint32_t label = 0;
    std::vector<std::uint32_t> queue;
    for (std::size_t seed = 0; seed < triangles; ++seed) {
        if (labels[seed] != std::numeric_limits<std::uint32_t>::max()) {
            continue;
        }
        labels[seed] = label;
        queue.clear();
        queue.push_back(static_cast<std::uint32_t>(seed));
        for (std::size_t qi = 0; qi < queue.size(); ++qi) {
            const std::uint32_t t = queue[qi];
            for (const std::uint32_t nb : adjacency[t]) {
                if (labels[nb] == std::numeric_limits<std::uint32_t>::max()) {
                    labels[nb] = label;
                    queue.push_back(nb);
                }
            }
        }
        ++label;
    }
    return labels;
}

struct ComponentInfo {
    double area = 0.0;
    bool contains_center = false;
};

void drop_small_and_far_components(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                                   MeshCleanupStats& stats) {
    const std::size_t triangles = mesh.triangle_count();
    if (triangles == 0) {
        return;
    }
    const std::vector<std::uint32_t> labels = label_components(mesh);
    const std::uint32_t component_count =
        labels.empty() ? 0 : 1 + *std::max_element(labels.begin(), labels.end());
    if (component_count <= 1) {
        // One component: only the area threshold applies.
        TriangleEdits edits;
        edits.reset(triangles);
        double total = 0.0;
        for (std::size_t t = 0; t < triangles; ++t) {
            const auto& a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
            const auto& b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
            const auto& c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
            total += triangle_area(a, b, c);
        }
        if (total < config.min_component_area) {
            for (std::size_t t = 0; t < triangles; ++t) {
                edits.dead[t] = 1;
            }
            edits.dropped = static_cast<std::uint32_t>(triangles);
            stats.components_dropped += 1;
            std::vector<std::uint8_t> no_vertex_dead(mesh.vertex_count(), 0);
            compact_mesh(mesh, edits, no_vertex_dead);
        }
        return;
    }

    std::vector<ComponentInfo> info(component_count);
    for (std::size_t t = 0; t < triangles; ++t) {
        const auto& a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
        const auto& b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
        const auto& c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
        info[labels[t]].area += triangle_area(a, b, c);
    }

    // Point-in-triangle projection test: the center "is contained" when it
    // projects inside some triangle (barycentric signs in the triangle's
    // own plane; 1 cm plane tolerance).
    const Vector3d center(config.center[0], config.center[1], config.center[2]);
    for (std::size_t t = 0; t < triangles && !info[labels[t]].contains_center; ++t) {
        const Vector3d a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position.cast<double>();
        const Vector3d b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position.cast<double>();
        const Vector3d c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position.cast<double>();
        const Vector3d n = (b - a).cross(c - a);
        const double nn = n.norm();
        if (nn <= std::numeric_limits<double>::epsilon()) {
            continue;
        }
        const Vector3d d = center - a;
        if (std::abs(d.dot(n / nn)) > 0.01) {
            continue;  // center is not in this triangle's plane
        }
        const Vector3d n_unit = n / nn;
        auto area2 = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
            return (q - p).cross(r - p).dot(n_unit);
        };
        const double w0 = area2(a, b, center);
        const double w1 = area2(b, c, center);
        const double w2 = area2(c, a, center);
        const double tol = 1e-9 * nn;
        if ((w0 >= -tol && w1 >= -tol && w2 >= -tol) ||
            (w0 <= tol && w1 <= tol && w2 <= tol)) {
            info[labels[t]].contains_center = true;
        }
    }

    // Area threshold first: components below it always drop, even if the
    // center lands inside one of them later.
    std::vector<std::uint8_t> component_alive(component_count, 0);
    for (std::uint32_t ci = 0; ci < component_count; ++ci) {
        component_alive[ci] = info[ci].area >= config.min_component_area ? 1u : 0u;
    }

    // Winner among the surviving components: the one containing the scan
    // center; otherwise the largest surviving one.
    std::int64_t winner = -1;
    for (std::uint32_t ci = 0; ci < component_count; ++ci) {
        if (component_alive[ci] != 0 && info[ci].contains_center) {
            winner = static_cast<std::int64_t>(ci);
            break;
        }
    }
    if (winner < 0) {
        double best = -1.0;
        for (std::uint32_t ci = 0; ci < component_count; ++ci) {
            if (component_alive[ci] != 0 && info[ci].area > best) {
                best = info[ci].area;
                winner = static_cast<std::int64_t>(ci);
            }
        }
    }
    if (winner < 0) {
        return;  // everything below the threshold: keep the mesh as-is
    }

    TriangleEdits edits;
    edits.reset(triangles);
    std::vector<std::uint8_t> component_used(component_count, 0);
    for (std::size_t t = 0; t < triangles; ++t) {
        const std::uint32_t ci = labels[t];
        const bool drop = static_cast<std::int64_t>(ci) != winner;
        if (drop) {
            edits.dead[t] = 1;
            edits.dropped++;
            component_used[ci] = 1;
        }
    }
    // Count distinct dropped components.
    for (const std::uint8_t used : component_used) {
        stats.components_dropped += used;
    }
    if (edits.dropped != 0) {
        std::vector<std::uint8_t> no_vertex_dead(mesh.vertex_count(), 0);
        compact_mesh(mesh, edits, no_vertex_dead);
    }
}

// ---- Step 2: statistical outlier vertices ----

void drop_outlier_vertices(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                           MeshCleanupStats& stats) {
    const std::size_t vertices = mesh.vertex_count();
    const std::size_t triangles = mesh.triangle_count();
    if (vertices < 2 || triangles == 0) {
        return;
    }
    const int k = std::max(1, std::min<int>(config.outlier_neighbors,
                                            static_cast<int>(vertices) - 1));

    // Uniform spatial grid over the vertex bbox. Cell size targets an
    // average occupancy of ~1 vertex per cell: shell_max cells per axis
    // then cover ~the k nearest neighbours without mega-buckets.
    Vector3d bbox_min = mesh.vertices()[0].position.cast<double>();
    Vector3d bbox_max = bbox_min;
    for (std::size_t i = 0; i < vertices; ++i) {
        const Vector3d p = mesh.vertices()[i].position.cast<double>();
        bbox_min = bbox_min.cwiseMin(p);
        bbox_max = bbox_max.cwiseMax(p);
    }
    const double diag = (bbox_max - bbox_min).norm();
    const double volume = (bbox_max.x() - bbox_min.x()) *
                          (bbox_max.y() - bbox_min.y()) *
                          (bbox_max.z() - bbox_min.z());
    // Occupancy ~1: cell^3 * vertices / volume = 1 (guard zero volume).
    double cell = diag > 0.0 && volume > 0.0
                      ? std::cbrt(volume / static_cast<double>(vertices))
                      : diag / 32.0;
    if (!(cell > 0.0)) {
        cell = diag > 0.0 ? diag / 32.0 : 1.0;
    }

    struct Cell {
        std::int64_t x = 0;
        std::int64_t y = 0;
        std::int64_t z = 0;
        bool operator==(const Cell& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    auto cell_of = [&](const Vector3d& p) {
        return Cell{static_cast<std::int64_t>(std::floor((p.x() - bbox_min.x()) / cell)),
                    static_cast<std::int64_t>(std::floor((p.y() - bbox_min.y()) / cell)),
                    static_cast<std::int64_t>(std::floor((p.z() - bbox_min.z()) / cell))};
    };

    // Dense counting-sorted grid when the cell lattice is small enough
    // (near-uniform surfaces - the common case): cell index = linear
    // (x*dimY + y)*dimZ + z, CSR start offsets, one pass. The sparse
    // sorted-ranges fallback covers pathological lattices.
    const Cell grid_min = cell_of(bbox_min);
    const Cell grid_max = cell_of(bbox_max);
    const std::int64_t dim_x = grid_max.x - grid_min.x + 1;
    const std::int64_t dim_y = grid_max.y - grid_min.y + 1;
    const std::int64_t dim_z = grid_max.z - grid_min.z + 1;
    const std::int64_t dim_yz = dim_y * dim_z;
    const std::int64_t total_cells = dim_x * dim_yz;
    const bool dense_ok =
        total_cells > 0 && total_cells <= static_cast<std::int64_t>(vertices) * 8 &&
        dim_x < (1 << 20) && dim_y < (1 << 20) && dim_z < (1 << 20);

    struct Grid {
        // dense: counts->starts prefix, vertex list in cell order; sparse:
        // sorted (key, vertex) pairs + per-key ranges.
        std::vector<std::uint32_t> starts;
        std::vector<std::uint32_t> order;
        std::vector<std::pair<std::int64_t, std::pair<std::uint32_t, std::uint32_t>>>
            ranges;
        bool dense = false;
    };
    Grid grid;
    grid.dense = dense_ok;
    if (dense_ok) {
        grid.starts.assign(static_cast<std::size_t>(total_cells) + 1, 0);
        for (std::size_t i = 0; i < vertices; ++i) {
            const Cell c = cell_of(mesh.vertices()[i].position.cast<double>());
            const std::int64_t idx =
                (c.x - grid_min.x) * dim_yz + (c.y - grid_min.y) * dim_z + (c.z - grid_min.z);
            ++grid.starts[static_cast<std::size_t>(idx) + 1];
        }
        for (std::size_t s = 1; s < grid.starts.size(); ++s) {
            grid.starts[s] += grid.starts[s - 1];
        }
        grid.order.resize(vertices);
        {
            std::vector<std::uint32_t> cursor(
                grid.starts.begin(), grid.starts.end() - 1);
            for (std::size_t i = 0; i < vertices; ++i) {
                const Cell c = cell_of(mesh.vertices()[i].position.cast<double>());
                const std::int64_t idx =
                    (c.x - grid_min.x) * dim_yz + (c.y - grid_min.y) * dim_z +
                    (c.z - grid_min.z);
                grid.order[cursor[static_cast<std::size_t>(idx)]++] =
                    static_cast<std::uint32_t>(i);
            }
        }
    } else {
        auto cell_key = [&](const Cell& c) {
            return (static_cast<std::int64_t>(c.x) * 73856093ll) ^
                   (static_cast<std::int64_t>(c.y) * 19349663ll) ^
                   (static_cast<std::int64_t>(c.z) * 83492791ll);
        };
        std::vector<std::pair<std::int64_t, std::uint32_t>> cells;
        cells.reserve(vertices);
        for (std::size_t i = 0; i < vertices; ++i) {
            cells.emplace_back(cell_key(cell_of(mesh.vertices()[i].position.cast<double>())),
                               static_cast<std::uint32_t>(i));
        }
        std::sort(cells.begin(), cells.end());
        std::size_t i = 0;
        while (i < cells.size()) {
            std::size_t j = i;
            while (j < cells.size() && cells[j].first == cells[i].first) {
                ++j;
            }
            grid.ranges.emplace_back(
                cells[i].first, std::make_pair(static_cast<std::uint32_t>(i),
                                               static_cast<std::uint32_t>(j)));
            i = j;
        }
        grid.order.resize(vertices);
        for (std::size_t p = 0; p < cells.size(); ++p) {
            grid.order[p] = cells[p].second;
        }
    }
    auto cell_lookup = [&](const Cell& c, std::vector<std::uint32_t>& out) {
        if (grid.dense) {
            if (c.x < grid_min.x || c.y < grid_min.y || c.z < grid_min.z ||
                c.x > grid_max.x || c.y > grid_max.y || c.z > grid_max.z) {
                return;
            }
            const std::int64_t idx = (c.x - grid_min.x) * dim_yz +
                                     (c.y - grid_min.y) * dim_z + (c.z - grid_min.z);
            for (std::uint32_t p = grid.starts[static_cast<std::size_t>(idx)];
                 p < grid.starts[static_cast<std::size_t>(idx) + 1]; ++p) {
                out.push_back(grid.order[p]);
            }
            return;
        }
        const std::int64_t key = (static_cast<std::int64_t>(c.x) * 73856093ll) ^
                                 (static_cast<std::int64_t>(c.y) * 19349663ll) ^
                                 (static_cast<std::int64_t>(c.z) * 83492791ll);
        auto it = std::lower_bound(grid.ranges.begin(), grid.ranges.end(), key,
                                   [](const auto& r, std::int64_t kk) { return r.first < kk; });
        if (it == grid.ranges.end() || it->first != key) {
            return;
        }
        for (std::uint32_t p = it->second.first; p < it->second.second; ++p) {
            out.push_back(grid.order[p]);
        }
    };

    // Mean neighbour distance per vertex: expanding ring search over the
    // grid (rings of 1 cell up to kMaxRing) so sparse regions resolve
    // without the O(n^2) exhaustive fallback. Exhaustive stays only for
    // tiny meshes.
    std::vector<double> mean_dist(vertices, 0.0);
    constexpr int kMaxRing = 8;
    constexpr std::size_t kExhaustiveMax = 4096;
    std::vector<std::pair<double, std::uint32_t>> candidates;
    std::vector<std::uint32_t> cell_vertices;
    for (std::size_t i = 0; i < vertices; ++i) {
        const Vector3d p = mesh.vertices()[i].position.cast<double>();
        const Cell home = cell_of(p);
        candidates.clear();
        int ring = 0;
        while (static_cast<int>(candidates.size()) < k && ring <= kMaxRing) {
            for (int dx = -ring; dx <= ring; ++dx) {
                for (int dy = -ring; dy <= ring; ++dy) {
                    for (int dz = -ring; dz <= ring; ++dz) {
                        // Only the new ring surface: skip the inner cube.
                        const int ax = std::abs(dx);
                        const int ay = std::abs(dy);
                        const int az = std::abs(dz);
                        if (std::max(ax, std::max(ay, az)) != ring) {
                            continue;
                        }
                        cell_vertices.clear();
                        cell_lookup(Cell{home.x + dx, home.y + dy, home.z + dz},
                                    cell_vertices);
                        for (const std::uint32_t j : cell_vertices) {
                            if (static_cast<std::size_t>(j) == i) {
                                continue;
                            }
                            const double d =
                                (mesh.vertices()[j].position.cast<double>() - p).norm();
                            candidates.emplace_back(d, j);
                        }
                    }
                }
            }
            ++ring;
        }
        if (static_cast<int>(candidates.size()) < k && vertices <= kExhaustiveMax) {
            // Truly isolated vertex in a small mesh: exhaustive scan gives
            // the exact answer cheaply.
            candidates.clear();
            for (std::size_t j = 0; j < vertices; ++j) {
                if (j == i) {
                    continue;
                }
                const double d = (mesh.vertices()[j].position.cast<double>() - p).norm();
                candidates.emplace_back(d, static_cast<std::uint32_t>(j));
            }
        }
        // k nearest: partial sort with nth_element (uses what it got; a
        // huge isolated blob in a large mesh keeps its ring-local mean).
        if (static_cast<int>(candidates.size()) > k) {
            std::nth_element(candidates.begin(), candidates.begin() + k, candidates.end());
            candidates.resize(static_cast<std::size_t>(k));
        }
        double sum = 0.0;
        const std::size_t used = candidates.size();
        for (const auto& [d, j] : candidates) {
            sum += d;
            (void)j;
        }
        mean_dist[i] = used != 0 ? sum / static_cast<double>(used) : 0.0;
    }

    // Threshold over the *finite* means: mean + sigma_factor * stddev.
    double mean_sum = 0.0;
    std::size_t counted = 0;
    for (const double md : mean_dist) {
        if (std::isfinite(md)) {
            mean_sum += md;
            ++counted;
        }
    }
    if (counted == 0) {
        return;
    }
    const double global_mean = mean_sum / static_cast<double>(counted);
    double sq_sum = 0.0;
    for (const double md : mean_dist) {
        if (std::isfinite(md)) {
            const double diff = md - global_mean;
            sq_sum += diff * diff;
        }
    }
    const double stddev = std::sqrt(sq_sum / static_cast<double>(counted));
    const double threshold = global_mean + config.outlier_sigma_factor * stddev;

    // Robustness floor: dense-but-uniform surfaces (a clean grid) have
    // near-zero stddev, so the pure mean+sigma test then flags regular
    // boundary vertices (their k-nearest ring reaches farther). A vertex
    // is only an outlier when its mean exceeds the floor too - the median
    // mean distance scaled up: a floating speck sits orders of magnitude
    // farther from any surface vertex.
    std::vector<double> finite_means;
    finite_means.reserve(counted);
    for (const double md : mean_dist) {
        if (std::isfinite(md)) {
            finite_means.push_back(md);
        }
    }
    std::sort(finite_means.begin(), finite_means.end());
    const double median_mean =
        finite_means.empty() ? 0.0 : finite_means[finite_means.size() / 2];
    const double floor_dist =
        std::max(median_mean * (config.max_aspect_ratio + 1.0), median_mean * 4.0);

    TriangleEdits edits;
    edits.reset(triangles);
    std::vector<std::uint8_t> vertex_dead(vertices, 0);
    for (std::size_t i = 0; i < vertices; ++i) {
        if (std::isfinite(mean_dist[i]) && mean_dist[i] > threshold &&
            mean_dist[i] > floor_dist) {
            vertex_dead[i] = 1;
            ++stats.outlier_vertices_dropped;
        }
    }
    if (stats.outlier_vertices_dropped == 0) {
        return;
    }
    for (std::size_t t = 0; t < triangles; ++t) {
        for (int kk = 0; kk < 3; ++kk) {
            if (vertex_dead[mesh.indices()[t * 3 + static_cast<std::size_t>(kk)]]) {
                edits.dead[t] = 1;
                edits.dropped++;
                break;
            }
        }
    }
    compact_mesh(mesh, edits, vertex_dead);
}

// ---- Step 3: fins (aspect-ratio chains) ----

void drop_fin_triangles(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                        MeshCleanupStats& stats) {
    const std::size_t triangles = mesh.triangle_count();
    if (triangles == 0) {
        return;
    }
    TriangleEdits edits;
    edits.reset(triangles);

    // Pass 1: direct aspect-ratio violations.
    for (std::size_t t = 0; t < triangles; ++t) {
        const auto& a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
        const auto& b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
        const auto& c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
        if (triangle_aspect_ratio(a, b, c) > config.max_aspect_ratio) {
            edits.dead[t] = 1;
            edits.dropped++;
            ++stats.fin_triangles_dropped;
        }
    }
    if (edits.dropped == 0) {
        return;
    }
    compact_mesh(mesh, edits, std::vector<std::uint8_t>(mesh.vertex_count(), 0));
}

// ---- Step 3b: two-sided zero-thickness shells ----


void drop_zero_thickness_shells(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                                MeshCleanupStats& stats) {
    const std::size_t triangles = mesh.triangle_count();
    if (triangles < 2) {
        return;
    }
    const double tol = config.min_shell_thickness;

    // A two-sided sheet shows up as two triangles sharing an edge with
    // opposite apex-per-edge geometry AND face normals pointing AGAINST
    // each other. A consistently oriented manifold also pairs opposite
    // traversal directions across shared edges, but its neighbours fold
    // along the edge with normals on the SAME side (dot в‰€ +1), so the
    // normal sign is the discriminator. One sorted pass, O(n log n).
    struct DirEdge {
        std::uint64_t packed;  // (min << 32) | max of the shared edge
        bool forward;          // traversal min->max?
        std::uint32_t triangle;
        bool operator<(const DirEdge& o) const {
            if (packed != o.packed) {
                return packed < o.packed;
            }
            if (forward != o.forward) {
                return forward < o.forward;
            }
            return triangle < o.triangle;
        }
    };
    std::vector<DirEdge> edges;
    edges.reserve(triangles * 3);
    for (std::size_t t = 0; t < triangles; ++t) {
        for (int k = 0; k < 3; ++k) {
            const std::uint64_t a = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            const std::uint64_t b =
                mesh.indices()[t * 3 + static_cast<std::size_t>((k + 1) % 3)];
            edges.push_back(DirEdge{std::min(a, b) << 32 | std::max(a, b), a < b,
                                    static_cast<std::uint32_t>(t)});
        }
    }
    std::sort(edges.begin(), edges.end());

    // Per-face normals once (also reused by the apex-distance check).
    std::vector<Vector3f> face_normal(triangles);
    for (std::size_t t = 0; t < triangles; ++t) {
        const Vector3f a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
        const Vector3f b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
        const Vector3f c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
        Vector3f n = (b - a).cross(c - a);
        const float len = n.norm();
        if (len > 0.0f) {
            face_normal[t] = n / len;
        } else {
            face_normal[t] = Vector3f::Zero();
        }
    }

    // Apex of `t` across the shared edge (min,max).
    auto apex_over = [&](std::uint32_t t, std::uint64_t packed) -> std::uint32_t {
        const std::uint64_t lo = packed >> 32;
        const std::uint64_t hi = packed & 0xFFFFFFFFull;
        for (int k = 0; k < 3; ++k) {
            const std::uint64_t v = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            if (v != lo && v != hi) {
                return static_cast<std::uint32_t>(v);
            }
        }
        return std::numeric_limits<std::uint32_t>::max();
    };

    TriangleEdits edits;
    edits.reset(triangles);
    std::size_t i = 1;
    while (i < edges.size()) {
        const DirEdge& e0 = edges[i - 1];
        const DirEdge& e1 = edges[i];
        if (e0.packed != e1.packed || e0.forward == e1.forward) {
            ++i;
            continue;
        }
        const std::uint32_t ta = e0.triangle;
        const std::uint32_t tb = e1.triangle;
        ++i;
        if (ta == tb || edits.dead[ta] || edits.dead[tb]) {
            continue;
        }
        // Opposing normals = the two sides of one sheet.
        const double ndot = static_cast<double>(face_normal[ta].dot(face_normal[tb]));
        if (ndot > -0.5) {
            continue;  // consistent manifold neighbour (or degenerate)
        }
        const std::uint32_t apex_a = apex_over(ta, e0.packed);
        const std::uint32_t apex_b = apex_over(tb, e0.packed);
        if (apex_a == std::numeric_limits<std::uint32_t>::max() ||
            apex_b == std::numeric_limits<std::uint32_t>::max()) {
            continue;
        }
        // Local thickness: each apex against the other triangle's plane.
        const Vector3d a0 = mesh.vertices()[mesh.indices()[static_cast<std::size_t>(ta) * 3 + 0]].position.cast<double>();
        const Vector3d n_a = face_normal[ta].cast<double>();
        const Vector3d b0 = mesh.vertices()[mesh.indices()[static_cast<std::size_t>(tb) * 3 + 0]].position.cast<double>();
        const Vector3d n_b = face_normal[tb].cast<double>();
        const double da = std::abs((mesh.vertices()[apex_a].position.cast<double>() - b0).dot(n_b));
        const double db = std::abs((mesh.vertices()[apex_b].position.cast<double>() - a0).dot(n_a));
        if (da < tol && db < tol) {
            edits.dead[ta] = 1;
            edits.dead[tb] = 1;
            edits.dropped += 2;
            stats.shell_triangles_dropped += 2;
        }
    }
    if (edits.dropped != 0) {
        compact_mesh(mesh, edits, std::vector<std::uint8_t>(mesh.vertex_count(), 0));
    }
}

// ---- Step 4: small-hole fill ----

// Finds boundary edges (owned by exactly one triangle), chains them into
// closed loops and triangulates the loops within the edge budget. Only
// interior hole loops fill: as directed half-edges of their owning
// triangles, hole boundaries run clockwise around the missing region, so
// the loop newell normal opposes the owners' face normal (dot < 0); the
// outer sheet silhouette runs with it (dot > 0) and stays open. Each
// filled hole gets one centroid vertex; patch triangles reverse the walk
// so patch normals match the surface.
void fill_small_holes(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                      MeshCleanupStats& stats) {
    const std::size_t vertices = mesh.vertex_count();
    const std::size_t triangles = mesh.triangle_count();
    if (vertices == 0 || triangles == 0) {
        return;
    }

    // Boundary edges: sorted (a,b) with a<b, one owning triangle each.
    struct BoundaryEdge {
        std::uint32_t a;
        std::uint32_t b;
        std::uint32_t owner;  // the single triangle across this edge
    };
    std::vector<std::pair<std::uint64_t, std::uint32_t>> halfedges;
    halfedges.reserve(triangles * 3);
    for (std::size_t t = 0; t < triangles; ++t) {
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t a = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            const std::uint32_t b =
                mesh.indices()[t * 3 + static_cast<std::size_t>((k + 1) % 3)];
            if (a == b) {
                continue;  // degenerate edge
            }
            const std::uint64_t packed =
                static_cast<std::uint64_t>(std::min(a, b)) << 32 | std::max(a, b);
            halfedges.emplace_back(packed, static_cast<std::uint32_t>(t));
        }
    }
    std::sort(halfedges.begin(), halfedges.end());

    // Single-ownership directed edges keep the loop orientation.
    std::vector<BoundaryEdge> boundary;
    for (std::size_t i = 0; i < halfedges.size();) {
        const std::uint64_t key = halfedges[i].first;
        std::size_t j = i;
        while (j < halfedges.size() && halfedges[j].first == key) {
            ++j;
        }
        if (j - i == 1) {
            const std::uint32_t t = halfedges[i].second;
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t a = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
                const std::uint32_t b =
                    mesh.indices()[t * 3 + static_cast<std::size_t>((k + 1) % 3)];
                const std::uint64_t packed = static_cast<std::uint64_t>(std::min(a, b)) << 32 |
                                             std::max(a, b);
                if (packed == key && a != b) {
                    boundary.push_back({a, b, t});
                    break;
                }
            }
        }
        i = j;
    }
    if (boundary.empty()) {
        return;
    }

    // Deterministic walk: boundary edges bucketed by source vertex (CSR
    // chains over the sorted-by-source array), so every hop touches only
    // the edges leaving the current vertex. A full rescan per hop made the
    // walk quadratic in the boundary size - a real scan's open sheet
    // silhouette (tens of thousands of edges, never closed within the
    // budget, never consumed) re-seeds every edge and hung the mesh build,
    // which the viewer waits on behind its stats gate.
    std::sort(boundary.begin(), boundary.end(),
              [](const BoundaryEdge& l, const BoundaryEdge& r) { return l.a < r.a; });

    const int edge_budget = std::max(1, config.max_hole_boundary_edges);
    constexpr std::uint32_t kNoEdge = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> head(vertices, kNoEdge);
    std::vector<std::uint32_t> bucket_next(boundary.size(), kNoEdge);
    for (std::size_t e = boundary.size(); e-- > 0;) {
        bucket_next[e] = head[boundary[e].a];
        head[boundary[e].a] = static_cast<std::uint32_t>(e);
    }

    std::vector<std::uint8_t> consumed(boundary.size(), 0);
    // Per-walk stamps instead of per-seed allocations: one id marks the
    // edges and vertices touched by the current walk, and the walked-edge
    // list keeps promoting a closed loop to consumed bounded by the budget.
    std::vector<std::uint32_t> visit_stamp(boundary.size(), 0);
    std::vector<std::uint32_t> vertex_stamp(vertices, 0);
    std::uint32_t walk_id = 0;
    std::vector<std::uint32_t> walk_edges;
    std::vector<std::uint32_t> loop;
    std::vector<std::uint32_t> loop_owners;
    bool loop_closed = false;
    bool loop_valid = false;
    bool loop_simple = false;
    int loop_edges = 0;
    std::uint32_t loop_start = 0;
    for (std::size_t seed = 0; seed < boundary.size(); ++seed) {
        if (consumed[seed] != 0) {
            continue;
        }
        ++walk_id;
        loop.clear();
        loop_owners.clear();
        walk_edges.clear();
        loop_closed = false;
        loop_valid = true;
        loop_simple = true;
        loop_edges = 0;
        loop_start = boundary[seed].a;
        std::uint32_t current = boundary[seed].a;
        std::size_t current_edge = seed;
        do {
            visit_stamp[current_edge] = walk_id;
            walk_edges.push_back(static_cast<std::uint32_t>(current_edge));
            loop.push_back(current);
            vertex_stamp[current] = walk_id;
            loop_owners.push_back(boundary[current_edge].owner);
            ++loop_edges;
            current = boundary[current_edge].b;
            if (current == loop_start) {
                loop_closed = true;
                break;
            }
            // Successor of the boundary half-edge a->b at its tip b: the
            // outgoing boundary half-edge whose direction is the first ray
            // strictly counter-clockwise from dir(b->a) around the owner
            // triangle's normal, angles normalized to (0, 2*pi). The wedge
            // directly CCW of dir(b->a) cannot contain a triangle - such a
            // triangle would hold the missing twin of a->b - so the
            // nearest ray bounds the same gap, reflex corners included
            // (their exit ray sits past pi and must not compare negative).
            // Two hole loops sharing a pinch vertex each pick their own
            // sector's edge and close independently; the old rule demanded
            // a unique outgoing edge (fan_out == 1), which a grid of
            // voxel-sized holes sharing corners never has, so every walk
            // aborted and nothing filled.
            std::uint32_t next_edge = kNoEdge;
            const Vector3f tip = mesh.vertices()[current].position;
            const Vector3f ref =
                mesh.vertices()[boundary[current_edge].a].position - tip;
            if (ref.squaredNorm() > 0.0f) {
                const std::uint32_t owner_tri = boundary[current_edge].owner;
                const Vector3f p0 = mesh.vertices()
                                        [mesh.indices()[static_cast<std::size_t>(owner_tri) * 3 + 0]]
                                            .position;
                const Vector3f p1 = mesh.vertices()
                                        [mesh.indices()[static_cast<std::size_t>(owner_tri) * 3 + 1]]
                                            .position;
                const Vector3f p2 = mesh.vertices()
                                        [mesh.indices()[static_cast<std::size_t>(owner_tri) * 3 + 2]]
                                            .position;
                const Vector3f axis = (p1 - p0).cross(p2 - p0);
                if (axis.squaredNorm() > 0.0f) {
                    double best_angle = 0.0;
                    for (std::uint32_t e = head[current]; e != kNoEdge;
                         e = bucket_next[e]) {
                        if (consumed[e] != 0 || visit_stamp[e] == walk_id) {
                            continue;
                        }
                        const Vector3f cand =
                            mesh.vertices()[boundary[e].b].position - tip;
                        if (cand.squaredNorm() <= 0.0f) {
                            continue;
                        }
                        double angle = std::atan2(
                            static_cast<double>(axis.dot(ref.cross(cand))),
                            static_cast<double>(ref.dot(cand)));
                        if (angle < 0.0) {
                            angle += 6.283185307179586;  // reflex corner
                        }
                        if (angle <= 1e-12) {
                            continue;  // collinear: zero-width gap, skip
                        }
                        if (next_edge == kNoEdge || angle < best_angle) {
                            best_angle = angle;
                            next_edge = e;
                        }
                    }
                }
            }
            if (next_edge == kNoEdge) {
                loop_valid = false;
                break;
            }
            if (vertex_stamp[current] == walk_id) {
                loop_simple = false;
                break;
            }
            current_edge = next_edge;
        } while (loop_edges <= edge_budget);

        if (!loop_closed || !loop_valid || !loop_simple || loop_edges > edge_budget ||
            loop_edges < 3) {
            continue;
        }
        for (const std::uint32_t e : walk_edges) {
            consumed[e] = 1;
        }

        // Centroid fan: triangles (loop[i], loop[i+1], centroid) keep the
        // loop winding; the centroid is the vertex average, appended once
        // and reused across the loop. Interior-hole gate: the loop normal
        // (newell, CCW around the interior) must agree with the owners'
        // face normals - the outer sheet silhouette walks against them.
        Vector3d centroid = Vector3d::Zero();
        for (const std::uint32_t vi : loop) {
            centroid += mesh.vertices()[vi].position.cast<double>();
        }
        centroid /= static_cast<double>(loop.size());
        const Vector3d loop_normal = [&]() {
            Vector3d n = Vector3d::Zero();
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const Vector3d p0 = mesh.vertices()[loop[i]].position.cast<double>();
                const Vector3d p1 =
                    mesh.vertices()[loop[(i + 1) % loop.size()]].position.cast<double>();
                n += p0.cross(p1);
            }
            return n;
        }();
        if (loop_normal.norm() <= std::numeric_limits<double>::epsilon()) {
            continue;  // degenerate loop (collinear boundary), not fillable
        }
        Vector3d owner_sum = Vector3d::Zero();
        for (const std::uint32_t t : loop_owners) {
            const Vector3d a = mesh.vertices()[mesh.indices()[static_cast<std::size_t>(t) * 3 + 0]]
                                   .position.cast<double>();
            const Vector3d b = mesh.vertices()[mesh.indices()[static_cast<std::size_t>(t) * 3 + 1]]
                                   .position.cast<double>();
            const Vector3d c = mesh.vertices()[mesh.indices()[static_cast<std::size_t>(t) * 3 + 2]]
                                   .position.cast<double>();
            owner_sum += (b - a).cross(c - a);
        }
        if (loop_normal.dot(owner_sum) >= 0.0) {
            // dot >= 0: sheet silhouette (or folded sheet) - stays open.
            // dot < 0: interior hole - owners run clockwise around the
            // missing region; fill it below.
            continue;
        }

        const std::uint32_t apex = static_cast<std::uint32_t>(mesh.vertex_count());
        geometry::MeshVertex apex_vertex;
        apex_vertex.position = centroid.cast<float>();
        // The fan shades by vertex normals (JNI live path and both GLES
        // viewers call normalize on a_normal); a default-constructed apex
        // carries a zero normal and renders as a black blob. Orient it with
        // the surrounding surface: the gate above guarantees owner_sum runs
        // against the clockwise loop, i.e. along the patch normal.
        apex_vertex.normal = owner_sum.normalized().cast<float>();
        mesh.add_vertex(apex_vertex);
        const bool has_uvs = mesh.has_uvs();
        if (has_uvs) {
            mesh.add_uv(0.0f, 0.0f);
        }
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const std::uint32_t a = loop[i];
            const std::uint32_t b = loop[(i + 1) % loop.size()];
            // Reversed winding: the clockwise hole walk becomes a
            // counter-clockwise surface-consistent patch.
            mesh.add_triangle(b, a, apex);
            ++stats.hole_triangles_added;
        }
    }
}

// ---- Step 5: masked Laplacian smoothing ----

void laplacian_smooth(const MeshCleanupConfig& config, geometry::Mesh& mesh,
                      MeshCleanupStats& stats) {
    const std::size_t vertices = mesh.vertex_count();
    const std::size_t triangles = mesh.triangle_count();
    if (vertices == 0 || triangles == 0) {
        return;
    }

    // Vertex -> adjacent vertices (unique), vertex -> adjacent triangles.
    std::vector<std::vector<std::uint32_t>> adjacent(vertices);
    std::vector<std::vector<std::uint32_t>> faces(vertices);
    for (std::size_t t = 0; t < triangles; ++t) {
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t a = mesh.indices()[t * 3 + static_cast<std::size_t>(k)];
            const std::uint32_t b =
                mesh.indices()[t * 3 + static_cast<std::size_t>((k + 1) % 3)];
            faces[a].push_back(static_cast<std::uint32_t>(t));
            if (std::find(adjacent[a].begin(), adjacent[a].end(), b) == adjacent[a].end()) {
                adjacent[a].push_back(b);
            }
        }
    }

    // Per-face normals for the dihedral mask.
    std::vector<Vector3f> face_normal(triangles);
    for (std::size_t t = 0; t < triangles; ++t) {
        const Vector3f a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
        const Vector3f b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
        const Vector3f c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
        Vector3f n = (b - a).cross(c - a);
        const float len = n.norm();
        if (len > 0.0f) {
            face_normal[t] = n / len;
        } else {
            face_normal[t] = Vector3f::Zero();
        }
    }

    const double cos_pin = std::cos(config.max_dihedral_deg * kDegToRad);
    // Per-iteration mask recomputation: pinned vertices change the local
    // geometry, so the mask must follow the smoothed positions.
    std::vector<std::uint8_t> pinned(vertices, 0);
    for (int iter = 0; iter < std::max(1, config.smoothing_iterations); ++iter) {
        // Determine the pinned set from current face normals.
        std::fill(pinned.begin(), pinned.end(), 0);
        for (std::size_t i = 0; i < vertices; ++i) {
            bool sharp = false;
            for (const std::uint32_t t : faces[i]) {
                for (const std::uint32_t other : faces[i]) {
                    if (t == other) {
                        continue;
                    }
                    const Vector3f& nt = face_normal[t];
                    const Vector3f& no = face_normal[other];
                    const float dt = nt.dot(no);
                    if (dt <= static_cast<float>(cos_pin)) {
                        sharp = true;
                        break;
                    }
                }
                if (sharp) {
                    break;
                }
            }
            pinned[i] = sharp ? 1u : 0u;
        }

        // Accumulate neighbour midpoints (Jacobi: source = current mesh).
        std::vector<std::uint8_t> touched(vertices, 0);
        std::vector<float> target(static_cast<std::size_t>(vertices) * 3, 0.0f);
        for (std::size_t i = 0; i < vertices; ++i) {
            if (adjacent[i].empty()) {
                continue;
            }
            Vector3f sum = Vector3f::Zero();
            for (const std::uint32_t nb : adjacent[i]) {
                sum += mesh.vertices()[nb].position;
            }
            const Vector3f avg = sum / static_cast<float>(adjacent[i].size());
            target[i * 3 + 0] = avg.x();
            target[i * 3 + 1] = avg.y();
            target[i * 3 + 2] = avg.z();
            touched[i] = 1;
        }
        std::uint32_t moved = 0;
        for (std::size_t i = 0; i < vertices; ++i) {
            if (touched[i] == 0 || pinned[i] != 0) {
                continue;
            }
            auto& v = mesh.vertices_mut()[i];
            const Eigen::Vector3f delta(
                target[i * 3 + 0] - v.position.x(),
                target[i * 3 + 1] - v.position.y(),
                target[i * 3 + 2] - v.position.z());
            if (delta.norm() <= 0.0f) {
                continue;
            }
            v.position += delta;  // full-weight Laplace step (lambda = 1)
            ++moved;
        }
        // Recompute face normals for the next iteration's mask.
        for (std::size_t t = 0; t < triangles; ++t) {
            const Vector3f a = mesh.vertices()[mesh.indices()[t * 3 + 0]].position;
            const Vector3f b = mesh.vertices()[mesh.indices()[t * 3 + 1]].position;
            const Vector3f c = mesh.vertices()[mesh.indices()[t * 3 + 2]].position;
            Vector3f n = (b - a).cross(c - a);
            const float len = n.norm();
            if (len > 0.0f) {
                face_normal[t] = n / len;
            } else {
                face_normal[t] = Vector3f::Zero();
            }
        }
        stats.smoothed_vertices += moved;
    }
}

}  // namespace

Result<MeshCleanupStats, Error> MeshCleanup::apply(const MeshCleanupConfig& config,
                                                   geometry::Mesh& mesh) {
    MeshCleanupStats stats;
    const std::size_t vertices = mesh.vertex_count();
    const std::size_t triangles = mesh.triangle_count();

    // Index sanity: the cleanup must never walk out of bounds silently.
    for (std::size_t t = 0; t < triangles * 3; ++t) {
        if (static_cast<std::size_t>(mesh.indices()[t]) >= vertices) {
            return make_unexpected(Error{CoreError::InvalidArgument, 0});
        }
    }

    if (triangles == 0) {
        return stats;
    }

    if (config.components_enabled) {
        drop_small_and_far_components(config, mesh, stats);
    }
    if (config.outliers_enabled) {
        drop_outlier_vertices(config, mesh, stats);
    }
    if (config.shells_enabled) {
        drop_zero_thickness_shells(config, mesh, stats);
    }
    if (config.fins_enabled) {
        drop_fin_triangles(config, mesh, stats);
    }
    if (config.holes_enabled) {
        fill_small_holes(config, mesh, stats);
    }
    if (config.smoothing_enabled && config.smoothing_iterations > 0) {
        laplacian_smooth(config, mesh, stats);
    }
    return stats;
}

}  // namespace capture
}  // namespace camlidar
