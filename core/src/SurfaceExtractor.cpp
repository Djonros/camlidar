#include "camlidar/capture/SurfaceExtractor.h"

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

namespace camlidar {
namespace capture {

namespace {

// Cube corner offsets in voxel steps. The main diagonal is 0 -> 6.
constexpr std::int32_t kCornerOffset[8][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
    {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
};

// 6-tetrahedron decomposition around the 0-6 main diagonal. The induced
// face diagonals match between neighbouring cubes (z-face 4-6 == the +z
// neighbour's 0-2, x-face 1-6 == the +x neighbour's 0-7, y-face 0-5 == the
// +y neighbour's 3-6), so the extracted surface is conforming/watertight.
constexpr std::int32_t kTets[6][4] = {
    {0, 1, 2, 6},
    {0, 2, 3, 6},
    {0, 3, 7, 6},
    {0, 7, 4, 6},
    {0, 4, 5, 6},
    {0, 5, 1, 6},
};

// Tetrahedron edge list (tet-local corner pairs). Tet edges are cube edges,
// cube face diagonals or the main diagonal; all three types canonicalize
// through the same (per-axis min endpoint, abs direction) key below.
constexpr std::int32_t kTetEdges[6][2] = {
    {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3},
};

// Cut-edge case tables (tet-local edge ids per triangle). Case id bit t is
// set when tet corner t is inside (sdf < 0). Winding is fixed later against
// a free-side corner, so only the cut-set topology matters here.
//   1 corner inside: one triangle over the 3 edges from that corner.
//   2 corners inside: one quad over the 4 boundary edges, split by the
//     (first edge, last edge) diagonal into two triangles.
// Case 7 (corners 0,1,2 inside, 3 free) and case 14 (corners 1,2,3 inside,
// 0 free) are complements and share the cut-edge set {2,4,5}; the table
// must NOT contain edges between two inside corners (t = -inf) or two
// free corners (t = +inf) - the interpolation guard would place such
// vertices at edge midpoints, one full voxel behind the true surface.
constexpr std::int32_t kCaseTris[16][2][3] = {
    {{-1, -1, -1}, {-1, -1, -1}},            // 0: empty
    {{0, 1, 2}, {-1, -1, -1}},               // 1: corner 0
    {{0, 3, 4}, {-1, -1, -1}},               // 2: corner 1
    {{1, 2, 4}, {1, 4, 3}},                  // 3: corners 0,1
    {{1, 3, 5}, {-1, -1, -1}},               // 4: corner 2
    {{0, 2, 5}, {0, 5, 3}},                  // 5: corners 0,2
    {{0, 1, 5}, {0, 5, 4}},                  // 6: corners 1,2
    {{2, 4, 5}, {-1, -1, -1}},               // 7: corners 0,1,2 in
    {{2, 4, 5}, {-1, -1, -1}},               // 8: corner 3
    {{0, 1, 5}, {0, 5, 4}},                  // 9: corners 0,3
    {{0, 2, 5}, {0, 5, 3}},                  // 10: corners 1,3
    {{1, 3, 5}, {-1, -1, -1}},               // 11: corners 0,1,3 in
    {{1, 2, 4}, {1, 4, 3}},                  // 12: corners 2,3
    {{0, 3, 4}, {-1, -1, -1}},               // 13: corners 0,2,3 in
    {{0, 1, 2}, {-1, -1, -1}},               // 14: corners 1,2,3 in
    {{-1, -1, -1}, {-1, -1, -1}},            // 15: full
};

// Edge-key layout: 20 bits per axis (bias 2^19) for the per-axis-min
// absolute voxel of the edge endpoints + 3 bits abs direction id. Endpoints
// differ per axis by 0/1, so (per-axis min, abs direction) identifies the
// edge globally; both cells touching a shared edge produce the same key.
constexpr std::int64_t kEdgeBias = 1 << 19;

std::uint64_t edge_key(std::int32_t vx, std::int32_t vy, std::int32_t vz,
                       std::int32_t dx, std::int32_t dy, std::int32_t dz) noexcept {
    const std::uint64_t x =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(vx + kEdgeBias));
    const std::uint64_t y =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(vy + kEdgeBias));
    const std::uint64_t z =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(vz + kEdgeBias));
    const std::uint64_t dir = static_cast<std::uint64_t>(
        (dx != 0 ? 1 : 0) + (dy != 0 ? 2 : 0) + (dz != 0 ? 4 : 0));
    return x | (y << 20) | (z << 40) | (dir << 60);
}

// Block-cached voxel reader: consecutive corner reads mostly stay in one
// block; the cache reloads on block crossing.
struct VoxelReader {
    const TsdfVolume& volume;
    std::uint64_t key = 0;
    const float* sdf = nullptr;
    const std::uint16_t* weight = nullptr;
    const std::uint16_t* obs = nullptr;
    bool valid = false;

    bool load(std::int32_t gx, std::int32_t gy, std::int32_t gz) noexcept {
        const std::uint64_t k = TsdfVolume::pack_block_key(gx >> 4, gy >> 4, gz >> 4);
        if (valid && k == key) {
            return true;
        }
        sdf = volume.block_sdf(k);
        weight = volume.block_weight(k);
        obs = volume.block_obs(k);
        key = k;
        valid = sdf != nullptr && weight != nullptr && obs != nullptr;
        return valid;
    }
};

}  // namespace

Result<geometry::Mesh, Error> SurfaceExtractor::extract(
    const TsdfVolume& volume, const SurfaceExtractorConfig& config,
    SurfaceExtractorStats* stats) noexcept {
    if (volume.block_count() == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    const double voxel = volume.voxel_size();
    // Gate floor: 1 = no gate (any observed voxel meshes).
    const std::uint32_t min_obs =
        config.min_observation_count == 0 ? 1 : config.min_observation_count;
    SurfaceExtractorStats local_stats;
    SurfaceExtractorStats& cell_stats = stats != nullptr ? *stats : local_stats;
    cell_stats = SurfaceExtractorStats{};

    geometry::Mesh mesh;
    std::unordered_map<std::uint64_t, std::uint32_t> edge_vertices;
    edge_vertices.reserve(8192);
    std::vector<Eigen::Vector3d> normal_accum;

    VoxelReader reader{volume};
    const std::vector<std::uint64_t> keys = volume.sorted_block_keys();

    // Creates or reuses the shared isosurface vertex on the cube edge
    // between the cell corners a and b (corner ids; the edge is one of:
    // cube edge, face diagonal, main diagonal). Interpolation endpoints are
    // ordered by absolute voxel coordinates, so both cells touching this
    // edge produce a bit-identical vertex.
    auto edge_vertex = [&](const std::int32_t gx, const std::int32_t gy,
                           const std::int32_t gz, const double cv[8],
                           const std::int32_t a, const std::int32_t b) noexcept
        -> std::uint32_t {
        const std::int32_t ax = kCornerOffset[a][0];
        const std::int32_t ay = kCornerOffset[a][1];
        const std::int32_t az = kCornerOffset[a][2];
        const std::int32_t bx = kCornerOffset[b][0];
        const std::int32_t by = kCornerOffset[b][1];
        const std::int32_t bz = kCornerOffset[b][2];
        const std::int32_t min_x = ax < bx ? ax : bx;
        const std::int32_t min_y = ay < by ? ay : by;
        const std::int32_t min_z = az < bz ? az : bz;
        const std::uint64_t key =
            edge_key(gx + min_x, gy + min_y, gz + min_z, bx - ax != 0 ? (bx - ax) : (ax - bx),
                     by - ay != 0 ? (by - ay) : (ay - by),
                     bz - az != 0 ? (bz - az) : (az - bz));

        auto it = edge_vertices.find(key);
        if (it != edge_vertices.end()) {
            return it->second;
        }

        // Interpolation endpoint order: absolute voxel coordinates,
        // lexicographic. Both endpoints are the same absolute voxels from
        // any cell, so this order - and therefore t - is canonical.
        const bool swap = (gx + ax) > (gx + bx) ||
                          ((gx + ax) == (gx + bx) && (gy + ay) > (gy + by)) ||
                          ((gx + ax) == (gx + bx) && (gy + ay) == (gy + by) &&
                           (gz + az) > (gz + bz));
        const std::int32_t p0 = swap ? b : a;
        const std::int32_t p1 = swap ? a : b;
        const double f0 = cv[p0];
        const double f1 = cv[p1];
        double t = f0 / (f0 - f1);
        if (!std::isfinite(t)) {
            t = 0.5;
        } else if (t < 0.0) {
            t = 0.0;
        } else if (t > 1.0) {
            t = 1.0;
        }
        const double px =
            (static_cast<double>(gx + kCornerOffset[p0][0]) + 0.5) * voxel +
            t * static_cast<double>(kCornerOffset[p1][0] - kCornerOffset[p0][0]) * voxel;
        const double py =
            (static_cast<double>(gy + kCornerOffset[p0][1]) + 0.5) * voxel +
            t * static_cast<double>(kCornerOffset[p1][1] - kCornerOffset[p0][1]) * voxel;
        const double pz =
            (static_cast<double>(gz + kCornerOffset[p0][2]) + 0.5) * voxel +
            t * static_cast<double>(kCornerOffset[p1][2] - kCornerOffset[p0][2]) * voxel;

        const auto idx = static_cast<std::uint32_t>(mesh.vertex_count());
        camlidar::geometry::MeshVertex vertex;
        vertex.position =
            Eigen::Vector3f(static_cast<float>(px), static_cast<float>(py),
                            static_cast<float>(pz));
        vertex.normal = Eigen::Vector3f::Zero();
        mesh.add_vertex(vertex);
        normal_accum.emplace_back(Eigen::Vector3d::Zero());
        edge_vertices.emplace(key, idx);
        return idx;
    };

    for (const std::uint64_t key : keys) {
        const std::array<std::int32_t, 3> origin = TsdfVolume::unpack_block_key(key);
        const std::int32_t ox =
            origin[0] * static_cast<std::int32_t>(TsdfConfig::kBlockDim);
        const std::int32_t oy =
            origin[1] * static_cast<std::int32_t>(TsdfConfig::kBlockDim);
        const std::int32_t oz =
            origin[2] * static_cast<std::int32_t>(TsdfConfig::kBlockDim);

        for (std::uint32_t lz = 0; lz < TsdfConfig::kBlockDim; ++lz) {
            for (std::uint32_t ly = 0; ly < TsdfConfig::kBlockDim; ++ly) {
                for (std::uint32_t lx = 0; lx < TsdfConfig::kBlockDim; ++lx) {
                    const std::int32_t gx = ox + static_cast<std::int32_t>(lx);
                    const std::int32_t gy = oy + static_cast<std::int32_t>(ly);
                    const std::int32_t gz = oz + static_cast<std::int32_t>(lz);

                    // Gather the 8 cube corners; any unobserved corner
                    // (unallocated block or weight 0) or a corner seen by
                    // fewer than min_observation_count integrating rays
                    // skips the cell. The count is the real observation
                    // number: a single noisy integration can carry a large
                    // band-edge weight share, so gating on weight laced
                    // the surface with thin holes ("camouflage net") while
                    // single-frame noise minted phantom sheets.
                    // Gather the 8 cube corners; any unobserved corner
                    // (unallocated block or weight 0) or a corner seen by
                    // fewer than min_observation_count integrating rays
                    // skips the cell. The count is the real observation
                    // number: a single noisy integration can carry a large
                    // band-edge weight share, so gating on weight laced
                    // the surface with thin holes ("camouflage net") while
                    // single-frame noise minted phantom sheets.
                    double cv[8];
                    bool observed = true;
                    for (std::int32_t corner = 0; corner < 8; ++corner) {
                        const std::int32_t cx = gx + kCornerOffset[corner][0];
                        const std::int32_t cy = gy + kCornerOffset[corner][1];
                        const std::int32_t cz = gz + kCornerOffset[corner][2];
                        if (!reader.load(cx, cy, cz)) {
                            observed = false;
                            break;
                        }
                        const std::size_t idx =
                            (static_cast<std::size_t>(cz & 15) << 8) |
                            (static_cast<std::size_t>(cy & 15) << 4) |
                            static_cast<std::size_t>(cx & 15);
                        if (reader.weight[idx] == 0) {
                            observed = false;
                            break;
                        }
                        cv[corner] = static_cast<double>(reader.sdf[idx]);
                    }
                    if (!observed) {
                        continue;
                    }
                    ++cell_stats.observed_cells;
                    // Observation gate: every corner needs min_obs rays.
                    bool gated = false;
                    for (std::int32_t corner = 0; corner < 8 && !gated; ++corner) {
                        const std::int32_t cx = gx + kCornerOffset[corner][0];
                        const std::int32_t cy = gy + kCornerOffset[corner][1];
                        const std::int32_t cz = gz + kCornerOffset[corner][2];
                        // Re-load: corners can cross a block boundary (the
                        // +1 corner of an edge cell lives in the neighbour).
                        if (!reader.load(cx, cy, cz)) {
                            gated = true;
                            break;
                        }
                        const std::size_t idx =
                            (static_cast<std::size_t>(cz & 15) << 8) |
                            (static_cast<std::size_t>(cy & 15) << 4) |
                            static_cast<std::size_t>(cx & 15);
                        if (reader.obs[idx] < static_cast<std::uint16_t>(min_obs)) {
                            gated = true;
                        }
                    }
                    if (gated) {
                        ++cell_stats.gate_suppressed_cells;
                        continue;
                    }
                    ++cell_stats.meshed_cells;

                    for (const auto& tet : kTets) {
                        const bool inside[4] = {
                            cv[tet[0]] < 0.0, cv[tet[1]] < 0.0,
                            cv[tet[2]] < 0.0, cv[tet[3]] < 0.0};
                        const std::uint32_t case_id = (inside[0] ? 1u : 0u) |
                                                      (inside[1] ? 2u : 0u) |
                                                      (inside[2] ? 4u : 0u) |
                                                      (inside[3] ? 8u : 0u);
                        if (case_id == 0u || case_id == 15u) {
                            continue;
                        }

                        // First inside corner (sdf < 0 = free space toward
                        // the camera): the winding reference. The cut
                        // polygon separates free corners from behind-surface
                        // corners, so any free corner decides the side.
                        std::int32_t free_corner = tet[0];
                        for (std::int32_t t = 0; t < 4; ++t) {
                            if (inside[t]) {
                                free_corner = tet[t];
                                break;
                            }
                        }

                        for (std::int32_t tri = 0; tri < 2; ++tri) {
                            const std::int32_t e0 = kCaseTris[case_id][tri][0];
                            if (e0 < 0) {
                                break;
                            }
                            const std::int32_t e1 = kCaseTris[case_id][tri][1];
                            const std::int32_t e2 = kCaseTris[case_id][tri][2];
                            const std::uint32_t v0 = edge_vertex(
                                gx, gy, gz, cv, tet[kTetEdges[e0][0]],
                                tet[kTetEdges[e0][1]]);
                            const std::uint32_t v1 = edge_vertex(
                                gx, gy, gz, cv, tet[kTetEdges[e1][0]],
                                tet[kTetEdges[e1][1]]);
                            const std::uint32_t v2 = edge_vertex(
                                gx, gy, gz, cv, tet[kTetEdges[e2][0]],
                                tet[kTetEdges[e2][1]]);
                            if (v0 == v1 || v1 == v2 || v0 == v2) {
                                continue;  // degenerate guard
                            }

                            // Winding: the geometric normal must face the
                            // free side (sdf < 0 = toward the camera).
                            const auto& va = mesh.vertices()[v0].position;
                            const auto& vb = mesh.vertices()[v1].position;
                            const auto& vc = mesh.vertices()[v2].position;
                            const Eigen::Vector3d a(static_cast<double>(va.x()),
                                                    static_cast<double>(va.y()),
                                                    static_cast<double>(va.z()));
                            const Eigen::Vector3d b(static_cast<double>(vb.x()),
                                                    static_cast<double>(vb.y()),
                                                    static_cast<double>(vb.z()));
                            const Eigen::Vector3d c(static_cast<double>(vc.x()),
                                                    static_cast<double>(vc.y()),
                                                    static_cast<double>(vc.z()));
                            Eigen::Vector3d n = (b - a).cross(c - a);
                            const double fx =
                                (static_cast<double>(gx + kCornerOffset[free_corner][0]) +
                                 0.5) * voxel;
                            const double fy =
                                (static_cast<double>(gy + kCornerOffset[free_corner][1]) +
                                 0.5) * voxel;
                            const double fz =
                                (static_cast<double>(gz + kCornerOffset[free_corner][2]) +
                                 0.5) * voxel;
                            const Eigen::Vector3d to_free =
                                Eigen::Vector3d(fx, fy, fz) - (a + b + c) / 3.0;
                            const bool flipped = n.dot(to_free) < 0.0;
                            if (flipped) {
                                mesh.add_triangle(v0, v2, v1);
                                n = -n;
                            } else {
                                mesh.add_triangle(v0, v1, v2);
                            }
                            normal_accum[v0] += n;
                            normal_accum[v1] += n;
                            normal_accum[v2] += n;
                        }
                    }
                }
            }
        }
    }

    // Normalize accumulated area-weighted normals; degenerate ones stay 0
    // (MeshCleanup and the exporters already handle zero normals).
    const std::size_t count = mesh.vertex_count();
    for (std::size_t i = 0; i < count; ++i) {
        const double len = normal_accum[i].norm();
        if (len > 1e-12) {
            const Eigen::Vector3d n = normal_accum[i] / len;
            mesh.vertices_mut()[i].normal = Eigen::Vector3f(
                static_cast<float>(n.x()), static_cast<float>(n.y()),
                static_cast<float>(n.z()));
        }
    }
    return mesh;
}

}  // namespace capture
}  // namespace camlidar
