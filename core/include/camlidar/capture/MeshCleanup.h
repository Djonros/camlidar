#pragma once

// Mesh post-processing (docs/architecture.md, F2.9): runs after meshing
// (FusionStage::build_mesh / any IMesher), before export and the F2.6
// pipeline. Fixes the per-frame screen-space meshing artifacts: floating
// sheets, needle triangles, fins, two-sided zero-thickness shells.
//
// Steps (MeshCleanupConfig, each independently switchable; the TЗ weight
// gate waits for TSDF - screen-space meshes carry no observation weights):
//   1. connected components: keep the component containing the scan-area
//      center (largest by area when the center misses every component);
//      drop the rest. min_component_area gates tiny islands.
//   2. statistical outliers: drop vertices whose mean distance to their
//      k nearest neighbours exceeds mean + stddev * sigma_factor over all
//      vertices (spatial-grid neighbour search, no O(n^2)).
//   3. fins: drop triangles with aspect ratio above max_aspect_ratio and
//      their chains (iterative re-test); drop two-sided zero-thickness
//      shells: triangle pairs sharing an edge (opposite winding) with local
//      thickness below min_shell_thickness.
//   4. small-hole fill: boundary edges (one adjacent triangle) are chained
//      into closed loops; loops with at most max_hole_boundary_edges edges
//      are triangulated with an ear-clipping fan around the loop centroid
//      (no new vertices added, winding follows the loop).
//   5. Laplacian smoothing: `smoothing_iterations` passes over the noise
//      mask only - the dihedral angle between adjacent face normals above
//      max_dihedral_deg pins the vertex (sharp edges never move).
//
// Determinism: fixed iteration order over mesh indices everywhere (no hash
// iteration in outputs); identical input yields identical output bytes.
// DeterministicRandom-style tie-breaks use (area, lowest index).

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

struct MeshCleanupConfig {
    // Defaults keep every step OFF: build_mesh() output stays
    // bit-identical until the platform enables cleanup explicitly (FST2
    // replay equivalence). The app turns steps on per scan.
    // 1. connected components.
    bool components_enabled = false;
    // Scan-area center in mesh space; the component containing it wins.
    double center[3] = {0.0, 0.0, 0.0};
    // Components with total triangle area below this (m^2) always drop.
    double min_component_area = 0.0005;
    // 2. statistical outliers.
    bool outliers_enabled = false;
    int outlier_neighbors = 16;
    double outlier_sigma_factor = 2.0;
    // 3. fins and zero-thickness shells.
    bool fins_enabled = false;
    double max_aspect_ratio = 20.0;
    bool shells_enabled = false;
    double min_shell_thickness = 0.002;  // 2 mm
    // 4. small-hole fill (boundary loops under the edge budget).
    bool holes_enabled = false;
    int max_hole_boundary_edges = 64;
    // 5. Laplacian smoothing (masked by the dihedral angle).
    bool smoothing_enabled = false;
    int smoothing_iterations = 2;
    double max_dihedral_deg = 60.0;
};

// Per-step counters for the before/after report (DoD).
struct MeshCleanupStats {
    std::uint32_t components_dropped = 0;
    std::uint32_t outlier_vertices_dropped = 0;
    std::uint32_t fin_triangles_dropped = 0;
    std::uint32_t shell_triangles_dropped = 0;
    std::uint32_t hole_triangles_added = 0;
    std::uint32_t smoothed_vertices = 0;

    [[nodiscard]] bool any() const noexcept {
        return components_dropped != 0 || outlier_vertices_dropped != 0 ||
               fin_triangles_dropped != 0 || shell_triangles_dropped != 0 ||
               hole_triangles_added != 0 || smoothed_vertices != 0;
    }
};

class MeshCleanup {
public:
    MeshCleanup() = delete;

    // Applies every enabled step in fixed order: components -> outliers ->
    // shells -> fins -> small-hole fill -> smoothing. Never fails on valid
    // meshes; all-flags-off returns the mesh untouched (same bytes).
    // InvalidArgument when the mesh is internally inconsistent (indices out
    // of range).
    [[nodiscard]] static Result<MeshCleanupStats, Error> apply(
        const MeshCleanupConfig& config, geometry::Mesh& mesh);
};

}  // namespace capture
}  // namespace camlidar
