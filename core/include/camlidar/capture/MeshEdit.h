#pragma once

// Mesh edit overlay (docs/architecture.md, "export editing"): applied after
// FusionStage::build_mesh(), before the writers. Never mutates the fused
// cloud - the raw data path (AR preview, reprocess) stays untouched.
//
// Steps (MeshEditConfig, each independently switchable, fixed order):
//   1. sphere crop: drop every triangle with at least one vertex outside
//     the sphere (center, radius). Whole-triangle gate keeps the mesh
//     watertight inside the sphere; orphaned vertices drop with their
//     triangles.
//   2. recenter: subtract the bounding-box center from every vertex so the
//     mesh sits at the origin.
//   3. scale: multiply every vertex by factor (after recenter, so it acts
//     around the mesh center).
//
// Determinism: fixed index order everywhere; identical input yields
// bit-identical output.

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

struct MeshEditConfig {
    // 1. sphere crop.
    bool crop_enabled = false;
    double crop_center[3] = {0.0, 0.0, 0.0};
    double crop_radius = 0.3;

    // 2. recenter to the bounding-box center.
    bool recenter_enabled = false;

    // 3. uniform scale around the (recentered) origin; 1.0 = no-op.
    bool scale_enabled = false;
    double scale_factor = 1.0;
};

// Per-step counters for the viewer status line.
struct MeshEditStats {
    std::uint32_t crop_triangles_dropped = 0;
    std::uint32_t crop_vertices_dropped = 0;
    std::uint32_t recentered_vertices = 0;
    std::uint32_t scaled_vertices = 0;

    [[nodiscard]] bool any() const noexcept {
        return crop_triangles_dropped != 0 || crop_vertices_dropped != 0 ||
               recentered_vertices != 0 || scaled_vertices != 0;
    }
};

class MeshEdit {
public:
    MeshEdit() = delete;

    // Applies every enabled step in fixed order: crop -> recenter -> scale.
    // All flags off returns the mesh untouched (same bytes). InvalidArgument
    // when the mesh is internally inconsistent (indices out of range) or
    // the config is invalid (non-finite fields, non-positive radius).
    [[nodiscard]] static Result<MeshEditStats, Error> apply(
        const MeshEditConfig& config, geometry::Mesh& mesh);

    // Rebuilds vertex/uv storage keeping only referenced vertices.
    [[nodiscard]] static Result<void, Error> compact(geometry::Mesh& mesh);
};

}  // namespace capture
}  // namespace camlidar
