#pragma once

// Isosurface extraction from the TSDF volume (v0.1.18): marching
// tetrahedra - a marching-cubes-family contouring with a fixed 6-tetrahedron
// decomposition of each cube. Chosen over the classical 256-case cube table
// for compactness and freedom from topological ambiguity; the decomposition
// shares the main diagonal (corner 0 -> corner 6), which splits every cube
// face along a diagonal that adjacent cubes agree on, so the extracted
// surface is watertight across cell borders.
//
// Mesh quality properties:
//   - Shared vertices: a global edge hash keys each cut edge by its
//     canonical (min endpoint voxel, direction), so two cells sharing an
//     edge produce ONE vertex. The mesh is watertight (no per-cell
//     duplicates) and directly compatible with MeshCleanup/MeshEdit and the
//     exporters.
//   - Normals: per-vertex normals from the trilinear field gradient of the
//     cell that first created the vertex, negated so they face the free
//     space (toward the camera) - the legacy "faces the sensor" convention.
//   - Winding: each triangle is emitted so its geometric normal agrees with
//     the vertex normal (flip checked against the first vertex's gradient),
//     so exported meshes light correctly.
//   - Determinism: cells iterate over sorted block keys, fixed in-block
//     order; identical volumes produce bit-identical meshes on every
//     platform.
//
// Cells with any unobserved corner (weight 0, sdf NaN) are skipped: the
// extracted surface ends at the observed-region boundary and never
// hallucinates geometry into unexplored space.
//
// Observation gate: a cell is meshed only when every corner was seen by at
// least min_observation_count integrating rays (TsdfVolume n_obs). Default
// 1 keeps the bare TsdfVolume/extract contract (any observed voxel meshes);
// production raises it via FusionOptions so single-frame noise can never
// mint a surface.

#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/TsdfVolume.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

struct SurfaceExtractorConfig {
    // Minimum per-voxel observation count for a meshable cell corner.
    // 1 = the historical behavior (any observed voxel counts).
    std::uint32_t min_observation_count = 1;
};

// Optional per-extract counters (platform diagnostics): the share of
// surface the observation gate removed is
// gate_suppressed_cells / observed_cells.
struct SurfaceExtractorStats {
    // Cells with all 8 corners observed (weight > 0): the would-be surface
    // candidate set under no observation gate.
    std::uint64_t observed_cells = 0;
    // Candidate cells suppressed by min_observation_count.
    std::uint64_t gate_suppressed_cells = 0;
    // Candidate cells that passed the gate.
    std::uint64_t meshed_cells = 0;
};

class SurfaceExtractor {
public:
    SurfaceExtractor() = delete;

    // Extracts the sdf=0 isosurface of `volume` as a shared-vertex triangle
    // mesh. InvalidArgument when the volume has no allocated blocks. When
    // `stats` is non-null it receives the gate counters (left untouched on
    // the error return).
    [[nodiscard]] static Result<geometry::Mesh, Error> extract(
        const TsdfVolume& volume,
        const SurfaceExtractorConfig& config = SurfaceExtractorConfig{},
        SurfaceExtractorStats* stats = nullptr) noexcept;
};

}  // namespace capture
}  // namespace camlidar
