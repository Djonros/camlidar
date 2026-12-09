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

#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/TsdfVolume.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace capture {

class SurfaceExtractor {
public:
    SurfaceExtractor() = delete;

    // Extracts the sdf=0 isosurface of `volume` as a shared-vertex triangle
    // mesh. InvalidArgument when the volume has no allocated blocks.
    [[nodiscard]] static Result<geometry::Mesh, Error> extract(
        const TsdfVolume& volume) noexcept;
};

}  // namespace capture
}  // namespace camlidar
