#pragma once

// Screen-space meshing (docs/architecture.md, meshing increment): builds
// triangles between 2x2 pixel neighbourhoods of one unprojected frame.
// Connectivity comes from the screen grid (pixel_xy), not from 3D
// proximity, so the result is stable and deterministic: every accepted
// 2x2 quad becomes two triangles split along the same diagonal.
//
// The mesher is a pure function over one frame's cloud; cross-frame
// stitching lands with TSDF-style fusion in a later increment. Memory
// goes through the global MemoryBudget: index allocation reserves before
// growing and fails with OutOfMemory instead of over-committing.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/DepthUnprojector.h"

namespace camlidar {
namespace capture {

class ScreenSpaceMesher {
public:
    ScreenSpaceMesher() = delete;

    // Appends the quad triangles for `frame` into `indices` (Mesh::Index
    // triplets). `base` is the vertex index of the frame's first point
    // (points are appended in pixel order, matching pixel_indices).
    // Returns InvalidArgument when a pixel_xy pair exceeds 2^32-1 per axis
    // (cannot happen with real sensors; guards the packed encoding).
    [[nodiscard]] static Result<void, Error> append_triangles(
        const UnprojectedFrame& frame, std::uint32_t base,
        std::vector<std::uint32_t>& indices);
};

}  // namespace capture
}  // namespace camlidar
