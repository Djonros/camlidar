#pragma once

// Exporter contract for mesh output formats.
// USDZ/glTF/OBJ/STL/PLY writers implement this interface; each is added in
// its own increment with a round-trip or reference-reader unit test.

#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace export_ {

enum class Format : int {
    Ply = 0,
    Obj = 1,
    Stl = 2,
    Gltf = 3,
    Usdz = 4,
};

struct ExportOptions {
    // Decimal digits for float text formatting. 9 is float max_digits10:
    // parsing back yields the identical float32 bits.
    int float_precision = 9;
    // Deterministic ordering by construction; kept explicit for future
    // parallel writers that must sort before emitting.
    bool stable_vertex_order = true;
};

class IExporter {
public:
    virtual ~IExporter() = default;

    [[nodiscard]] virtual Format format() const noexcept = 0;

    // Writes mesh to path (UTF-8). Must be deterministic: same mesh + options
    // produce byte-identical files on all platforms.
    [[nodiscard]] virtual Result<void, Error> write(const ::camlidar::geometry::Mesh& mesh,
                                                    const char* path,
                                                    const ExportOptions& options) = 0;
};

}  // namespace export_
}  // namespace camlidar
