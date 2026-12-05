#pragma once

// STL writer (third exporter). Binary form is the primary output: fixed
// 84-byte prefix, 50 bytes per triangle, little-endian float32, no locale
// dependence. ASCII is provided for tools that require text STL.
// Determinism: triangle order follows the mesh index stream; float32 bits
// are written verbatim (mesh normals are normalized before encoding).
//
// STL has no vertex sharing: every triangle carries its three corners, so
// output size is 50 * triangle_count + 84 bytes. Attribute byte count is
// always zero (no per-facet color in this increment).

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/export/IExporter.h"
#include "camlidar/export/StlFormat.h"

namespace camlidar {
namespace export_ {

class StlWriter final : public IExporter {
public:
    explicit StlWriter(StlFormat format = StlFormat::Binary) noexcept : format_(format) {}

    [[nodiscard]] camlidar::export_::Format format() const noexcept override {
        return camlidar::export_::Format::Stl;
    }

    [[nodiscard]] Result<void, Error> write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                            const ExportOptions& options) override;

private:
    StlFormat format_;
};

}  // namespace export_
}  // namespace camlidar
