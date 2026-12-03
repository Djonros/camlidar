#pragma once

// ASCII OBJ writer (second exporter). Deterministic formatting: fixed
// decimal precision, positions then normals, 1-based `v//vn` face indices,
// no locale dependence (C locale digits only). Texture coordinates
// (vt/mtllib/usemtl) are out of scope for this increment; binary OBJ is
// not an OBJ concept, so no sub-format selector exists.

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/export/IExporter.h"

namespace camlidar {
namespace export_ {

class ObjWriter final : public IExporter {
public:
    ObjWriter() = default;

    [[nodiscard]] camlidar::export_::Format format() const noexcept override {
        return camlidar::export_::Format::Obj;
    }

    [[nodiscard]] Result<void, Error> write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                            const ExportOptions& options) override;
};

}  // namespace export_
}  // namespace camlidar
