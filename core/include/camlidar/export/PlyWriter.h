#pragma once

// ASCII PLY writer (first exporter). Deterministic formatting: fixed
// decimal precision, vertex-major order, no locale dependence (C locale
// digits only). Binary PLY, OBJ, STL come later behind IExporter.

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/export/IExporter.h"
#include "camlidar/export/PlyFormat.h"

namespace camlidar {
namespace export_ {

class PlyWriter final : public IExporter {
public:
    explicit PlyWriter(PlyFormat format = PlyFormat::Ascii) noexcept : format_(format) {}

    [[nodiscard]] camlidar::export_::Format format() const noexcept override {
        return camlidar::export_::Format::Ply;
    }

    [[nodiscard]] Result<void, Error> write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                            const ExportOptions& options) override;

private:
    PlyFormat format_;
};

}  // namespace export_
}  // namespace camlidar
