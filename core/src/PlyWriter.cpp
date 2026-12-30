#include "camlidar/export/PlyWriter.h"

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>

#include "camlidar/geometry/Mesh.h"
#include "ExportGate.h"

namespace camlidar {
namespace export_ {

namespace {

// Formats one float deterministically: C-locale digits, %.*g, always finite
// (caller filters non-finite values). Returns number of chars appended.
void append_float(std::string& out, float v, int precision) {
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.*g", precision, static_cast<double>(v));
    if (n > 0) {
        out.append(buf, static_cast<std::size_t>(n));
    }
}

Result<void, Error> write_ascii(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                const ExportOptions& options) {
    const std::size_t vertex_count = mesh.vertex_count();
    const std::size_t triangle_count = mesh.triangle_count();
    if (vertex_count == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (vertex_count > static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max())) {
        return make_unexpected(Error{CoreError::Unsupported, 1});
    }
    if (options.float_precision < 1 || options.float_precision > 9) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }

    // Reject non-finite geometry: "nan"/"inf" are invalid PLY ASCII numbers
    // and would break round-trips silently.
    const ::camlidar::geometry::MeshVertex* vertices = mesh.vertices();
    for (std::size_t i = 0; i < vertex_count; ++i) {
        for (int c = 0; c < 3; ++c) {
            if (!std::isfinite(vertices[i].position[c]) || !std::isfinite(vertices[i].normal[c])) {
                return make_unexpected(Error{CoreError::InvalidArgument, 3});
            }
        }
    }

    // Pre-size: ~6 floats x ~14 chars + separators per vertex, 16 bytes per face.
    std::string out;
    out.reserve(1024 + vertex_count * 96 + triangle_count * 16);

    out += "ply\n";
    out += "format ascii 1.0\n";
    out += "comment Camlidar deterministic export\n";
    out += "element vertex ";
    out += std::to_string(vertex_count);
    out += "\n";
    out += "property float x\n";
    out += "property float y\n";
    out += "property float z\n";
    out += "property float nx\n";
    out += "property float ny\n";
    out += "property float nz\n";
    const std::uint8_t* colors = mesh.has_colors() ? mesh.colors() : nullptr;
    if (colors != nullptr) {
        out += "property uchar red\n";
        out += "property uchar green\n";
        out += "property uchar blue\n";
    }
    out += "element face ";
    out += std::to_string(triangle_count);
    out += "\n";
    out += "property list uchar int vertex_indices\n";
    out += "end_header\n";

    const int precision = options.float_precision;
    for (std::size_t i = 0; i < vertex_count; ++i) {
        const ::camlidar::geometry::MeshVertex& v = vertices[i];
        append_float(out, v.position.x(), precision);
        out += ' ';
        append_float(out, v.position.y(), precision);
        out += ' ';
        append_float(out, v.position.z(), precision);
        out += ' ';
        append_float(out, v.normal.x(), precision);
        out += ' ';
        append_float(out, v.normal.y(), precision);
        out += ' ';
        append_float(out, v.normal.z(), precision);
        for (std::size_t c = 0; colors != nullptr && c < 3; ++c) {
            out += ' ';
            out += std::to_string(static_cast<int>(colors[i * 3 + c]));
        }
        out += '\n';
    }

    const ::camlidar::geometry::Mesh::Index* indices = mesh.indices();
    for (std::size_t t = 0; t < triangle_count; ++t) {
        out += "3 ";
        out += std::to_string(static_cast<long long>(indices[t * 3 + 0]));
        out += ' ';
        out += std::to_string(static_cast<long long>(indices[t * 3 + 1]));
        out += ' ';
        out += std::to_string(static_cast<long long>(indices[t * 3 + 2]));
        out += '\n';
    }

    // Write via stdio with explicit binary mode on Windows; no locale use.
    std::FILE* f = std::fopen(path, "wb");
    if (f == nullptr) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    const std::size_t written = std::fwrite(out.data(), 1, out.size(), f);
    const int close_rc = std::fclose(f);
    if (written != out.size() || close_rc != 0) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    return {};
}

}  // namespace

Result<void, Error> PlyWriter::write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                     const ExportOptions& options) {
    if (path == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    // Monetization gate (docs/monetization.md): shared with all exporters
    // via ExportGate.h.
    if (const auto gate = detail::check_export_allowed(); !gate.is_ok()) {
        return gate;
    }
    switch (format_) {
        case PlyFormat::Ascii:
            return write_ascii(mesh, path, options);
        case PlyFormat::BinaryLittle:
            return make_unexpected(Error{CoreError::Unsupported, 1});
    }
    return make_unexpected(Error{CoreError::Unsupported, 2});
}

}  // namespace export_
}  // namespace camlidar
