#include "camlidar/export/ObjWriter.h"

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>

#include "ExportGate.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace export_ {

namespace {

// Same deterministic float formatter as the PLY writer: C-locale digits,
// %.*g, always finite (caller filters non-finite values).
void append_float(std::string& out, float v, int precision) {
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.*g", precision, static_cast<double>(v));
    if (n > 0) {
        out.append(buf, static_cast<std::size_t>(n));
    }
}

Result<void, Error> write_ascii_obj(const ::camlidar::geometry::Mesh& mesh, const char* path,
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

    // Reject non-finite geometry: "nan"/"inf" would parse in many OBJ
    // readers but silently break round-trips and downstream meshing.
    const ::camlidar::geometry::MeshVertex* vertices = mesh.vertices();
    for (std::size_t i = 0; i < vertex_count; ++i) {
        for (int c = 0; c < 3; ++c) {
            if (!std::isfinite(vertices[i].position[c]) || !std::isfinite(vertices[i].normal[c])) {
                return make_unexpected(Error{CoreError::InvalidArgument, 3});
            }
        }
    }

    // Pre-size: v/vn lines ~50 chars each, face lines ~72 chars each.
    std::string out;
    out.reserve(64 + vertex_count * 100 + triangle_count * 80);

    out += "# Camlidar deterministic export\n";

    const int precision = options.float_precision;
    const std::uint8_t* colors = mesh.has_colors() ? mesh.colors() : nullptr;
    for (std::size_t i = 0; i < vertex_count; ++i) {
        const ::camlidar::geometry::MeshVertex& v = vertices[i];
        out += "v ";
        append_float(out, v.position.x(), precision);
        out += ' ';
        append_float(out, v.position.y(), precision);
        out += ' ';
        append_float(out, v.position.z(), precision);
        // Widely supported extension (MeshLab, Blender): r g b in 0..1.
        for (std::size_t c = 0; colors != nullptr && c < 3; ++c) {
            out += ' ';
            append_float(out, static_cast<float>(colors[i * 3 + c]) / 255.0f, 4);
        }
        out += '\n';
    }
    for (std::size_t i = 0; i < vertex_count; ++i) {
        const ::camlidar::geometry::MeshVertex& v = vertices[i];
        out += "vn ";
        append_float(out, v.normal.x(), precision);
        out += ' ';
        append_float(out, v.normal.y(), precision);
        out += ' ';
        append_float(out, v.normal.z(), precision);
        out += '\n';
    }

    // OBJ indices are 1-based; v and vn share the vertex numbering, so each
    // face corner is emitted as `i//i`.
    const ::camlidar::geometry::Mesh::Index* indices = mesh.indices();
    for (std::size_t t = 0; t < triangle_count; ++t) {
        const std::uint32_t a = indices[t * 3 + 0] + 1u;
        const std::uint32_t b = indices[t * 3 + 1] + 1u;
        const std::uint32_t c = indices[t * 3 + 2] + 1u;
        out += "f ";
        out += std::to_string(a);
        out += "//";
        out += std::to_string(a);
        out += ' ';
        out += std::to_string(b);
        out += "//";
        out += std::to_string(b);
        out += ' ';
        out += std::to_string(c);
        out += "//";
        out += std::to_string(c);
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

Result<void, Error> ObjWriter::write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                     const ExportOptions& options) {
    if (path == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (const auto gate = detail::check_export_allowed(); !gate.is_ok()) {
        return gate;
    }
    return write_ascii_obj(mesh, path, options);
}

}  // namespace export_
}  // namespace camlidar
