#include "camlidar/export/StlWriter.h"

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include "ExportGate.h"
#include "camlidar/geometry/Mesh.h"

#include <Eigen/Geometry>

namespace camlidar {
namespace export_ {

namespace {

constexpr std::size_t kBinaryHeaderBytes = 80;
constexpr std::size_t kBinaryCountBytes = 4;
constexpr std::size_t kTriangleBytes = 50;  // 12 floats + uint16 attribute
constexpr std::size_t kFloatBytes = 4;

// Deterministic float32 encoder: memcpy of the float bits, little-endian by
// explicit byte order (host endianness never leaks into the file).
void put_f32le(std::uint8_t* out, float v) noexcept {
    static_assert(sizeof(std::uint32_t) == sizeof(float), "float32 expected");
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFFu);
    }
}

// Deterministic normal: cross(edge1, edge2) normalized in float64, then
// narrowed to float32. Zero-area triangles (degenerate fusion surfels) get
// a zero normal, which STL readers accept.
void facet_normal(const ::camlidar::geometry::MeshVertex& a,
                  const ::camlidar::geometry::MeshVertex& b,
                  const ::camlidar::geometry::MeshVertex& c, float out[3]) noexcept {
    const Eigen::Vector3d e1 = (b.position - a.position).cast<double>();
    const Eigen::Vector3d e2 = (c.position - a.position).cast<double>();
    const Eigen::Vector3d n = e1.cross(e2);
    const double len = n.norm();
    if (len <= 1e-12) {
        out[0] = 0.0f;
        out[1] = 0.0f;
        out[2] = 0.0f;
        return;
    }
    const Eigen::Vector3d unit = n / len;
    out[0] = static_cast<float>(unit.x());
    out[1] = static_cast<float>(unit.y());
    out[2] = static_cast<float>(unit.z());
}

// Same deterministic float formatter as PLY/OBJ: C-locale digits, %.*g.
void append_float(std::string& out, float v, int precision) {
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.*g", precision, static_cast<double>(v));
    if (n > 0) {
        out.append(buf, static_cast<std::size_t>(n));
    }
}

void append_vec(std::string& out, const Eigen::Vector3f& v, int precision) {
    append_float(out, v.x(), precision);
    out += ' ';
    append_float(out, v.y(), precision);
    out += ' ';
    append_float(out, v.z(), precision);
}

Result<void, Error> validate(const ::camlidar::geometry::Mesh& mesh,
                             const ExportOptions& options) {
    const std::size_t triangle_count = mesh.triangle_count();
    if (triangle_count == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (triangle_count > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
        return make_unexpected(Error{CoreError::Unsupported, 1});
    }
    if (options.float_precision < 1 || options.float_precision > 9) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    const std::size_t vertex_count = mesh.vertex_count();
    const ::camlidar::geometry::MeshVertex* vertices = mesh.vertices();
    for (std::size_t i = 0; i < vertex_count; ++i) {
        for (int c = 0; c < 3; ++c) {
            if (!std::isfinite(vertices[i].position[c]) ||
                !std::isfinite(vertices[i].normal[c])) {
                return make_unexpected(Error{CoreError::InvalidArgument, 3});
            }
        }
    }
    // Index bounds: STL writers iterate indices directly; out-of-range
    // indices would be memory-unsafe, so validate up front.
    const ::camlidar::geometry::Mesh::Index* indices = mesh.indices();
    for (std::size_t i = 0; i < triangle_count * 3; ++i) {
        if (static_cast<std::size_t>(indices[i]) >= vertex_count) {
            return make_unexpected(Error{CoreError::InvalidArgument, 4});
        }
    }
    return {};
}

Result<void, Error> write_binary(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                 const ExportOptions& options) {
    auto valid = validate(mesh, options);
    if (!valid) {
        return valid;
    }

    const std::size_t triangle_count = mesh.triangle_count();
    const std::size_t total = kBinaryHeaderBytes + kBinaryCountBytes +
                              triangle_count * kTriangleBytes;
    std::vector<std::uint8_t> out(total, 0);

    // Header: 80 bytes, must not start with "solid" (binary heuristic).
    static const char kHeader[] = "camlidar deterministic binary stl";
    constexpr std::size_t kHeaderLen = sizeof(kHeader) - 1;
    std::memcpy(out.data(), kHeader, kHeaderLen);

    const std::uint32_t count32 = static_cast<std::uint32_t>(triangle_count);
    for (int i = 0; i < 4; ++i) {
        out[kBinaryHeaderBytes + static_cast<std::size_t>(i)] =
            static_cast<std::uint8_t>((count32 >> (8 * i)) & 0xFFu);
    }

    const ::camlidar::geometry::MeshVertex* vertices = mesh.vertices();
    const ::camlidar::geometry::Mesh::Index* indices = mesh.indices();
    std::size_t cursor = kBinaryHeaderBytes + kBinaryCountBytes;
    for (std::size_t t = 0; t < triangle_count; ++t) {
        const auto& a = vertices[indices[t * 3 + 0]];
        const auto& b = vertices[indices[t * 3 + 1]];
        const auto& c = vertices[indices[t * 3 + 2]];

        float normal[3];
        facet_normal(a, b, c, normal);
        put_f32le(&out[cursor], normal[0]);
        put_f32le(&out[cursor + 4], normal[1]);
        put_f32le(&out[cursor + 8], normal[2]);
        cursor += 12;

        const ::camlidar::geometry::MeshVertex* corners[3] = {&a, &b, &c};
        for (const auto* v : corners) {
            put_f32le(&out[cursor], v->position.x());
            put_f32le(&out[cursor + 4], v->position.y());
            put_f32le(&out[cursor + 8], v->position.z());
            cursor += 12;
        }
        // Attribute byte count stays zero.
        cursor += 2;
    }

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

Result<void, Error> write_ascii(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                const ExportOptions& options) {
    auto valid = validate(mesh, options);
    if (!valid) {
        return valid;
    }

    const std::size_t triangle_count = mesh.triangle_count();
    const int precision = options.float_precision;
    std::string out;
    // ~4 floats per corner line + overhead; rough pre-size.
    out.reserve(256 + triangle_count * 320);

    out += "solid camlidar\n";
    const ::camlidar::geometry::MeshVertex* vertices = mesh.vertices();
    const ::camlidar::geometry::Mesh::Index* indices = mesh.indices();
    for (std::size_t t = 0; t < triangle_count; ++t) {
        const auto& a = vertices[indices[t * 3 + 0]];
        const auto& b = vertices[indices[t * 3 + 1]];
        const auto& c = vertices[indices[t * 3 + 2]];
        float normal[3];
        facet_normal(a, b, c, normal);
        out += "  facet normal ";
        append_float(out, normal[0], precision);
        out += ' ';
        append_float(out, normal[1], precision);
        out += ' ';
        append_float(out, normal[2], precision);
        out += '\n';
        out += "    outer loop\n";
        for (const auto* v : {&a, &b, &c}) {
            out += "      vertex ";
            append_vec(out, v->position, precision);
            out += '\n';
        }
        out += "    endloop\n";
        out += "  endfacet\n";
    }
    out += "endsolid camlidar\n";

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

Result<void, Error> StlWriter::write(const ::camlidar::geometry::Mesh& mesh, const char* path,
                                     const ExportOptions& options) {
    if (path == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (const auto gate = detail::check_export_allowed(); !gate.is_ok()) {
        return gate;
    }
    switch (format_) {
        case StlFormat::Binary:
            return write_binary(mesh, path, options);
        case StlFormat::Ascii:
            return write_ascii(mesh, path, options);
    }
    return make_unexpected(Error{CoreError::Unsupported, 2});
}

}  // namespace export_
}  // namespace camlidar
