#pragma once

// Saved model of the app's own model list: mesh with colours, optionally the
// whole scene around it, and how it was made. Lives in app-private storage;
// exchange formats (PLY/OBJ/STL) stay behind the license gate.
//
// Layout, little-endian: "CMDL", u32 version, ModelInfo fields, u32 mesh
// count (1 or 2), per mesh u32 vertices, u32 triangles, u8 has_colors,
// positions 3xf32, colours 3xu8, indices 3xu32; u64 FNV-1a of all before it.
// Normals are not stored, loading recomputes them.

#include <cstdint>
#include <optional>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/Mesh.h"

namespace camlidar {
namespace export_ {

struct ModelInfo {
    bool from_depth = false;  // regular depth scan, not photos
    std::uint32_t photos = 0;
    float voxel_m = 0.0f;
    float completed_share = 0.0f;
};

struct Model {
    ModelInfo info;
    geometry::Mesh mesh;
    std::optional<geometry::Mesh> scene;
};

// Writes next to the target first and renames, so a crash or a full disk
// never leaves a half-written model under `path`.
[[nodiscard]] Result<void, Error> save_model(const char* path, const ModelInfo& info,
                                             const geometry::Mesh& mesh,
                                             const geometry::Mesh* scene);

// InvalidArgument for anything that is not an intact model file.
[[nodiscard]] Result<Model, Error> load_model(const char* path);

}  // namespace export_
}  // namespace camlidar
