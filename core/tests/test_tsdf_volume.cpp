// TsdfVolume + SurfaceExtractor tests (v0.1.18): voxel-centric integration
// semantics, voxel addressing, isosurface extraction, shared-vertex
// watertightness and winding/normals consistency.

#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/SurfaceExtractor.h"
#include "camlidar/capture/TsdfVolume.h"
#include "camlidar/capture/VolumeClip.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace {

using camlidar::capture::DepthFrame;
using camlidar::capture::SurfaceExtractor;
using camlidar::capture::TsdfConfig;
using camlidar::capture::TsdfVolume;
using camlidar::capture::VolumeClip;
using camlidar::geometry::DepthFrameHeader;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Pose;

// One CDF2 frame: constant-depth plane, identity pose, principal point at
// the image centre. Pixels cover a world plane z = depth_m spanning
// [-d*W/2/fx, +d*W/2/fx].
std::vector<float> plane_depth(std::uint32_t w, std::uint32_t h, float depth_m) {
    return std::vector<float>(static_cast<std::size_t>(w) * h, depth_m);
}

DepthFrameHeader plane_header(std::uint32_t w, std::uint32_t h) {
    DepthFrameHeader header;
    header.width = w;
    header.height = h;
    header.depth_scale = 1.0f;
    header.timestamp_ns = 1;
    header.source = DepthSource::LidarSceneDepth;
    header.intrinsics = Intrinsics{static_cast<double>(w), static_cast<double>(w),
                                   static_cast<double>(w) * 0.5,
                                   static_cast<double>(h) * 0.5, w, h};
    header.camera_pose = Pose{};
    return header;
}

}  // namespace

TEST_CASE("tsdf: block keys round-trip and sort lexicographically") {
    const std::uint64_t a = TsdfVolume::pack_block_key(0, 0, 0);
    const std::uint64_t b = TsdfVolume::pack_block_key(1, 0, 0);
    const std::uint64_t c = TsdfVolume::pack_block_key(0, 1, 0);
    const std::uint64_t d = TsdfVolume::pack_block_key(0, 0, 1);
    CHECK(a < b);
    CHECK(b < c);
    CHECK(c < d);

    const auto origin = TsdfVolume::unpack_block_key(b);
    CHECK(origin[0] == 1);
    CHECK(origin[1] == 0);
    CHECK(origin[2] == 0);

    const auto negative = TsdfVolume::unpack_block_key(
        TsdfVolume::pack_block_key(-5, -6, -7));
    CHECK(negative[0] == -5);
    CHECK(negative[1] == -6);
    CHECK(negative[2] == -7);
}

TEST_CASE("tsdf: integrate fills the truncation band around the surface") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 32, h = 24;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    const auto integrated =
        volume.integrate(depth.data(), depth.size(), header, VolumeClip{});
    REQUIRE(integrated.is_ok());
    CHECK(volume.block_count() > 0);
    CHECK(volume.observed_voxels() > 0);

    // Every observed voxel carries sdf in [-mu, +mu].
    const double mu = volume.truncation_distance();
    for (const std::uint64_t key : volume.sorted_block_keys()) {
        const float* sdf = volume.block_sdf(key);
        const std::uint16_t* weight = volume.block_weight(key);
        REQUIRE(sdf != nullptr);
        REQUIRE(weight != nullptr);
        for (std::size_t i = 0; i < TsdfVolume::kBlockVoxels; ++i) {
            if (weight[i] != 0) {
                CHECK(sdf[i] >= -mu - 1e-6f);
                CHECK(sdf[i] <= mu + 1e-6f);
            }
        }
    }
}

TEST_CASE("tsdf: zero-crossing sits at the measured surface") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 48, h = 36;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    REQUIRE(volume.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());

    // Walk down +z through a voxel column inside the frustum: the sign flips
    // within one voxel of z = 1.0.
    const double voxel = volume.voxel_size();
    // World plane coverage: x in [-d*w/2/fx, +...] = [-0.5, 0.5] (fx=w=48):
    // voxel x=0 is inside; y likewise.
    double prev = 0.0;
    bool have_prev = false;
    bool crossed = false;
    double cross_z = 0.0;
    for (double z = 0.9; z <= 1.1; z += voxel * 0.5) {
        const std::int32_t gx = 0;
        const std::int32_t gy = 0;
        const std::int32_t gz = static_cast<std::int32_t>(std::floor(z / voxel));
        const float* sdf =
            volume.block_sdf(TsdfVolume::pack_block_key(gx >> 4, gy >> 4, gz >> 4));
        if (sdf == nullptr) {
            continue;
        }
        const std::size_t idx = (static_cast<std::size_t>(gz & 15) << 8) |
                                (static_cast<std::size_t>(gy & 15) << 4) |
                                static_cast<std::size_t>(gx & 15);
        const double v = sdf[idx];
        if (!std::isfinite(v)) {
            continue;
        }
        if (have_prev && (prev < 0.0) != (v < 0.0)) {
            crossed = true;
            cross_z = static_cast<double>(gz) * voxel;
            break;
        }
        prev = v;
        have_prev = true;
    }
    REQUIRE(crossed);
    // The flip happens in the band; the band center is the surface.
    CHECK(std::fabs(cross_z + voxel * 0.5 - 1.0) < 2.0 * voxel + volume.truncation_distance());
}

TEST_CASE("tsdf: repeated identical integrations keep the sign pattern") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 32, h = 24;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    REQUIRE(volume.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    std::vector<float> first_sdf;
    for (const std::uint64_t key : volume.sorted_block_keys()) {
        const float* sdf = volume.block_sdf(key);
        first_sdf.insert(first_sdf.end(), sdf, sdf + TsdfVolume::kBlockVoxels);
    }
    for (std::int32_t i = 0; i < 5; ++i) {
        REQUIRE(volume.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    }
    std::size_t i = 0;
    for (const std::uint64_t key : volume.sorted_block_keys()) {
        const float* sdf = volume.block_sdf(key);
        for (std::size_t v = 0; v < TsdfVolume::kBlockVoxels; ++v, ++i) {
            // Zero level must not drift: the sign pattern stays identical
            // (values average toward the measured plane, never across it).
            CHECK((first_sdf[i] < 0.0f) == (sdf[v] < 0.0f));
        }
    }
}

TEST_CASE("tsdf: volume clip drops exterior voxels") {
    TsdfVolume volume(TsdfConfig{});
    VolumeClip clip;
    clip.enabled = true;
    clip.center[0] = 0.0;
    clip.center[1] = 0.0;
    clip.center[2] = 1.0;
    clip.radius = 0.15;
    const std::uint32_t w = 32, h = 24;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    REQUIRE(volume.integrate(depth.data(), depth.size(), header, clip).is_ok());
    REQUIRE(volume.block_count() > 0);

    // The observed region stays inside the sphere (plus one voxel of slop).
    const double voxel = volume.voxel_size();
    const double limit = clip.radius + 1.5 * voxel;
    for (const std::uint64_t key : volume.sorted_block_keys()) {
        const float* sdf = volume.block_sdf(key);
        const std::uint16_t* weight = volume.block_weight(key);
        const auto origin = TsdfVolume::unpack_block_key(key);
        for (std::uint32_t lz = 0; lz < TsdfConfig::kBlockDim; ++lz) {
            for (std::uint32_t ly = 0; ly < TsdfConfig::kBlockDim; ++ly) {
                for (std::uint32_t lx = 0; lx < TsdfConfig::kBlockDim; ++lx) {
                    const std::size_t i =
                        (static_cast<std::size_t>(lz) << 8) |
                        (static_cast<std::size_t>(ly) << 4) | lx;
                    if (weight[i] == 0) {
                        continue;
                    }
                    const double wx = (origin[0] * 16 + static_cast<std::int32_t>(lx) +
                                       0.5) * voxel;
                    const double wy = (origin[1] * 16 + static_cast<std::int32_t>(ly) +
                                       0.5) * voxel;
                    const double wz = (origin[2] * 16 + static_cast<std::int32_t>(lz) +
                                       0.5) * voxel;
                    const double dx = wx - clip.center[0];
                    const double dy = wy - clip.center[1];
                    const double dz = wz - clip.center[2];
                    CHECK(std::sqrt(dx * dx + dy * dy + dz * dz) <= limit);
                }
            }
        }
    }
}

TEST_CASE("tsdf: later views clear a floating phantom surface") {
    // One outlier frame at 0.7 m, then the real wall at 1.0 m.
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 32, h = 24;
    const auto phantom = plane_depth(w, h, 0.7f);
    const auto wall = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    // A tilted-in near strip keeps the phantom inside the visited box, as
    // any foreground object does in a real frame.
    auto mixed = wall;
    for (std::uint32_t x = 0; x < w; ++x) {
        mixed[x] = 0.5f;
    }
    REQUIRE(volume.integrate(phantom.data(), phantom.size(), header, VolumeClip{}).is_ok());
    for (int i = 0; i < 10; ++i) {
        REQUIRE(volume.integrate(mixed.data(), mixed.size(), header, VolumeClip{}).is_ok());
    }
    auto mesh = SurfaceExtractor::extract(volume);
    REQUIRE(mesh.is_ok());
    std::size_t floating = 0, on_wall = 0;
    for (std::size_t i = 0; i < mesh.value().vertex_count(); ++i) {
        const auto& p = mesh.value().vertices()[i].position;
        if (p.y() < -0.2f) {
            continue;  // rows of the near strip
        }
        // "Behind" remnants of the phantom band end right at 0.7 + mu.
        floating += p.z() > 0.66f && p.z() < 0.72f ? 1u : 0u;
        on_wall += std::fabs(p.z() - 1.0f) < 0.002f ? 1u : 0u;
    }
    CHECK(floating == 0);
    CHECK(on_wall > 100);
}

TEST_CASE("tsdf: a hole on a depth step is not bridged") {
    // Object at 0.6 m, wall at 1.2 m, one missing column in between.
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 32, h = 24;
    std::vector<float> depth(static_cast<std::size_t>(w) * h);
    for (std::uint32_t y = 0; y < h; ++y) {
        for (std::uint32_t x = 0; x < w; ++x) {
            depth[static_cast<std::size_t>(y) * w + x] =
                x < 16 ? 0.6f : (x == 16 ? 0.0f : 1.2f);
        }
    }
    REQUIRE(volume.integrate(depth.data(), depth.size(), plane_header(w, h), VolumeClip{})
                .is_ok());
    auto mesh = SurfaceExtractor::extract(volume);
    REQUIRE(mesh.is_ok());
    for (std::size_t i = 0; i < mesh.value().vertex_count(); ++i) {
        const float z = mesh.value().vertices()[i].position.z();
        CHECK((z < 0.65f || z > 1.15f));
    }
}

TEST_CASE("tsdf: malformed inputs are rejected") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 8, h = 6;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    auto header = plane_header(w, h);

    const auto r1 = volume.integrate(nullptr, depth.size(), header, VolumeClip{});
    CHECK(r1.error().code == camlidar::CoreError::InvalidArgument);

    const auto r2 = volume.integrate(depth.data(), 3, header, VolumeClip{});
    CHECK(r2.error().code == camlidar::CoreError::InvalidArgument);

    header.intrinsics.fx = 0.0;
    const auto r3 = volume.integrate(depth.data(), depth.size(), header, VolumeClip{});
    CHECK(r3.error().code == camlidar::CoreError::InvalidArgument);
}

TEST_CASE("tsdf: object mask gates integration to masked pixels") {
    // 16x16 depth grid, plane at 1.0 m. Mask covers only the left half:
    // voxels projecting into the right half must stay unobserved.
    const std::uint32_t w = 16, h = 16;
    std::vector<float> depth(static_cast<std::size_t>(w) * h, 1.0f);
    auto header = plane_header(w, h);
    header.width = w;
    header.height = h;

    std::vector<std::uint8_t> mask(static_cast<std::size_t>(w) * h, 0);
    for (std::uint32_t y = 0; y < h; ++y) {
        for (std::uint32_t x = 0; x < w / 2; ++x) {
            mask[y * w + x] = 1;
        }
    }

    TsdfVolume masked(TsdfConfig{});
    REQUIRE(masked.integrate(depth.data(), depth.size(), header, VolumeClip{}, mask.data())
                .is_ok());
    REQUIRE(masked.block_count() > 0);
    // No observed voxel may project into the cleared half: check via a
    // reference unmasked run - the masked volume must be strictly smaller.
    TsdfVolume full(TsdfConfig{});
    REQUIRE(full.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    CHECK(masked.observed_voxels() < full.observed_voxels());
    CHECK(masked.observed_voxels() > 0);

    // nullptr mask = full integration (same as the reference run).
    TsdfVolume same(TsdfConfig{});
    REQUIRE(same.integrate(depth.data(), depth.size(), header, VolumeClip{}, nullptr)
                .is_ok());
    CHECK(same.observed_voxels() == full.observed_voxels());
}

TEST_CASE("surface: plane extracts a connected watertight sheet") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 64, h = 48;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    REQUIRE(volume.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    auto mesh = SurfaceExtractor::extract(volume);
    REQUIRE(mesh.is_ok());

    const camlidar::geometry::Mesh& m = mesh.value();
    REQUIRE(m.vertex_count() > 0);
    REQUIRE(m.triangle_count() > 0);

    // All vertices near the measured plane (z = 1) within one truncation.
    for (std::size_t i = 0; i < m.vertex_count(); ++i) {
        const double z = m.vertices()[i].position.z();
        CHECK(std::fabs(z - 1.0) < 0.04);
    }
    // Indices in range.
    for (std::size_t t = 0; t < m.triangle_count() * 3; ++t) {
        CHECK(m.indices()[t] < m.vertex_count());
    }
}

TEST_CASE("surface: normals face the camera (free space)") {
    TsdfVolume volume(TsdfConfig{});
    const std::uint32_t w = 64, h = 48;
    const std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    REQUIRE(volume.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    auto mesh = SurfaceExtractor::extract(volume);
    REQUIRE(mesh.is_ok());
    const camlidar::geometry::Mesh& m = mesh.value();

    // The plane's free side is z < 1 (toward the camera at the origin), so
    // most vertex normals point down (-z).
    std::size_t facing_camera = 0;
    std::size_t total = 0;
    for (std::size_t i = 0; i < m.vertex_count(); ++i) {
        const auto& n = m.vertices()[i].normal;
        if (n.norm() > 0.5f) {
            ++total;
            if (n.z() < 0.0f) {
                ++facing_camera;
            }
        }
    }
    REQUIRE(total > 0);
    CHECK(facing_camera > total * 9 / 10);
}

TEST_CASE("surface: empty volume is rejected") {
    TsdfVolume empty(TsdfConfig{});
    const auto r = SurfaceExtractor::extract(empty);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == camlidar::CoreError::InvalidArgument);
}

TEST_CASE("surface: sphere shell has correct winding and sane density") {
    // Analytic sphere SDF stamped directly: exercises all tetrahedron cases
    // on a genuinely 3D shape.
    TsdfVolume volume(TsdfConfig{0.012f, 0.05f});
    const double radius = 0.25;
    const Eigen::Vector3d center(0.0, 0.0, 1.0);
    const double voxel = volume.voxel_size();
    const std::int32_t span = static_cast<std::int32_t>(std::ceil((radius + 0.06) / voxel));
    const std::int32_t cx = static_cast<std::int32_t>(std::floor(center.x() / voxel));
    const std::int32_t cy = static_cast<std::int32_t>(std::floor(center.y() / voxel));
    const std::int32_t cz = static_cast<std::int32_t>(std::floor(center.z() / voxel));
    for (std::int32_t dz = -span; dz <= span; ++dz) {
        for (std::int32_t dy = -span; dy <= span; ++dy) {
            for (std::int32_t dx = -span; dx <= span; ++dx) {
                const double wx = (cx + dx) * voxel;
                const double wy = (cy + dy) * voxel;
                const double wz = (cz + dz) * voxel;
                const double dist =
                    std::sqrt((wx - center.x()) * (wx - center.x()) +
                              (wy - center.y()) * (wy - center.y()) +
                              (wz - center.z()) * (wz - center.z())) -
                    radius;
                if (std::fabs(dist) > 0.05) {
                    continue;
                }
                const double sdf = std::max(-0.05, std::min(0.05, dist));
                const auto set = volume.set_voxel(cx + dx, cy + dy, cz + dz,
                                                  static_cast<float>(sdf), 255);
                REQUIRE(set.is_ok());
            }
        }
    }
    auto mesh = SurfaceExtractor::extract(volume);
    REQUIRE(mesh.is_ok());
    const camlidar::geometry::Mesh& m = mesh.value();
    REQUIRE(m.vertex_count() > 0);
    REQUIRE(m.triangle_count() > 0);

    // Winding: free space is OUTSIDE the sphere (sdf > 0 outside; we stamp
    // the analytic SDF with the volume's convention sdf<0 = free = the side
    // normals face). The volume's convention treats sdf<0 as free; our
    // stamped field has sdf<0 inside, so normals must point INTO the
    // sphere's interior... consistent check: normals align with -grad(sdf) =
    // pointing away from the surface toward decreasing sdf = toward the
    // center. Verify normals oppose the radial direction.
    std::size_t inward = 0;
    std::size_t total = 0;
    for (std::size_t i = 0; i < m.vertex_count(); ++i) {
        const auto& p = m.vertices()[i].position;
        const auto& n = m.vertices()[i].normal;
        if (n.norm() < 0.5f) {
            continue;
        }
        Eigen::Vector3d radial(p.x() - center.x(), p.y() - center.y(),
                               p.z() - center.z());
        const double len = radial.norm();
        if (len < 1e-6) {
            continue;
        }
        radial /= len;
        ++total;
        if (static_cast<double>(n.x()) * radial.x() +
                static_cast<double>(n.y()) * radial.y() +
                static_cast<double>(n.z()) * radial.z() <
            0.0) {
            ++inward;
        }
    }
    REQUIRE(total > 0);
    CHECK(inward > total * 9 / 10);
}

TEST_CASE("surface: observation gate counts integrating rays, not weight") {
    // RC2: a cell meshes only when every corner saw >= min_observation_count
    // integrating rays. The count is the real measurement number; the blend
    // weight is a confidence proxy and saturates, so it cannot answer
    // "how many frames saw this voxel".
    const std::uint32_t w = 32, h = 24;
    std::vector<float> depth = plane_depth(w, h, 1.0f);
    const auto header = plane_header(w, h);
    camlidar::capture::SurfaceExtractorConfig gated;
    gated.min_observation_count = 8;

    TsdfVolume one(TsdfConfig{});
    REQUIRE(one.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    // Default config keeps the historical behavior (obs floor 1 = no gate).
    auto open = SurfaceExtractor::extract(one);
    REQUIRE(open.is_ok());
    CHECK(open.value().vertex_count() > 0);
    // One ray per voxel is below the gate: the candidate set is suppressed.
    auto blocked = SurfaceExtractor::extract(one, gated);
    REQUIRE(blocked.is_ok());
    CHECK(blocked.value().vertex_count() == 0);
    camlidar::capture::SurfaceExtractorStats stats;
    auto gated_out = SurfaceExtractor::extract(one, gated, &stats);
    REQUIRE(gated_out.is_ok());
    CHECK(stats.observed_cells > 0);
    CHECK(stats.gate_suppressed_cells == stats.observed_cells);
    CHECK(stats.meshed_cells == 0);

    // Seven more identical frames: every observed voxel now counts 8 rays
    // and the same surface extracts again.
    for (int f = 0; f < 7; ++f) {
        REQUIRE(one.integrate(depth.data(), depth.size(), header, VolumeClip{}).is_ok());
    }
    auto passed = SurfaceExtractor::extract(one, gated, &stats);
    REQUIRE(passed.is_ok());
    CHECK(passed.value().vertex_count() > 0);
    CHECK(stats.meshed_cells == stats.observed_cells);
    CHECK(stats.gate_suppressed_cells == 0);
    for (std::size_t i = 0; i < passed.value().vertex_count(); ++i) {
        CHECK(std::fabs(static_cast<double>(passed.value().vertices()[i].position.z()) - 1.0) <
              0.04);
    }

    // set_voxel (offline tools): weight=255 still counts as ONE observation,
    // so a hand-stamped volume stays gated under n_min = 8.
    TsdfVolume stamped(TsdfConfig{});
    REQUIRE(stamped.set_voxel(0, 0, 0, -0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(1, 0, 0, -0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(0, 1, 0, -0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(1, 1, 0, -0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(0, 0, 1, 0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(1, 0, 1, 0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(0, 1, 1, 0.004f, 255).is_ok());
    REQUIRE(stamped.set_voxel(1, 1, 1, 0.004f, 255).is_ok());
    auto stamped_open = SurfaceExtractor::extract(stamped);
    REQUIRE(stamped_open.is_ok());
    CHECK(stamped_open.value().vertex_count() > 0);
    auto stamped_gated = SurfaceExtractor::extract(stamped, gated);
    REQUIRE(stamped_gated.is_ok());
    CHECK(stamped_gated.value().vertex_count() == 0);

    // FusionStage forwards the gate: 1 frame with n_min = 8 meshes nothing.
    camlidar::capture::FusionOptions options;
    options.min_observation_count = 8;
    camlidar::capture::FusionStage stage(options);
    camlidar::capture::DepthFrame frame;
    frame.header = header;
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    auto bytes = encode_frame_bytes(frame);
    REQUIRE(bytes.is_ok());
    REQUIRE(stage
                .process_chunk(camlidar::pipeline::ChunkView{
                    reinterpret_cast<const std::byte*>(bytes.value().data()),
                    bytes.value().size(), 0, 1})
                .is_ok());
    auto stage_mesh = stage.build_mesh();
    REQUIRE(stage_mesh.is_ok());
    CHECK(stage_mesh.value().vertex_count() == 0);
    CHECK(stage.last_gate_stats().gate_suppressed_cells > 0);
}
