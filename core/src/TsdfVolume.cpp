#include "camlidar/capture/TsdfVolume.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camlidar {
namespace capture {

namespace {

// Unobserved voxels carry a quiet-NaN sdf (deterministic bit pattern on all
// three platforms via std::numeric_limits<float>::quiet_NaN()).
constexpr float kUnobservedSdf = std::numeric_limits<float>::quiet_NaN();

// Voxel size sanity bounds (meters): 2 mm .. 64 mm.
constexpr double kMinVoxelSize = 0.002;
constexpr double kMaxVoxelSize = 0.064;

// 21-bit unsigned bias per axis in pack_block_key.
constexpr std::int64_t kBlockBias = 1 << 20;

// Voxel-coordinate guard: |coord| below this keeps edge vertices (voxel + 1)
// inside the 20-bit signed range SurfaceExtractor uses for edge keys.
constexpr std::int64_t kVoxelLimit = (1 << 19) - 2;

// Weight of one free-space observation. A quarter of a full surface hit: a
// single bad far reading cannot erase a surface, several views looking
// through a floating sheet can.
constexpr std::uint32_t kCarveWeight = 64;

}  // namespace

TsdfVolume::TsdfVolume(TsdfConfig config) noexcept : config_(config) {
    double voxel = static_cast<double>(config.voxel_size);
    if (!(voxel >= kMinVoxelSize) || voxel > kMaxVoxelSize) {
        voxel = 0.008;
    }
    double mu = static_cast<double>(config.truncation_distance);
    if (!(mu > 0.0)) {
        mu = 4.0 * voxel;
    }
    voxel_size_ = voxel;
    truncation_ = mu;
    inv_voxel_size_ = 1.0 / voxel_size_;
}

std::uint64_t TsdfVolume::pack_block_key(std::int32_t bx, std::int32_t by,
                                         std::int32_t bz) noexcept {
    // 21 bits per axis, bias-adjusted to unsigned: x in the low bits so the
    // unsigned key order equals lexicographic (x, y, z) order.
    const std::uint64_t ux = static_cast<std::uint64_t>(
        static_cast<std::uint32_t>(bx + kBlockBias));
    const std::uint64_t uy = static_cast<std::uint64_t>(
        static_cast<std::uint32_t>(by + kBlockBias));
    const std::uint64_t uz = static_cast<std::uint64_t>(
        static_cast<std::uint32_t>(bz + kBlockBias));
    return (uz << 42) | (uy << 21) | ux;
}

std::array<std::int32_t, 3> TsdfVolume::unpack_block_key(std::uint64_t key) noexcept {
    const std::int32_t x = static_cast<std::int32_t>(
                               static_cast<std::uint32_t>(key & 0x1FFFFFull)) -
                           static_cast<std::int32_t>(kBlockBias);
    const std::int32_t y = static_cast<std::int32_t>(
        static_cast<std::uint32_t>((key >> 21) & 0x1FFFFFull)) -
        static_cast<std::int32_t>(kBlockBias);
    const std::int32_t z = static_cast<std::int32_t>(
                               static_cast<std::uint32_t>((key >> 42) & 0x1FFFFFull)) -
                           static_cast<std::int32_t>(kBlockBias);
    return {x, y, z};
}

std::size_t TsdfVolume::observed_voxels() const noexcept {
    std::size_t count = 0;
    for (const Block& block : blocks_) {
        for (const std::uint16_t w : block.weight) {
            count += w != 0 ? 1 : 0;
        }
    }
    return count;
}

std::vector<std::uint64_t> TsdfVolume::sorted_block_keys() const noexcept {
    std::vector<std::uint64_t> keys;
    keys.reserve(blocks_.size());
    for (const auto& entry : block_index_) {
        keys.push_back(entry.first);
    }
    std::sort(keys.begin(), keys.end());
    return keys;
}

const float* TsdfVolume::block_sdf(std::uint64_t key) const noexcept {
    const auto it = block_index_.find(key);
    return it != block_index_.end() ? blocks_[it->second].sdf.data() : nullptr;
}

const std::uint16_t* TsdfVolume::block_weight(std::uint64_t key) const noexcept {
    const auto it = block_index_.find(key);
    return it != block_index_.end() ? blocks_[it->second].weight.data() : nullptr;
}

const std::uint16_t* TsdfVolume::block_obs(std::uint64_t key) const noexcept {
    const auto it = block_index_.find(key);
    return it != block_index_.end() ? blocks_[it->second].obs.data() : nullptr;
}

Result<void, Error> TsdfVolume::set_voxel(std::int32_t gx, std::int32_t gy,
                                          std::int32_t gz, float sdf,
                                          std::uint16_t weight) noexcept {
    const std::int32_t bx = gx >> 4;
    const std::int32_t by = gy >> 4;
    const std::int32_t bz = gz >> 4;
    const std::uint64_t key = pack_block_key(bx, by, bz);
    auto it = block_index_.find(key);
    if (it == block_index_.end()) {
        if (blocks_.size() >= kMaxBlocks) {
            return make_unexpected(Error{CoreError::OutOfMemory, 0});
        }
        blocks_.emplace_back();
        Block& fresh = blocks_.back();
        fresh.sdf.fill(kUnobservedSdf);
        fresh.weight.fill(0);
        fresh.obs.fill(0);
        it = block_index_.emplace(key, blocks_.size() - 1).first;
    }
    Block& block = blocks_[it->second];
    const std::size_t idx = (static_cast<std::size_t>(gz & 15) << 8) |
                            (static_cast<std::size_t>(gy & 15) << 4) |
                            static_cast<std::size_t>(gx & 15);
    block.sdf[idx] = sdf;
    block.weight[idx] = weight;
    if (weight != 0) {
        block.obs[idx] = 1;
    } else if (block.obs[idx] != 0) {
        block.obs[idx] = 0;
    }
    return {};
}

Result<void, Error> TsdfVolume::set_voxel_serialized(std::uint64_t key,
                                                     std::uint32_t in_block, float sdf,
                                                     std::uint16_t weight,
                                                     std::uint16_t obs) noexcept {
    const std::array<std::int32_t, 3> origin = unpack_block_key(key);
    const std::uint64_t check = pack_block_key(origin[0], origin[1], origin[2]);
    if (check != key || in_block >= kBlockVoxels) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    auto it = block_index_.find(key);
    if (it == block_index_.end()) {
        if (blocks_.size() >= kMaxBlocks) {
            return make_unexpected(Error{CoreError::OutOfMemory, 0});
        }
        blocks_.emplace_back();
        Block& fresh = blocks_.back();
        fresh.sdf.fill(kUnobservedSdf);
        fresh.weight.fill(0);
        fresh.obs.fill(0);
        it = block_index_.emplace(key, blocks_.size() - 1).first;
    }
    Block& block = blocks_[it->second];
    block.sdf[in_block] = sdf;
    block.weight[in_block] = weight;
    block.obs[in_block] = weight != 0 ? obs : 0;
    return {};
}

Result<void, Error> TsdfVolume::integrate(const float* depth_meters,
                                          std::size_t size_pixels,
                                          const geometry::DepthFrameHeader& header,
                                          const VolumeClip& clip,
                                          const std::uint8_t* object_mask) noexcept {
    const std::size_t expected =
        static_cast<std::size_t>(header.width) * header.height;
    if (depth_meters == nullptr || size_pixels != expected ||
        header.width == 0 || header.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (!(header.intrinsics.fx > 0.0) || !(header.intrinsics.fy > 0.0)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }

    // Sensor hole filling (one neighbor ring): a hole pixel (non-finite or
    // zero) inherits the mean depth of its valid 8-neighbors. This heals the
    // small dropouts ARCore raw depth leaves mid-surface - without it the
    // mask flood fragments around every hole and the volume grows a
    // lattice of holes ("camouflage net" meshes). Holes on a depth step stay
    // holes: the mean of two surfaces is a point in mid-air, and the ray band
    // around it would integrate as a phantom sheet between them.
    bool has_holes = false;
    for (std::size_t i = 0; i < size_pixels; ++i) {
        const float d = depth_meters[i];
        if (!std::isfinite(d) || d <= 0.0f) {
            has_holes = true;
            break;
        }
    }
    std::vector<float> filled;
    const float* d_src = depth_meters;
    if (has_holes) {
        filled.assign(depth_meters, depth_meters + size_pixels);
        const std::uint32_t w = header.width;
        for (std::uint32_t y = 0; y < header.height; ++y) {
            for (std::uint32_t x = 0; x < w; ++x) {
                const std::size_t i = static_cast<std::size_t>(y) * w + x;
                const float d = depth_meters[i];
                if (std::isfinite(d) && d > 0.0f) {
                    continue;
                }
                double sum = 0.0;
                float lo = std::numeric_limits<float>::infinity();
                float hi = 0.0f;
                std::uint32_t count = 0;
                for (std::int32_t oy = -1; oy <= 1; ++oy) {
                    const std::int64_t ny = static_cast<std::int64_t>(y) + oy;
                    if (ny < 0 || ny >= static_cast<std::int64_t>(header.height)) {
                        continue;
                    }
                    for (std::int32_t ox = -1; ox <= 1; ++ox) {
                        const std::int64_t nx = static_cast<std::int64_t>(x) + ox;
                        if (nx < 0 || nx >= static_cast<std::int64_t>(w)) {
                            continue;
                        }
                        const float dn = depth_meters[static_cast<std::size_t>(ny) * w +
                                                       static_cast<std::size_t>(nx)];
                        if (std::isfinite(dn) && dn > 0.0f) {
                            sum += static_cast<double>(dn);
                            lo = std::min(lo, dn);
                            hi = std::max(hi, dn);
                            ++count;
                        }
                    }
                }
                if (count != 0 &&
                    static_cast<double>(hi) - static_cast<double>(lo) <= truncation_) {
                    filled[i] = static_cast<float>(sum / static_cast<double>(count));
                }
            }
        }
        d_src = filled.data();
    }

    const double voxel = voxel_size_;
    const double mu = truncation_;
    const Eigen::Matrix4d world_from_camera = header.camera_pose.matrix();
    const Eigen::Matrix3d rot = world_from_camera.block<3, 3>(0, 0);
    const Eigen::Vector3d trans = world_from_camera.block<3, 1>(0, 3);
    // Camera center in world space (the ray origin for the depth lookup).
    const Eigen::Matrix4d camera_from_world = world_from_camera.inverse();

    // World-space bounding box of the truncation band: unproject every valid
    // pixel at d - mu and d + mu, grow the box, expand by half a voxel, then
    // visit only voxels inside. Bounded work: box volume / voxel^3.
    Eigen::Vector3d box_min(std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::infinity());
    Eigen::Vector3d box_max(-box_min.x(), -box_min.y(), -box_min.z());
    bool any_valid = false;
    for (std::size_t i = 0; i < expected; ++i) {
        const float d = d_src[i];
        if (!std::isfinite(d)) {
            continue;
        }
        const std::size_t y = i / header.width;
        const std::size_t x = i - y * header.width;
        for (const double dd : {static_cast<double>(d) - mu,
                                static_cast<double>(d) + mu}) {
            const double dz = dd > 0.0 ? dd : 1e-6;
            const Eigen::Vector3d cam((static_cast<double>(x) - header.intrinsics.cx) * dz /
                                          header.intrinsics.fx,
                                      (static_cast<double>(y) - header.intrinsics.cy) * dz /
                                          header.intrinsics.fy,
                                      dz);
            const Eigen::Vector3d world = rot * cam + trans;
            box_min = box_min.cwiseMin(world);
            box_max = box_max.cwiseMax(world);
        }
        any_valid = true;
    }
    if (!any_valid) {
        return {};
    }
    box_min -= Eigen::Vector3d(voxel, voxel, voxel);
    box_max += Eigen::Vector3d(voxel, voxel, voxel);

    // Clip the box against the volume sphere (the clip prunes voxels, not
    // just the mesh: the surface outside the sphere never integrates).
    if (clip.enabled) {
        // Conservative rejection: keep voxels within radius + voxel of the
        // sphere center.
        const double r = clip.radius + voxel;
        const Eigen::Vector3d center(clip.center[0], clip.center[1], clip.center[2]);
        const Eigen::Vector3d lo = ((box_min - center).array() > -r).select(box_min,
                                                                           center.array() - r);
        const Eigen::Vector3d hi = ((box_max - center).array() < r).select(box_max,
                                                                           center.array() + r);
        if ((lo.array() > hi.array()).any()) {
            return {};  // box completely outside the sphere
        }
        box_min = (box_min.array() < (center.array() - r)).select(center.array() - r,
                                                                  box_min.array());
        box_max = (box_max.array() > (center.array() + r)).select(center.array() + r,
                                                                  box_max.array());
    }

    const std::int32_t gx0 = static_cast<std::int32_t>(std::floor(box_min.x() / voxel));
    const std::int32_t gy0 = static_cast<std::int32_t>(std::floor(box_min.y() / voxel));
    const std::int32_t gz0 = static_cast<std::int32_t>(std::floor(box_min.z() / voxel));
    const std::int32_t gx1 = static_cast<std::int32_t>(std::floor(box_max.x() / voxel));
    const std::int32_t gy1 = static_cast<std::int32_t>(std::floor(box_max.y() / voxel));
    const std::int32_t gz1 = static_cast<std::int32_t>(std::floor(box_max.z() / voxel));
    if (gx0 < -kVoxelLimit || gy0 < -kVoxelLimit || gz0 < -kVoxelLimit ||
        gx1 > kVoxelLimit || gy1 > kVoxelLimit || gz1 > kVoxelLimit) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }

    for (std::int32_t gz = gz0; gz <= gz1; ++gz) {
        for (std::int32_t gy = gy0; gy <= gy1; ++gy) {
            for (std::int32_t gx = gx0; gx <= gx1; ++gx) {
                // Voxel center in world space.
                const double wx = (static_cast<double>(gx) + 0.5) * voxel;
                const double wy = (static_cast<double>(gy) + 0.5) * voxel;
                const double wz = (static_cast<double>(gz) + 0.5) * voxel;
                // Sphere clip (voxel center).
                if (clip.enabled) {
                    const double dx = wx - clip.center[0];
                    const double dy = wy - clip.center[1];
                    const double dz = wz - clip.center[2];
                    if (dx * dx + dy * dy + dz * dz > clip.radius * clip.radius) {
                        continue;
                    }
                }
                // Project the voxel center into the camera.
                const Eigen::Vector4d cam_h = camera_from_world *
                                              Eigen::Vector4d(wx, wy, wz, 1.0);
                const double cz = cam_h.z();
                if (!(cz > 0.0)) {
                    continue;  // behind the camera
                }
                const double u = cam_h.x() / cz * header.intrinsics.fx +
                                 header.intrinsics.cx;
                const double v = cam_h.y() / cz * header.intrinsics.fy +
                                 header.intrinsics.cy;
                const auto px = static_cast<std::int64_t>(std::floor(u));
                const auto py = static_cast<std::int64_t>(std::floor(v));
                if (px < 0 || py < 0 || px >= static_cast<std::int64_t>(header.width) ||
                    py >= static_cast<std::int64_t>(header.height)) {
                    continue;
                }
                // Object mask gate (per-pixel, same depth grid): voxels
                // projecting into a cleared pixel do not integrate, so the
                // volume grows only around the masked object.
                if (object_mask != nullptr &&
                    object_mask[static_cast<std::size_t>(py) * header.width +
                                static_cast<std::size_t>(px)] == 0) {
                    continue;
                }
                const float d = d_src[static_cast<std::size_t>(py) *
                                         header.width +
                                     static_cast<std::size_t>(px)];
                if (!std::isfinite(d) || d <= 0.0f) {
                    continue;
                }
                // SDF of the voxel center against the measured surface along
                // the camera ray: camera-space z distance (pinhole depth).
                const double sdf_raw = cz - static_cast<double>(d);
                if (sdf_raw < -mu) {
                    // Free space: the camera sees past this voxel. Voxels an
                    // earlier frame marked as surface (depth outlier, pose
                    // drift) are pulled back to "empty"; nothing is allocated
                    // and the observation count stays untouched. Only real
                    // measurements carve, never hole-filled pixels.
                    const float measured =
                        depth_meters[static_cast<std::size_t>(py) * header.width +
                                     static_cast<std::size_t>(px)];
                    if (!std::isfinite(measured) || measured <= 0.0f) {
                        continue;
                    }
                    const auto found =
                        block_index_.find(pack_block_key(gx >> 4, gy >> 4, gz >> 4));
                    if (found == block_index_.end()) {
                        continue;
                    }
                    Block& block = blocks_[found->second];
                    const std::size_t vi = (static_cast<std::size_t>(gz & 15) << 8) |
                                           (static_cast<std::size_t>(gy & 15) << 4) |
                                           static_cast<std::size_t>(gx & 15);
                    const std::uint32_t w_prev = block.weight[vi];
                    if (w_prev == 0) {
                        continue;
                    }
                    const std::uint32_t w_sum = w_prev + kCarveWeight;
                    block.sdf[vi] = static_cast<float>(
                        (static_cast<double>(block.sdf[vi]) * static_cast<double>(w_prev) -
                         mu * static_cast<double>(kCarveWeight)) /
                        static_cast<double>(w_sum));
                    block.weight[vi] = w_sum > kMaxWeight
                                           ? kMaxWeight
                                           : static_cast<std::uint16_t>(w_sum);
                    continue;
                }
                if (sdf_raw > mu) {
                    continue;
                }
                // Linear weight: 1 at the surface, 0 at the band edge.
                double w_lin = 1.0 - std::fabs(sdf_raw) / mu;
                if (w_lin < 0.02) {
                    w_lin = 0.02;
                }
                const auto w_new =
                    static_cast<std::uint32_t>(w_lin * 255.0 + 0.5);
                if (w_new == 0) {
                    continue;
                }

                const std::size_t idx = (static_cast<std::size_t>(gz & 15) << 8) |
                                        (static_cast<std::size_t>(gy & 15) << 4) |
                                        static_cast<std::size_t>(gx & 15);
                const std::uint64_t key = pack_block_key(gx >> 4, gy >> 4, gz >> 4);
                auto it = block_index_.find(key);
                if (it == block_index_.end()) {
                    if (blocks_.size() >= kMaxBlocks) {
                        return make_unexpected(Error{CoreError::OutOfMemory, 0});
                    }
                    blocks_.emplace_back();
                    Block& fresh = blocks_.back();
                    fresh.sdf.fill(kUnobservedSdf);
                    fresh.weight.fill(0);
                    fresh.obs.fill(0);
                    it = block_index_.emplace(key, blocks_.size() - 1).first;
                }
                float& sdf_v = blocks_[it->second].sdf[idx];
                std::uint16_t& w_v = blocks_[it->second].weight[idx];
                std::uint16_t& obs_v = blocks_[it->second].obs[idx];
                // Observation count first: this ray DID see the voxel this
                // frame, independent of what the blend below does with the
                // confidence weight.
                if (obs_v != TsdfVolume::kMaxObs) {
                    ++obs_v;
                }
                const std::uint32_t w_old = w_v;
                if (w_old == 0) {
                    sdf_v = static_cast<float>(sdf_raw);
                    w_v = static_cast<std::uint16_t>(w_new);
                    continue;
                }
                const std::uint32_t w_total = w_old + w_new;
                const double blended =
                    (static_cast<double>(sdf_v) * static_cast<double>(w_old) +
                     sdf_raw * static_cast<double>(w_new)) /
                    static_cast<double>(w_total);
                sdf_v = static_cast<float>(blended);
                w_v = w_total > kMaxWeight ? kMaxWeight
                                           : static_cast<std::uint16_t>(w_total);
            }
        }
    }
    return {};
}

}  // namespace capture
}  // namespace camlidar
