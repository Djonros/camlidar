#include "camlidar/capture/ScanProfile.h"

#include <algorithm>
#include <cmath>

namespace camlidar {
namespace capture {
namespace {

// Auto classification boundaries. Small objects are normally scanned from
// 0.25..0.55 m (ARCore Depth starts around 0.3 m); 1.5 m is the point where
// an 8 mm voxel no longer pays for itself and the clip sphere starts to cut
// normal furniture-sized targets.
constexpr float kAutoSmallMaxM = 0.55f;
constexpr float kAutoLargeMinM = 1.50f;

constexpr float kSmallVoxelM = 0.004f;
constexpr float kMediumVoxelM = 0.008f;
constexpr float kLargeVoxelM = 0.016f;

ScanDistanceRange distance_range_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return ScanDistanceRange{0.25f, 0.55f, 0.35f};
    case ScanObjectSize::Large:
        return ScanDistanceRange{0.60f, 4.00f, 1.50f};
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return ScanDistanceRange{0.30f, 1.50f, 0.70f};
    }
}

float volume_radius_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 0.25f;
    case ScanObjectSize::Large:
        return 1.20f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 0.60f;
    }
}

float min_depth_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 0.20f;
    case ScanObjectSize::Large:
        return 0.30f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 0.25f;
    }
}

float max_depth_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 1.00f;
    case ScanObjectSize::Large:
        return 8.00f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 2.50f;
    }
}

std::uint8_t min_confidence_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 48;
    case ScanObjectSize::Large:
        return 64;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 64;
    }
}

std::uint32_t min_observation_count_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 6;
    case ScanObjectSize::Large:
        return 5;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 8;
    }
}

float flying_pixel_abs_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 0.030f;
    case ScanObjectSize::Large:
        return 0.080f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 0.050f;
    }
}

float flying_pixel_rel_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 0.015f;
    case ScanObjectSize::Large:
        return 0.025f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 0.020f;
    }
}

float max_camera_speed_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 1.0f;
    case ScanObjectSize::Large:
        return 2.5f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 2.0f;
    }
}

float temporal_max_speed_for(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Small:
        return 0.40f;
    case ScanObjectSize::Large:
        return 0.60f;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        return 0.50f;
    }
}

DepthFilterConfig filter_for(ScanObjectSize size) noexcept {
    DepthFilterConfig filter;
    filter.range_gate_enabled = true;
    filter.min_dist = min_depth_for(size);
    filter.max_dist = max_depth_for(size);
    filter.confidence_gate_enabled = true;
    filter.min_confidence = min_confidence_for(size);
    filter.flying_pixel_enabled = true;
    filter.flying_pixel_abs_m = flying_pixel_abs_for(size);
    filter.flying_pixel_rel = flying_pixel_rel_for(size);
    // Temporal median is on for every profile: raw ARCore depth flickers,
    // and the TSDF alone averages only geometry that lands in the same voxel.
    filter.temporal_median_enabled = true;
    filter.temporal_max_speed_mps = temporal_max_speed_for(size);
    filter.frame_gate_enabled = true;
    filter.max_camera_speed_mps = max_camera_speed_for(size);
    return filter;
}

MeshCleanupConfig cleanup_for(ScanObjectSize size) noexcept {
    MeshCleanupConfig cleanup;
    cleanup.components_enabled = true;
    cleanup.center[0] = 0.0;
    cleanup.center[1] = 0.0;
    cleanup.center[2] = 0.0;
    cleanup.outliers_enabled = true;
    cleanup.outlier_neighbors = 16;
    cleanup.fins_enabled = true;
    cleanup.max_aspect_ratio = 20.0;
    cleanup.shells_enabled = true;
    cleanup.holes_enabled = true;
    cleanup.smoothing_enabled = true;
    cleanup.max_dihedral_deg = 60.0;

    switch (size) {
    case ScanObjectSize::Small:
        // A 1 cm^2 island is noise on a figurine but may be a real ear on a
        // 15 cm print; keep small pieces and smooth less aggressively.
        cleanup.min_component_area = 0.0001;
        cleanup.outlier_sigma_factor = 2.5;
        cleanup.min_shell_thickness = 0.0015;
        cleanup.max_hole_boundary_edges = 64;
        cleanup.smoothing_iterations = 2;
        break;
    case ScanObjectSize::Large:
        // Large surfaces arrive with many more triangles; a 20 cm^2 island
        // is still noise, and one smoothing pass keeps the shape from
        // shrinking at 16 mm voxels.
        cleanup.min_component_area = 0.0020;
        cleanup.outlier_sigma_factor = 2.0;
        cleanup.min_shell_thickness = 0.004;
        cleanup.max_hole_boundary_edges = 192;
        cleanup.smoothing_iterations = 1;
        break;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        cleanup.min_component_area = 0.0005;
        cleanup.outlier_sigma_factor = 2.0;
        cleanup.min_shell_thickness = 0.002;
        cleanup.max_hole_boundary_edges = 128;
        cleanup.smoothing_iterations = 2;
        break;
    }
    return cleanup;
}

FusionOptions fusion_for(ScanObjectSize size) noexcept {
    FusionOptions fusion;
    fusion.min_depth = min_depth_for(size);
    fusion.max_depth = max_depth_for(size);
    // Legacy screen-space guard; TSDF integration uses the truncation band.
    fusion.max_depth_step = 0.35f;
    fusion.voxel_size =
        size == ScanObjectSize::Small
            ? kSmallVoxelM
            : (size == ScanObjectSize::Large ? kLargeVoxelM : kMediumVoxelM);
    fusion.min_observation_count = min_observation_count_for(size);
    fusion.cleanup = cleanup_for(size);
    fusion.volume_clip = VolumeClip{};
    fusion.volume_clip.radius = static_cast<double>(volume_radius_for(size));
    return fusion;
}

ObjectMaskConfig mask_for(ScanObjectSize size) noexcept {
    ObjectMaskConfig mask;
    switch (size) {
    case ScanObjectSize::Small:
        // A 6 cm object on a table: a 10 cm range tolerance would swallow the
        // tabletop behind it. The slope is the per-meter reference value
        // ObjectMaskBuilder scales by the seed depth (1.2 cm at 1 m, 3.6 mm
        // at 0.3 m).
        mask.slope_tolerance = 0.012f;
        mask.range_tolerance = 0.06f;
        mask.min_pixels = 64;
        break;
    case ScanObjectSize::Large:
        mask.slope_tolerance = 0.035f;
        mask.range_tolerance = 0.20f;
        mask.min_pixels = 128;
        break;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        mask.slope_tolerance = 0.025f;
        mask.range_tolerance = 0.10f;
        mask.min_pixels = 96;
        break;
    }
    return mask;
}

TurntableConfig turntable_for(ScanObjectSize size) noexcept {
    TurntableConfig turntable;
    turntable.enabled = false;
    switch (size) {
    case ScanObjectSize::Small:
        // A 5 cm object needs a denser sample grid and tighter correspondence
        // pairs; 3 deg steps keep enough frames per revolution.
        turntable.min_step_rad = 2.5 * 3.14159265358979323846 / 180.0;
        turntable.target_samples = 1600;
        turntable.max_corr_m = 0.03;
        turntable.fg_depth_min_m = 0.004;
        turntable.fg_depth_ratio = 0.015;
        break;
    case ScanObjectSize::Large:
        turntable.min_step_rad = 4.0 * 3.14159265358979323846 / 180.0;
        turntable.target_samples = 900;
        turntable.max_corr_m = 0.10;
        turntable.fg_depth_min_m = 0.010;
        turntable.fg_depth_ratio = 0.025;
        break;
    case ScanObjectSize::Medium:
    case ScanObjectSize::Auto:
    default:
        turntable.min_step_rad = 3.0 * 3.14159265358979323846 / 180.0;
        turntable.target_samples = 1200;
        turntable.max_corr_m = 0.06;
        turntable.fg_depth_min_m = 0.006;
        turntable.fg_depth_ratio = 0.020;
        break;
    }
    return turntable;
}

void apply_low_light(ScanProfile& profile) noexcept {
    DepthFilterConfig& filter = profile.filter;
    // Low light lowers raw-depth confidence and visual tracking quality.
    // Accept more pixels, average over more time, and move slower.
    filter.min_confidence = filter.min_confidence > 16
                                ? static_cast<std::uint8_t>(filter.min_confidence - 16)
                                : static_cast<std::uint8_t>(0);
    filter.temporal_median_enabled = true;
    filter.max_camera_speed_mps *= 0.6f;
    filter.temporal_max_speed_mps *= 0.75f;
    filter.flying_pixel_abs_m *= 1.5f;
    filter.flying_pixel_rel *= 1.5f;

    std::uint32_t observations = profile.fusion.min_observation_count;
    observations = observations > 2 ? observations - 2 : observations;
    profile.fusion.min_observation_count = std::max<std::uint32_t>(3, observations);
    // One extra masked pass hides the higher per-pixel noise floor without
    // touching sharp dihedral edges.
    profile.fusion.cleanup.smoothing_iterations += 1;
}

}  // namespace

ScanObjectSize resolve_scan_object_size(ScanObjectSize requested,
                                        float distance_m) noexcept {
    if (requested != ScanObjectSize::Auto) {
        return requested;
    }
    if (!(distance_m > 0.0f) || !std::isfinite(distance_m)) {
        return ScanObjectSize::Medium;
    }
    if (distance_m < kAutoSmallMaxM) {
        return ScanObjectSize::Small;
    }
    if (distance_m < kAutoLargeMinM) {
        return ScanObjectSize::Medium;
    }
    return ScanObjectSize::Large;
}

ScanProfile make_scan_profile(const ScanProfileRequest& request) noexcept {
    ScanProfile profile;
    profile.requested = request.size;
    const bool distance_known =
        std::isfinite(request.distance_m) && request.distance_m > 0.0f;
    profile.resolved = resolve_scan_object_size(
        request.size, distance_known ? request.distance_m : 0.0f);
    profile.distance = distance_range_for(profile.resolved);
    profile.volume_radius_m = volume_radius_for(profile.resolved);
    profile.voxel_size_m = profile.resolved == ScanObjectSize::Small
                               ? kSmallVoxelM
                               : (profile.resolved == ScanObjectSize::Large
                                      ? kLargeVoxelM
                                      : kMediumVoxelM);
    profile.filter = filter_for(profile.resolved);
    profile.fusion = fusion_for(profile.resolved);
    profile.mask = mask_for(profile.resolved);
    profile.turntable = turntable_for(profile.resolved);

    // The platform owns the live clip (its centre follows the user's tap);
    // the profile only supplies the radius auto-centre should use.
    profile.fusion.volume_clip = VolumeClip{};
    profile.fusion.volume_clip.radius = static_cast<double>(profile.volume_radius_m);

    if (request.lighting == ScanLighting::Low) {
        apply_low_light(profile);
    }
    return profile;
}

ScanDistanceStatus classify_scan_distance(const ScanProfile& profile,
                                          float distance_m) noexcept {
    if (!(distance_m > 0.0f) || !std::isfinite(distance_m)) {
        return ScanDistanceStatus::Unknown;
    }
    if (distance_m < profile.distance.min_m) {
        return ScanDistanceStatus::TooClose;
    }
    if (distance_m > profile.distance.max_m) {
        return ScanDistanceStatus::TooFar;
    }
    return ScanDistanceStatus::Ok;
}

const char* scan_object_size_name(ScanObjectSize size) noexcept {
    switch (size) {
    case ScanObjectSize::Auto:
        return "auto";
    case ScanObjectSize::Small:
        return "small";
    case ScanObjectSize::Medium:
        return "medium";
    case ScanObjectSize::Large:
        return "large";
    }
    return "unknown";
}

const char* scan_lighting_name(ScanLighting lighting) noexcept {
    switch (lighting) {
    case ScanLighting::Normal:
        return "normal";
    case ScanLighting::Low:
        return "low";
    }
    return "unknown";
}

bool scan_object_size_from_int(int value, ScanObjectSize* out) noexcept {
    if (out == nullptr || value < 0 || value > 3) {
        return false;
    }
    *out = static_cast<ScanObjectSize>(value);
    return true;
}

bool scan_lighting_from_int(int value, ScanLighting* out) noexcept {
    if (out == nullptr || value < 0 || value > 1) {
        return false;
    }
    *out = static_cast<ScanLighting>(value);
    return true;
}

}  // namespace capture
}  // namespace camlidar
