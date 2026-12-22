// Scan profiles (v0.1.29): preset consistency, auto classification and the
// FusionStage setters the JNI profile path relies on.

#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <limits>

#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/ScanProfile.h"

namespace {

using camlidar::capture::classify_scan_distance;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::capture::make_scan_profile;
using camlidar::capture::ObjectMaskConfig;
using camlidar::capture::resolve_scan_object_size;
using camlidar::capture::ScanDistanceStatus;
using camlidar::capture::ScanDistanceRange;
using camlidar::capture::ScanLighting;
using camlidar::capture::ScanObjectSize;
using camlidar::capture::ScanProfile;
using camlidar::capture::ScanProfileRequest;
using camlidar::capture::scan_lighting_from_int;
using camlidar::capture::scan_object_size_from_int;

ScanProfile profile(ScanObjectSize size, ScanLighting lighting = ScanLighting::Normal,
                    float distance = 0.0f) {
    ScanProfileRequest request;
    request.size = size;
    request.lighting = lighting;
    request.distance_m = distance;
    return make_scan_profile(request);
}

}  // namespace

TEST_CASE("scan profile: auto resolves on the working distance") {
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 0.0f) == ScanObjectSize::Medium);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, -1.0f) == ScanObjectSize::Medium);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto,
                                   std::numeric_limits<float>::quiet_NaN()) ==
          ScanObjectSize::Medium);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 0.20f) == ScanObjectSize::Small);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 0.549f) == ScanObjectSize::Small);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 0.55f) == ScanObjectSize::Medium);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 1.499f) == ScanObjectSize::Medium);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 1.50f) == ScanObjectSize::Large);
    CHECK(resolve_scan_object_size(ScanObjectSize::Auto, 4.0f) == ScanObjectSize::Large);

    // A manual choice always wins over the distance heuristic.
    CHECK(resolve_scan_object_size(ScanObjectSize::Small, 5.0f) == ScanObjectSize::Small);
    CHECK(resolve_scan_object_size(ScanObjectSize::Large, 0.2f) == ScanObjectSize::Large);
}

TEST_CASE("scan profile: presets scale with the object") {
    const ScanProfile small = profile(ScanObjectSize::Small);
    const ScanProfile medium = profile(ScanObjectSize::Medium);
    const ScanProfile large = profile(ScanObjectSize::Large);

    CHECK(small.requested == ScanObjectSize::Small);
    CHECK(small.resolved == ScanObjectSize::Small);
    CHECK(medium.resolved == ScanObjectSize::Medium);
    CHECK(large.resolved == ScanObjectSize::Large);

    // TSDF detail: 4 / 8 / 16 mm voxels.
    CHECK(small.voxel_size_m == doctest::Approx(0.004f));
    CHECK(medium.voxel_size_m == doctest::Approx(0.008f));
    CHECK(large.voxel_size_m == doctest::Approx(0.016f));
    CHECK(small.voxel_size_m < medium.voxel_size_m);
    CHECK(medium.voxel_size_m < large.voxel_size_m);

    // Room around the object grows with the class; the large sphere uses the
    // platform maximum, the small one does not waste volume on the table.
    CHECK(small.volume_radius_m < medium.volume_radius_m);
    CHECK(medium.volume_radius_m < large.volume_radius_m);
    CHECK(small.volume_radius_m >= 0.15f);
    CHECK(large.volume_radius_m <= 1.50f);
    CHECK(medium.fusion.volume_clip.radius ==
          doctest::Approx(static_cast<double>(medium.volume_radius_m)));
    CHECK(medium.fusion.volume_clip.enabled == false);

    // Depth window: the far ceiling must cover the class, the near floor
    // must stay below ARCore's usable range.
    CHECK(small.fusion.min_depth < small.fusion.max_depth);
    CHECK(medium.fusion.min_depth < medium.fusion.max_depth);
    CHECK(large.fusion.min_depth < large.fusion.max_depth);
    CHECK(small.fusion.max_depth < medium.fusion.max_depth);
    CHECK(medium.fusion.max_depth < large.fusion.max_depth);
    CHECK(small.filter.min_dist == doctest::Approx(small.fusion.min_depth));
    CHECK(small.filter.max_dist == doctest::Approx(small.fusion.max_depth));
    CHECK(medium.filter.max_dist == doctest::Approx(medium.fusion.max_depth));
    CHECK(large.filter.max_dist == doctest::Approx(large.fusion.max_depth));

    // Object mask tolerances must shrink with the object, otherwise a small
    // figurine's mask leaks into the tabletop behind it.
    CHECK(small.mask.slope_tolerance < medium.mask.slope_tolerance);
    CHECK(medium.mask.slope_tolerance < large.mask.slope_tolerance);
    CHECK(small.mask.range_tolerance < medium.mask.range_tolerance);
    CHECK(medium.mask.range_tolerance < large.mask.range_tolerance);
    CHECK(small.mask.range_tolerance <= 0.06f);

    // Cleanup islands scale with the surface area.
    CHECK(small.fusion.cleanup.min_component_area <
          medium.fusion.cleanup.min_component_area);
    CHECK(medium.fusion.cleanup.min_component_area <
          large.fusion.cleanup.min_component_area);
    CHECK(small.fusion.cleanup.components_enabled);
    CHECK(small.fusion.cleanup.outliers_enabled);
    CHECK(small.fusion.cleanup.fins_enabled);
    CHECK(small.fusion.cleanup.shells_enabled);
    CHECK(small.fusion.cleanup.holes_enabled);
    CHECK(small.fusion.cleanup.smoothing_enabled);
    CHECK(large.fusion.cleanup.smoothing_iterations <=
          small.fusion.cleanup.smoothing_iterations);

    // Turntable: a small object needs a denser grid and tighter pairs.
    CHECK(small.turntable.target_samples > medium.turntable.target_samples);
    CHECK(medium.turntable.target_samples >= large.turntable.target_samples);
    CHECK(small.turntable.max_corr_m < large.turntable.max_corr_m);
    CHECK(small.turntable.enabled == false);
}

TEST_CASE("scan profile: every preset stays inside the filter contract") {
    for (const ScanObjectSize size :
         {ScanObjectSize::Small, ScanObjectSize::Medium, ScanObjectSize::Large}) {
        for (const ScanLighting lighting :
             {ScanLighting::Normal, ScanLighting::Low}) {
            const ScanProfile p = profile(size, lighting, 0.7f);
            CHECK(p.filter.min_dist >= 0.0f);
            CHECK(p.filter.max_dist > p.filter.min_dist);
            CHECK(p.filter.flying_pixel_abs_m >= 0.0f);
            CHECK(p.filter.flying_pixel_rel >= 0.0f);
            CHECK(p.filter.temporal_max_speed_mps > 0.0f);
            CHECK(p.filter.max_camera_speed_mps > 0.0f);
            CHECK(p.filter.confidence_gate_enabled);
            CHECK(p.filter.range_gate_enabled);
            CHECK(p.mask.slope_tolerance > 0.0f);
            CHECK(p.mask.range_tolerance > 0.0f);
            CHECK(p.mask.min_pixels > 0);
            CHECK(p.fusion.voxel_size >= 0.002f);
            CHECK(p.fusion.min_observation_count >= 1);
            CHECK(p.volume_radius_m > 0.0f);
            CHECK(std::isfinite(p.voxel_size_m));
            CHECK(std::isfinite(p.volume_radius_m));
        }
    }
}

TEST_CASE("scan profile: low light trades confidence for coverage") {
    const ScanProfile normal = profile(ScanObjectSize::Medium, ScanLighting::Normal);
    const ScanProfile low = profile(ScanObjectSize::Medium, ScanLighting::Low);

    CHECK(low.filter.min_confidence < normal.filter.min_confidence);
    CHECK(low.filter.temporal_median_enabled);
    CHECK(low.filter.max_camera_speed_mps < normal.filter.max_camera_speed_mps);
    CHECK(low.filter.temporal_max_speed_mps < normal.filter.temporal_max_speed_mps);
    CHECK(low.filter.flying_pixel_abs_m > normal.filter.flying_pixel_abs_m);
    CHECK(low.filter.flying_pixel_rel > normal.filter.flying_pixel_rel);
    CHECK(low.fusion.min_observation_count <= normal.fusion.min_observation_count);
    CHECK(low.fusion.cleanup.smoothing_iterations >=
          normal.fusion.cleanup.smoothing_iterations);
    // The preset identity is unchanged: only exposure to noise changes.
    CHECK(low.resolved == normal.resolved);
    CHECK(low.voxel_size_m == doctest::Approx(normal.voxel_size_m));
}

TEST_CASE("scan profile: invalid request falls back to a consistent medium") {
    ScanProfileRequest request;
    request.size = ScanObjectSize::Auto;
    request.distance_m = std::numeric_limits<float>::infinity();
    const ScanProfile infinite = make_scan_profile(request);
    CHECK(infinite.resolved == ScanObjectSize::Medium);
    CHECK(infinite.distance.min_m > 0.0f);
    CHECK(infinite.filter.max_dist > infinite.filter.min_dist);

    request.distance_m = -3.0f;
    const ScanProfile negative = make_scan_profile(request);
    CHECK(negative.resolved == ScanObjectSize::Medium);
}

TEST_CASE("scan profile: distance guidance honours the envelope") {
    const ScanProfile small = profile(ScanObjectSize::Small);
    CHECK(classify_scan_distance(small, 0.0f) == ScanDistanceStatus::Unknown);
    CHECK(classify_scan_distance(small, -0.1f) == ScanDistanceStatus::Unknown);
    CHECK(classify_scan_distance(small, 0.10f) == ScanDistanceStatus::TooClose);
    CHECK(classify_scan_distance(small, 0.30f) == ScanDistanceStatus::Ok);
    CHECK(classify_scan_distance(small, 0.55f) == ScanDistanceStatus::Ok);
    CHECK(classify_scan_distance(small, 0.90f) == ScanDistanceStatus::TooFar);

    const ScanProfile large = profile(ScanObjectSize::Large);
    CHECK(classify_scan_distance(large, 2.0f) == ScanDistanceStatus::Ok);
    CHECK(classify_scan_distance(large, 0.4f) == ScanDistanceStatus::TooClose);
}

TEST_CASE("scan profile: request enums round-trip") {
    ScanObjectSize size = ScanObjectSize::Auto;
    CHECK(scan_object_size_from_int(0, &size));
    CHECK(size == ScanObjectSize::Auto);
    CHECK(scan_object_size_from_int(3, &size));
    CHECK(size == ScanObjectSize::Large);
    CHECK_FALSE(scan_object_size_from_int(-1, &size));
    CHECK_FALSE(scan_object_size_from_int(4, &size));
    CHECK_FALSE(scan_object_size_from_int(0, nullptr));

    ScanLighting lighting = ScanLighting::Normal;
    CHECK(scan_lighting_from_int(1, &lighting));
    CHECK(lighting == ScanLighting::Low);
    CHECK_FALSE(scan_lighting_from_int(2, &lighting));
    CHECK_FALSE(scan_lighting_from_int(0, nullptr));
}

TEST_CASE("scan profile: FusionStage accepts the profile gates live") {
    FusionStage stage(FusionOptions{});
    CHECK(stage.cached_vertex_count() == 0);
    CHECK(stage.cached_triangle_count() == 0);
    // Stats polling must not force an extraction on an empty stage.
    CHECK(stage.point_count() == 0);
    CHECK(stage.cached_vertex_count() == 0);

    stage.set_min_observation_count(0);
    CHECK(stage.min_observation_count() == 1);
    stage.set_min_observation_count(5);
    CHECK(stage.min_observation_count() == 5);

    ObjectMaskConfig mask;
    mask.slope_tolerance = 0.012f;
    mask.range_tolerance = 0.06f;
    mask.min_pixels = 64;
    stage.set_object_mask_config(mask);
    CHECK(stage.object_mask_config().slope_tolerance == doctest::Approx(0.012f));
    CHECK(stage.object_mask_config().range_tolerance == doctest::Approx(0.06f));
    CHECK(stage.object_mask_config().min_pixels == 64);

    // Invalid values fall back to the defaults instead of disabling the mask.
    ObjectMaskConfig bad;
    bad.slope_tolerance = 0.0f;
    bad.range_tolerance = -1.0f;
    bad.min_pixels = 0;
    stage.set_object_mask_config(bad);
    CHECK(stage.object_mask_config().slope_tolerance ==
          doctest::Approx(ObjectMaskConfig{}.slope_tolerance));
    CHECK(stage.object_mask_config().range_tolerance ==
          doctest::Approx(ObjectMaskConfig{}.range_tolerance));
    CHECK(stage.object_mask_config().min_pixels == ObjectMaskConfig{}.min_pixels);
}
