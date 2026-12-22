#pragma once

// Scan profiles (v0.1.29): one knob for "what am I scanning" that co-tunes
// every size-dependent parameter of the capture pipeline instead of leaving
// the user to guess them one by one.
//
// Why: the fusion stack has one fixed 8 mm voxel, one 0.5 m auto-centre
// sphere, one set of depth-filter and object-mask tolerances, and one set of
// cleanup thresholds. Those values are a compromise between a 10 cm figurine
// and a 2 m statue:
//   - at 8 mm a small object has too few voxels across to keep its shape,
//     while the 0.5 m clip sphere cuts a large object in half and the fixed
//     10 cm object-mask range lets the mask leak into the table behind a
//     small object;
//   - a large object needs a wider depth window and more room, but paying for
//     4 mm voxels over a 2 m volume would exhaust the memory budget.
//
// A profile is a pure function of (object size, lighting, measured distance):
// it returns the depth filter, fusion, object-mask, turntable and volume
// radius values that belong together. Auto resolves the size from the
// measured working distance (a heuristic: users stand close to small things
// and far from large ones); a manual choice always wins.
//
// The profile changes the TSDF voxel size, which is fixed for the lifetime of
// a FusionStage: the platform applies it by rebuilding the stage and replaying
// the stored frames (the existing scanReprocess path), not by mutating a live
// volume.

#include <cstdint>

#include "camlidar/capture/DepthFilterStage.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/ObjectMask.h"
#include "camlidar/capture/TurntableStage.h"
#include "camlidar/capture/VolumeClip.h"

namespace camlidar {
namespace capture {

// Requested object class. Auto uses distance_m; the rest are explicit
// user overrides.
enum class ScanObjectSize : std::uint8_t {
    Auto = 0,
    Small = 1,
    Medium = 2,
    Large = 3,
};

// Lighting affects depth-from-motion confidence and tracking, not the LiDAR
// ranging itself. Low light keeps more low-confidence pixels and slows the
// accepted camera speed so temporal averaging has more samples to work with.
enum class ScanLighting : std::uint8_t {
    Normal = 0,
    Low = 1,
};

// Distance envelope the UI uses to say "closer / farther / ok", in meters.
struct ScanDistanceRange {
    float min_m = 0.30f;
    float max_m = 1.50f;
    float target_m = 0.70f;
};

// Result of make_scan_profile(): every field is already sanitized and belongs
// to the same operating point. fusion.volume_clip is disabled (the platform
// owns the live clip); volume_radius_m is the radius auto-centre should use
// for this object class.
struct ScanProfile {
    ScanObjectSize requested = ScanObjectSize::Auto;
    ScanObjectSize resolved = ScanObjectSize::Medium;
    ScanDistanceRange distance{};
    float volume_radius_m = 0.60f;
    float voxel_size_m = 0.008f;
    DepthFilterConfig filter{};
    FusionOptions fusion{};
    ObjectMaskConfig mask{};
    TurntableConfig turntable{};
};

struct ScanProfileRequest {
    ScanObjectSize size = ScanObjectSize::Auto;
    ScanLighting lighting = ScanLighting::Normal;
    // Median depth of the central part of the frame in meters; <= 0 or
    // non-finite means "unknown" (Auto falls back to Medium).
    float distance_m = 0.0f;
};

// Distance advice for the UI.
enum class ScanDistanceStatus : std::uint8_t {
    Ok = 0,
    TooClose = 1,
    TooFar = 2,
    Unknown = 3,
};

// Auto: < 0.55 m -> Small, < 1.50 m -> Medium, otherwise Large. Manual
// requests pass through untouched (the user may scan a large wall from
// close up; the profile then just tells them the distance is outside the
// comfortable window).
[[nodiscard]] ScanObjectSize resolve_scan_object_size(ScanObjectSize requested,
                                                       float distance_m) noexcept;

// Resolves and fills every dependent parameter. Invalid numeric inputs fall
// back to the Medium preset; the returned profile is always consistent
// (min < max, positive voxel/radius, cleanup/mask thresholds positive).
[[nodiscard]] ScanProfile make_scan_profile(const ScanProfileRequest& request) noexcept;

[[nodiscard]] ScanDistanceStatus classify_scan_distance(const ScanProfile& profile,
                                                         float distance_m) noexcept;

// Stable names for logs/platform diagnostics ("auto", "small", "medium",
// "large"; "normal", "low").
[[nodiscard]] const char* scan_object_size_name(ScanObjectSize size) noexcept;
[[nodiscard]] const char* scan_lighting_name(ScanLighting lighting) noexcept;

// Enum <-> integer conversions for the JNI boundary. false = out of range.
[[nodiscard]] bool scan_object_size_from_int(int value, ScanObjectSize* out) noexcept;
[[nodiscard]] bool scan_lighting_from_int(int value, ScanLighting* out) noexcept;

}  // namespace capture
}  // namespace camlidar
