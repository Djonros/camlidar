#pragma once

// Keyframe RGB track for .cmlscan v1 (docs/cmlscan-format.md §4a).
//
// The device collects keyframe records while scanning - the same events the
// fusion keyframe gate accepts (1 deg / 1 cm, max-skip fallback) - each with
// a JPEG blob, the frame timestamp, the camera pose (world->camera, the
// COLMAP convention) and the RGB intrinsics. The finished track serializes
// into a .cmlscan archive (ZIP_STORED): track/NNNNNN.jpg + track/NNNNNN.meta
// (96-byte fixed little-endian record, see the spec).
//
// Forward/backward compatibility is structural:
//  - a v0 reader ignores the track/ entries (unknown prefix);
//  - a v1 reader opens a v0 archive with no track (priors unavailable,
//    the caller falls back to the plain SfM pipeline).
//
// Overflow policy: writing beyond `cap` records thins the track uniformly
// by pose - every k-th candidate survives (k = ceil(count/cap), first
// always kept) - so angular coverage between surviving poses stays even
// (uniformity asserted by the unit test). `thinned()` reports the fact; the
// caller logs it and stores it into cmlscan.json (keyframe_track.thinned).
//
// Threading: write_frame() is cheap (memcpy + push) and safe to call from
// one producer thread while the consumer serializes under its own lock.
// JPEG encoding is NOT done here - the platform layer encodes (hardware
// codec on Android/iOS) and hands the finished blob over.#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace capture {

inline constexpr std::size_t kKeyframeMetaBytes = 120;
inline constexpr std::uint32_t kKeyframeDefaultCap = 200;
// Budget rationale (docs/cmlscan-format.md §4a): 2560 px long side at
// JPEG q=0.85 is ~1.0-1.2 MB per frame; the 200-record ceiling lands the
// track at ~200 MB, matching the in-memory CDF replay budget
// (kMaxStoredFrameBytes) and keeping the file phone-downloadable.
inline constexpr std::uint32_t kKeyframeDefaultMaxLongSide = 2560;
inline constexpr float kKeyframeDefaultQuality = 0.85f;

struct KeyframeRecord {
    std::uint64_t timestamp_ns = 0;
    // World->camera pose (COLMAP convention): the track serializes ready
    // for export; the JSON poses stay camera->world (spec §4).
    double quat_wxyz[4] = {1.0, 0.0, 0.0, 0.0};
    double translation[3] = {0.0, 0.0, 0.0};
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    float quality = kKeyframeDefaultQuality;
    std::uint32_t stream_index = 0;  // position in the capture stream
    std::vector<std::uint8_t> jpeg;  // encoded blob, ownership here
};

class KeyframeTrack {
public:
    explicit KeyframeTrack(std::uint32_t cap = kKeyframeDefaultCap);

    // Appends one record. Taking the blob by value lets the producer move
    // the encoded JPEG straight out of the encoder callback.
    [[nodiscard]] Result<void, Error> add(KeyframeRecord record);

    // Surviving records in capture order (post-thinning snapshot).
    [[nodiscard]] std::vector<KeyframeRecord> records() const;
    // Copy of one record; an empty jpeg means the index is out of range.
    [[nodiscard]] KeyframeRecord record_at(std::size_t index) const;
    [[nodiscard]] std::size_t size() const;
    [[nodiscard]] std::size_t dropped_by_overflow() const;
    [[nodiscard]] bool thinned() const;
    [[nodiscard]] std::uint32_t cap() const;

    // Serializes the track into the archive layout: file name -> bytes
    // (track/NNNNNN.jpg and track/NNNNNN.meta), sorted by name. Deterministic:
    // no timestamps, fixed meta layout, stable order.
    [[nodiscard]] std::vector<std::pair<std::string, std::vector<std::uint8_t>>>
    serialize_entries() const;

    // Builds the v1 cmlscan.json for a device archive: frames = the track
    // records converted to the JSON conventions (camera->world xyzw poses,
    // docs §3), keyframe_track metadata = this track's settings. The
    // device archive carries no images/ entries (the reader synthesizes
    // them from the track blobs - docs §4a); blob byte length doubles
    // otherwise and breaks the ~200 MB budget.
    [[nodiscard]] std::string build_archive_json(const std::string& device_model,
                                                 const std::string& app_version,
                                                 std::uint32_t max_long_side,
                                                 float quality) const;

    // Parses one 96-byte meta record; fails InvalidArgument on size.
    [[nodiscard]] static Result<KeyframeRecord, Error> parse_meta(
        const std::uint8_t* data, std::size_t size);

    // Uniform pose-space thinning shared by the writer path and tests:
    // keeps records[k] where the running kept-index crosses the stride,
    // always keeping the first. max_gap_uniformity() scores the result.
    static std::vector<std::size_t> thin_indices(std::size_t count,
                                                 std::size_t cap);

    // Coverage metric for the thinning test: the maximum angle (radians)
    // between consecutive surviving pose directions (rotation part only,
    // quaternion dot*2 == angle between orientations). 0 when < 2 records.
    static double max_pose_gap(const std::vector<KeyframeRecord>& records);

private:
    mutable std::mutex mutex_;
    std::uint32_t cap_;
    bool thinned_ = false;
    std::size_t dropped_ = 0;
    std::vector<KeyframeRecord> records_;
};

// Reads the whole track back from unpacked entries (name -> bytes):
// pairs .jpg with .meta, validates sizes and meta integrity (jpeg_size).
[[nodiscard]] Result<std::vector<KeyframeRecord>, Error> parse_keyframe_track(
    const std::vector<std::pair<std::string, std::vector<std::uint8_t>>>& entries);

}  // namespace capture
}  // namespace camlidar
