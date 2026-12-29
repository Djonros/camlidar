#pragma once

// Depth preprocessing stage (docs/architecture.md, F2.8): gates per-pixel
// depth between the frame source and FusionStage.
//
// Stream contract: the stage consumes CDF3 frames ("DFC1" magic) - the CDF2
// layout (capture/FrameCodec) with two additions CDF2 cannot carry:
//   [28..31] flags, u32 LE: bit0 = confidence plane present (width*height
//            u8 after the depth plane), bits 8..15 = tracking state code
//            (TrackingState; 0 = normal)
// and emits canonical CDF2 frames with gated pixels set to NaN
// (DepthUnprojector skips non-finite pixels, so downstream fusion sees
// exactly the kept pixels). Chunks may straddle frame borders; the stage
// buffers partial bytes, same as FusionStage.
//
// Filters (DepthFilterConfig, each independently switchable):
//   1. range gate [min_dist, max_dist] meters; runtime override via
//      set_max_dist() - the F5.6 volume hook keeps the sphere's far side
//      inside the window on every frame.
//   2. confidence gate: u8 plane < min_confidence drops the pixel (frames
//      without a confidence plane pass the gate).
//   3. flying-pixel guard: |d - n| > max(flying_pixel_abs_m,
//      flying_pixel_rel * d) against any 4-neighbour n drops the pixel.
//      Neighbours that are holes (0) or non-finite are skipped, as are
//      image borders (same hole semantics as near_discontinuity).
//   4. temporal median over 3 frames (opt-in): active only with a full
//      window; camera speed above temporal_max_speed_mps, or a pose step
//      above temporal_max_translation_m / temporal_max_rotation_rad,
//      bypasses the median and resets the history.
//   5. frame gate: the whole frame is dropped when tracking != Normal or
//      camera speed (consecutive frame poses/timestamps) exceeds
//      max_camera_speed_mps.
//
// Compute: filters 1-3 run as registered CpuBackend kernels
// ("camlidar.depth_range_conf", "camlidar.depth_flypx") - the CPU
// reference implementations future GPU kernels must match bit-for-bit.
// register_reference_kernels() installs them into any backend for direct
// testing and comparisons.
//
// Pause/resume: DFS1 stage state (marker "DFS1"): config, temporal
// history, camera-motion baseline, splitter state, emitted stream.
// Resume in a fresh process reproduces the uninterrupted output
// bit-for-bit.

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/IFrameSource.h"
#include "camlidar/compute/CpuBackend.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace capture {

// "DFC1" - Camlidar Depth Frame, capture+confidence variant (stage input).
inline constexpr std::array<std::uint8_t, 4> kCdf3Magic = {'D', 'F', 'C', '1'};

// Tracking health carried in the CDF3 flag bits 8..15. Anything but Normal
// trips the frame gate (filter 5).
enum class TrackingState : std::uint8_t {
    Normal = 0,  // ARKit .normal / ARCore TRACKING
    Limited = 1, // ARKit .limited* / ARCore limited tracking
    Paused = 2,  // ARCore PAUSED / ARKit .notAvailable
    NotAvailable = 3,
};

// CDF3 header: CDF2 fields plus confidence presence and tracking state.
struct Cdf3Header {
    geometry::DepthFrameHeader header{};
    bool has_confidence = false;
    TrackingState tracking = TrackingState::Normal;
};

// 128 + width*height*4 + (has_confidence ? width*height : 0) bytes.
[[nodiscard]] std::size_t cdf3_bytes_size(std::uint32_t width, std::uint32_t height,
                                          bool has_confidence) noexcept;

// Encodes one CDF3 frame. confidence may be null (plane omitted); when
// non-null it must hold width*height bytes. Copies the pixel planes (the
// view is borrowed).
[[nodiscard]] Result<void, Error> encode_cdf3_bytes(const DepthFrame& frame,
                                                    const std::uint8_t* confidence,
                                                    TrackingState tracking,
                                                    std::uint8_t* out,
                                                    std::size_t out_size) noexcept;

// Buffer variant for tests/tools.
[[nodiscard]] Result<std::vector<std::uint8_t>, Error> encode_cdf3_bytes(
    const DepthFrame& frame, const std::uint8_t* confidence, TrackingState tracking);

// Header-only sniff; InvalidArgument on bad magic/size/dimensions.
[[nodiscard]] Result<Cdf3Header, Error> peek_cdf3_header(const std::uint8_t* data,
                                                         std::size_t size) noexcept;

struct DepthFilterConfig {
    // 1. range gate (meters).
    bool range_gate_enabled = true;
    float min_dist = 0.2f;
    float max_dist = 1.5f;
    // 2. confidence gate (u8 0..255 plane; frames without a plane pass).
    bool confidence_gate_enabled = true;
    std::uint8_t min_confidence = 64;
    // 3. flying-pixel guard; per-pixel threshold max(abs_meters, rel*depth).
    bool flying_pixel_enabled = true;
    float flying_pixel_abs_m = 0.05f;
    float flying_pixel_rel = 0.02f;
    // 4. temporal median over 3 frames; bypassed above this speed (m/s).
    bool temporal_median_enabled = false;
    float temporal_max_speed_mps = 0.5f;
    // The median compares equal pixel indices, so it is only valid while the
    // camera stands still. Any larger pose change between consecutive frames
    // resets the window: otherwise depth from an older viewpoint is fused
    // under the current pose. 2 mm / 0.2 deg stay below about half a depth
    // pixel. The keyframe gate (1 cm / 1 deg) alone exceeds both.
    float temporal_max_translation_m = 0.002f;
    float temporal_max_rotation_rad = 0.0035f;
    // 5. frame gate.
    bool frame_gate_enabled = true;
    float max_camera_speed_mps = 2.0f;
};

class DepthFilterStage final : public pipeline::IPipelineStage {
public:
    // Stable stage id for checkpoints ("DFS1" as u32).
    static constexpr std::uint32_t kStageTypeId = 0x31534644u;

    // Invalid config fields fall back to their defaults (the constructor
    // cannot fail; set_config() reports validation errors).
    explicit DepthFilterStage(DepthFilterConfig config) noexcept;

    // Registers the CPU-reference kernels into any backend (tests, future
    // GPU-vs-CPU comparisons). Duplicate registration is an error.
    [[nodiscard]] static Result<void, Error> register_reference_kernels(
        compute::CpuBackend& backend);

    // Replaces the whole config; applies from the next decoded frame.
    [[nodiscard]] Result<void, Error> set_config(DepthFilterConfig config) noexcept;
    [[nodiscard]] const DepthFilterConfig& config() const noexcept { return config_; }

    // Runtime range-gate override (F5.6 volume hook: JNI widens max_dist by
    // the camera-to-sphere distance on every frame). Applies from the next
    // decoded frame. InvalidArgument when negative or non-finite.
    [[nodiscard]] Result<void, Error> set_max_dist(double max_dist) noexcept;

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept override {
        return kStageTypeId;
    }

    [[nodiscard]] Result<pipeline::StageStatus, Error> process_chunk(
        pipeline::ChunkView chunk) override;

    [[nodiscard]] Result<void, Error> on_pause(pipeline::CheckpointWriter& writer) override;
    [[nodiscard]] Result<void, Error> on_resume(pipeline::CheckpointReader& reader) override;

    // Accumulated CDF2 output: concatenation of the emitted frames' bytes.
    [[nodiscard]] const std::vector<std::uint8_t>& filtered_bytes() const noexcept {
        return output_;
    }
    // Moves the output out (JNI per-frame forwarding keeps the buffer small).
    [[nodiscard]] std::vector<std::uint8_t> take_filtered_bytes() noexcept {
        return std::exchange(output_, {});
    }

    // Stream counters (checkpointed with the stage state).
    [[nodiscard]] std::uint32_t frames_in() const noexcept { return frames_in_; }
    [[nodiscard]] std::uint32_t frames_gated() const noexcept { return frames_gated_; }
    [[nodiscard]] std::uint32_t frames_out() const noexcept { return frames_out_; }

private:
    [[nodiscard]] Result<void, Error> consume_bytes(const std::byte* data, std::size_t size);
    // Filters the complete CDF3 frame buffered in pending_ (emits CDF2).
    [[nodiscard]] Result<void, Error> process_frame();
    // Backend scratch buffers for one frame resolution; recreated on change.
    [[nodiscard]] Result<void, Error> ensure_buffers(std::uint32_t width, std::uint32_t height);

    DepthFilterConfig config_;
    compute::CpuBackend backend_;

    // Input splitter state.
    std::vector<std::uint8_t> pending_;
    std::size_t current_frame_size_ = 0;

    // Output accumulator (CDF2 bytes).
    std::vector<std::uint8_t> output_;

    // Per-frame scratch (resized when the frame resolution changes).
    std::vector<float> depth_raw_;
    std::vector<float> depth_work_;
    std::vector<float> filtered_depth_;
    std::vector<std::uint8_t> conf_;
    std::vector<std::uint8_t> mask_;
    std::vector<std::uint8_t> encode_scratch_;

    // Backend buffers (recreated when dimensions change).
    compute::BufferId buf_depth_ = compute::kInvalidBuffer;
    compute::BufferId buf_conf_ = compute::kInvalidBuffer;
    compute::BufferId buf_mask_ = compute::kInvalidBuffer;
    std::uint32_t buf_width_ = 0;
    std::uint32_t buf_height_ = 0;

    // Temporal history: up to two previous raw depth planes.
    std::vector<float> hist_[2];
    std::uint32_t hist_count_ = 0;
    std::uint32_t hist_width_ = 0;
    std::uint32_t hist_height_ = 0;

    // Camera-motion baseline (frame gate + median bypass).
    bool has_last_pose_ = false;
    std::uint64_t last_timestamp_ns_ = 0;
    Eigen::Vector3d last_translation_{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond last_rotation_{Eigen::Quaterniond::Identity()};

    std::uint32_t frames_in_ = 0;
    std::uint32_t frames_gated_ = 0;
    std::uint32_t frames_out_ = 0;
};

}  // namespace capture
}  // namespace camlidar
