#pragma once

// Turntable stage (v0.1.13): the phone is stationary and the OBJECT rotates
// (e.g. on a lazy susan). The stage sits between DepthFilterStage (CDF2
// output) and FusionStage: it estimates the object's rotation around the
// world vertical axis (+Y in core convention) from the depth stream and
// rewrites each frame's header pose into a "virtual camera" pose, so fusion
// sees the equivalent motion of a camera orbiting a static object.
//
// Estimation (per frame, against the last emitted keyframe):
//   1. Subsample the frame on a stride grid; unproject valid pixels with
//      the REAL header pose; normals from grid central differences.
//   2. Match samples to the keyframe samples by nearest neighbour, reject
//      pairs beyond max_corr_m.
//   3. Point-to-plane small-motion step around +Y through the pivot
//      (Tukey weights), three Gauss-Newton iterations on (theta, ux, uz).
//   4. Emit the frame only when the accumulated object rotation since the
//      last emitted frame reaches min_step_rad, or after max_skip_frames
//      skipped frames; the first measurable frame always emits and seeds
//      the pivot (horizontal centroid of its samples). A frame whose step
//      estimate exceeds max_step_rad is dropped; after 10 consecutive
//      rejections the stage re-keys on the current samples (the object is
//      treated as static again).
//
// Virtual pose: with the measured inverse motion X_k (rotation acc_angle
// around +Y through the pivot plus residual translation acc_u), the virtual
// camera pose is V o T_real where V(w) = pivot + Ry(acc_angle)(w - pivot) +
// acc_u. An object point observed from the fixed real camera then lands at
// the same world coordinates in every emitted frame, so unprojection,
// meshing, volume clip and cleanup run unchanged downstream.
//
// Disabled: the stage copies input bytes to output unchanged.
//
// Pause/resume: stage state marker "TTS1" (config, pivot, accumulated
// motion, keyframe samples, counters, splitter state, emitted stream);
// resume in a fresh process reproduces the uninterrupted output
// bit-for-bit.

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace capture {

struct TurntableConfig {
    bool enabled = false;
    // Emit a frame once the object rotated this far since the last emitted
    // frame (radians, absolute value).
    double min_step_rad = 3.0 * 3.14159265358979323846 / 180.0;
    // Fallback emission after this many skipped frames (0 disables).
    std::uint32_t max_skip_frames = 45;
    // Single-step estimate beyond this (radians, absolute value) rejects
    // the frame (the estimate is not trusted).
    double max_step_rad = 10.0 * 3.14159265358979323846 / 180.0;
    // Approximate sample count per frame (stride grid target).
    std::uint32_t target_samples = 400;
    // Nearest-neighbour pair rejection distance (meters).
    double max_corr_m = 0.06;
};

class TurntableStage final : public pipeline::IPipelineStage {
public:
    // Stable stage id for checkpoints ("TTS1" as u32).
    static constexpr std::uint32_t kStageTypeId = 0x31535454u;

    // Invalid config fields fall back to their defaults (the constructor
    // cannot fail; set_config() applies the same sanitization).
    explicit TurntableStage(TurntableConfig config) noexcept;

    // Replaces the config; applies from the next decoded frame (pivot and
    // keyframe state are kept).
    void set_config(TurntableConfig config) noexcept { config_ = sanitize(config); }
    [[nodiscard]] const TurntableConfig& config() const noexcept { return config_; }

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept override {
        return kStageTypeId;
    }

    [[nodiscard]] Result<pipeline::StageStatus, Error> process_chunk(
        pipeline::ChunkView chunk) override;

    [[nodiscard]] Result<void, Error> on_pause(pipeline::CheckpointWriter& writer) override;
    [[nodiscard]] Result<void, Error> on_resume(pipeline::CheckpointReader& reader) override;

    // Accumulated measured inverse object rotation over the scan (radians;
    // minus the object's physical rotation around +Y).
    [[nodiscard]] double angle_total() const noexcept { return acc_angle_; }
    // Measured rotation accumulated since the last emitted frame (radians).
    [[nodiscard]] double angle_since_emit() const noexcept { return angle_since_emit_; }
    [[nodiscard]] std::uint32_t frames_in() const noexcept { return frames_in_; }
    [[nodiscard]] std::uint32_t frames_emitted() const noexcept { return frames_emitted_; }
    [[nodiscard]] std::uint32_t frames_rejected() const noexcept { return frames_rejected_; }
    [[nodiscard]] bool has_pivot() const noexcept { return has_pivot_; }
    [[nodiscard]] double pivot_x() const noexcept { return pivot_[0]; }
    [[nodiscard]] double pivot_z() const noexcept { return pivot_[2]; }

    // Accumulated output: concatenation of the emitted frames' bytes.
    [[nodiscard]] const std::vector<std::uint8_t>& output() const noexcept { return output_; }
    // Moves the output out (JNI per-frame forwarding keeps the buffer small).
    [[nodiscard]] std::vector<std::uint8_t> take_output() noexcept {
        return std::exchange(output_, {});
    }

private:
    [[nodiscard]] Result<void, Error> consume_bytes(const std::byte* data, std::size_t size);
    // Estimates the object rotation for the buffered CDF2 frame, emits it
    // with the virtual pose (or drops it).
    [[nodiscard]] Result<void, Error> process_frame();
    // Point-to-plane SE2 ICP step (theta around +Y through the pivot plus
    // horizontal translation) against the keyframe samples; false when the
    // pairs cannot constrain the motion.
    [[nodiscard]] bool estimate_step(double& theta_out, double& ux_out, double& uz_out);

    static TurntableConfig sanitize(TurntableConfig config) noexcept;

    TurntableConfig config_;

    // Input splitter state.
    std::vector<std::uint8_t> pending_;
    std::size_t current_frame_size_ = 0;

    // Output accumulator (CDF2 bytes with rewritten poses).
    std::vector<std::uint8_t> output_;

    // Per-frame scratch (stride-grid samples in world space, real pose).
    std::vector<float> depth_scratch_;
    std::vector<double> sample_points_;   // xyz triples
    std::vector<double> sample_normals_;  // xyz triples, same order
    std::vector<double> cur_points_;      // transformed samples per ICP pass

    // Keyframe samples (world space, real pose at the last emitted frame).
    std::vector<double> ref_points_;
    std::vector<double> ref_normals_;
    bool has_ref_ = false;

    // Pivot (horizontal centroid of the first measurable frame) and the
    // accumulated inverse object motion (rotation + residual translation).
    double pivot_[3] = {0.0, 0.0, 0.0};
    bool has_pivot_ = false;
    double acc_angle_ = 0.0;
    double acc_ux_ = 0.0;
    double acc_uz_ = 0.0;
    double angle_since_emit_ = 0.0;
    std::uint32_t skip_count_ = 0;
    std::uint32_t reject_streak_ = 0;

    std::uint32_t frames_in_ = 0;
    std::uint32_t frames_emitted_ = 0;
    std::uint32_t frames_rejected_ = 0;
};

}  // namespace capture
}  // namespace camlidar
