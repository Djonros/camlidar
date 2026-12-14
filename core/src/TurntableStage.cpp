#include "camlidar/capture/TurntableStage.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

namespace {

// On-disk stage state layout (after the runner block):
//   [0..3]   marker "TTS1"
//   [4..7]   format version (2)
//   [8..11]  frames_in
//   [12..15] frames_emitted
//   [16..19] frames_rejected
//   [20..20] has_ref
//   [21..21] has_pivot
//   [22..29] ref point count
//   [30..37] ref normal count
//   [38..61] pivot xyz (f64)
//   [62..69] accumulated angle (f64)
//   [70..77] accumulated ux (f64)
//   [78..85] accumulated uz (f64)
//   [86..93] angle since emit (f64)
//   [94..97] skip count
//   [98..101] reject streak
//   [102..109] pending byte count
//   [110..117] output byte count
//   [118..]  ref points (f64 xyz), ref normals (f64 xyz), ref depths
//            (f32), pending bytes, output bytes
constexpr std::array<std::uint8_t, 4> kStateMarker = {'T', 'T', 'S', '1'};
constexpr std::uint32_t kStateVersion = 2;
constexpr std::size_t kMaxPendingBytes = 64u * 1024u * 1024u;
constexpr std::size_t kMaxOutputBytes = 512u * 1024u * 1024u;
constexpr std::size_t kMaxRefSamples = 4u * 1024u * 1024u;

// Below this many matched pairs the rotation estimate is not trusted.
// v0.1.27: lowered from 30 - a small object yields only ~10-20 foreground
// samples on the stride grid.
constexpr std::size_t kMinPairs = 10;
// Tukey robust scale (meters); pairs beyond ~c contribute nothing.
constexpr double kTukeyScaleM = 0.03;
// Consecutive over-range step estimates before the stage gives up and
// re-keys on the current frame (the object is treated as static).
constexpr std::uint32_t kMaxRejectStreak = 10;
// Damped least squares for the 3-unknown solve (rotation can be
// unconstrained on rotationally symmetric objects).
constexpr double kDamping = 1e-9;
// Relative Tikhonov prior on the nuisance translation axes (percent-scale:
// translations are regularized, the rotation is not).
constexpr double kTranslationPrior = 0.25;
// Minimum rotational information (sum of w*J^2) for the step to count.
constexpr double kMinRotInfo = 1e-6;
// Foreground gate: per-sample neighbourhood radius (stride-grid samples)
// for the reference depth comparison.
constexpr std::size_t kFgNeighborhood = 1;
// Foreground gate: samples with near-vertical normals (table tops, floors)
// cannot constrain a rotation around +Y and are almost always background;
// exclude them from the foreground set.
constexpr double kFgMaxNormalY = 0.9;

void wr_f64le(std::uint8_t* out, double v) noexcept {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    for (int i = 0; i < 8; ++i) {
        out[i] = static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFFu);
    }
}

// Rotation around +Y: x' = cos*x + sin*z, z' = -sin*x + cos*z (the Eigen
// AngleAxis convention used by the pose matrices).
Eigen::Vector2d rot_y_xz(const Eigen::Vector2d& xz, double sin_a, double cos_a) noexcept {
    return Eigen::Vector2d(cos_a * xz.x() + sin_a * xz.y(),
                           -sin_a * xz.x() + cos_a * xz.y());
}

}  // namespace

TurntableConfig TurntableStage::sanitize(TurntableConfig config) noexcept {
    if (!(config.min_step_rad > 0.0) || !std::isfinite(config.min_step_rad)) {
        config.min_step_rad = 3.0 * 3.14159265358979323846 / 180.0;
    }
    if (!(config.max_step_rad > config.min_step_rad) || !std::isfinite(config.max_step_rad)) {
        config.max_step_rad = 10.0 * 3.14159265358979323846 / 180.0;
    }
    if (config.target_samples < 64) {
        config.target_samples = 64;
    }
    if (!(config.max_corr_m > 0.0) || !std::isfinite(config.max_corr_m)) {
        config.max_corr_m = 0.06;
    }
    if (!(config.fg_depth_ratio > 0.0) || !std::isfinite(config.fg_depth_ratio)) {
        config.fg_depth_ratio = 0.02;
    }
    if (!(config.fg_depth_min_m >= 0.0) || !std::isfinite(config.fg_depth_min_m)) {
        config.fg_depth_min_m = 0.008;
    }
    if (config.gate_ref_interval == 0 || config.gate_ref_interval > 3600) {
        config.gate_ref_interval = 60;
    }
    return config;
}

TurntableStage::TurntableStage(TurntableConfig config) noexcept : config_(sanitize(config)) {}

Result<pipeline::StageStatus, Error> TurntableStage::process_chunk(pipeline::ChunkView chunk) {
    auto consumed = consume_bytes(chunk.data, chunk.size_bytes);
    if (!consumed) {
        return make_unexpected(consumed.error());
    }
    return pipeline::StageStatus::Completed;
}

Result<void, Error> TurntableStage::consume_bytes(const std::byte* data, std::size_t size) {
    if (data == nullptr && size != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    std::size_t offset = 0;
    while (offset < size) {
        if (current_frame_size_ == 0) {
            const std::size_t have = pending_.size();
            if (have < kFrameHeaderBytes) {
                const std::size_t take = std::min(size - offset, kFrameHeaderBytes - have);
                pending_.insert(pending_.end(),
                                reinterpret_cast<const std::uint8_t*>(data) + offset,
                                reinterpret_cast<const std::uint8_t*>(data) + offset + take);
                offset += take;
                if (pending_.size() < kFrameHeaderBytes) {
                    return {};
                }
            }
            auto header = peek_frame_header(pending_.data(), pending_.size());
            if (!header) {
                return make_unexpected(header.error());
            }
            current_frame_size_ = frame_bytes_size(DepthFrame{header.value(), nullptr, 0});
        }

        const std::size_t need = current_frame_size_ - pending_.size();
        const std::size_t take = std::min(size - offset, need);
        pending_.insert(pending_.end(),
                        reinterpret_cast<const std::uint8_t*>(data) + offset,
                        reinterpret_cast<const std::uint8_t*>(data) + offset + take);
        offset += take;

        if (pending_.size() < current_frame_size_) {
            return {};
        }
        auto processed = process_frame();
        if (!processed) {
            return make_unexpected(processed.error());
        }
    }
    return {};
}

// Samples the buffered CDF2 frame on a stride grid (world space, real
// pose), builds the strided depth map and flags the foreground samples:
// with the phone fixed, a sample belongs to the rotating object when its
// depth neighbourhood moved against the keyframe's depths.
void TurntableStage::sample_frame(std::vector<std::size_t>& fg_samples) {
    auto header = peek_frame_header(pending_.data(), pending_.size());
    if (!header) {
        return;
    }
    const geometry::DepthFrameHeader& h = header.value();
    const std::size_t pixels =
        static_cast<std::size_t>(h.width) * static_cast<std::size_t>(h.height);

    const std::uint32_t stride = [this, pixels]() {
        const double ratio =
            static_cast<double>(pixels) / static_cast<double>(config_.target_samples);
        const double s = std::ceil(std::sqrt(ratio));
        return s < 1.0 ? 1u : static_cast<std::uint32_t>(s);
    }();
    const std::uint32_t cols = (h.width + stride - 1) / stride;
    const std::uint32_t rows = (h.height + stride - 1) / stride;

    sample_points_.clear();
    sample_normals_.clear();
    sample_depths_.clear();
    stride_map_.assign(static_cast<std::size_t>(rows) * cols,
                       std::numeric_limits<float>::quiet_NaN());
    std::vector<std::uint32_t> grid_rows;
    std::vector<std::uint32_t> grid_cols;
    const Eigen::Matrix3d r = h.camera_pose.matrix().block<3, 3>(0, 0);
    const Eigen::Vector3d t = h.camera_pose.translation;
    for (std::uint32_t gy = 0; gy < rows; ++gy) {
        const std::uint32_t y = gy * stride;
        if (y >= h.height) {
            break;
        }
        for (std::uint32_t gx = 0; gx < cols; ++gx) {
            const std::uint32_t x = gx * stride;
            if (x >= h.width) {
                break;
            }
            const std::size_t i = static_cast<std::size_t>(y) * h.width + x;
            const double d = static_cast<double>(depth_scratch_[i]);
            if (!(d > 0.0) || !std::isfinite(d)) {
                continue;
            }
            const std::size_t il = x > 0 ? i - 1 : i;
            const std::size_t ir = x + 1 < h.width ? i + 1 : i;
            const std::size_t iu = y > 0 ? i - h.width : i;
            const std::size_t id = y + 1 < h.height ? i + h.width : i;
            const double dl = static_cast<double>(depth_scratch_[il]);
            const double dr = static_cast<double>(depth_scratch_[ir]);
            const double du = static_cast<double>(depth_scratch_[iu]);
            const double dd = static_cast<double>(depth_scratch_[id]);
            const bool lateral_ok = dl > 0.0 && dr > 0.0 && std::isfinite(dl) &&
                                    std::isfinite(dr) && il != i && ir != i;
            const bool vertical_ok = du > 0.0 && dd > 0.0 && std::isfinite(du) &&
                                     std::isfinite(dd) && iu != i && id != i;
            if (!lateral_ok || !vertical_ok) {
                continue;
            }
            const Eigen::Vector3d center((static_cast<double>(x) - h.intrinsics.cx) * d /
                                             h.intrinsics.fx,
                                         (static_cast<double>(y) - h.intrinsics.cy) * d /
                                             h.intrinsics.fy,
                                         d);
            const Eigen::Vector3d right((static_cast<double>(x + 1) - h.intrinsics.cx) * dr /
                                            h.intrinsics.fx,
                                        (static_cast<double>(y) - h.intrinsics.cy) * dr /
                                            h.intrinsics.fy,
                                        dr);
            const Eigen::Vector3d left((static_cast<double>(x - 1) - h.intrinsics.cx) * dl /
                                           h.intrinsics.fx,
                                       (static_cast<double>(y) - h.intrinsics.cy) * dl /
                                           h.intrinsics.fy,
                                       dl);
            const Eigen::Vector3d down((static_cast<double>(x) - h.intrinsics.cx) * dd /
                                           h.intrinsics.fx,
                                       (static_cast<double>(y + 1) - h.intrinsics.cy) * dd /
                                           h.intrinsics.fy,
                                       dd);
            const Eigen::Vector3d up((static_cast<double>(x) - h.intrinsics.cx) * du /
                                         h.intrinsics.fx,
                                     (static_cast<double>(y - 1) - h.intrinsics.cy) * du /
                                         h.intrinsics.fy,
                                     du);
            Eigen::Vector3d n_cam = (right - left).cross(down - up);
            const double n_len = n_cam.norm();
            if (!(n_len > 1e-12)) {
                continue;
            }
            n_cam /= n_len;
            const Eigen::Vector3d world = r * center + t;
            sample_points_.push_back(world.x());
            sample_points_.push_back(world.y());
            sample_points_.push_back(world.z());
            const Eigen::Vector3d n_world = r * n_cam;
            sample_normals_.push_back(n_world.x());
            sample_normals_.push_back(n_world.y());
            sample_normals_.push_back(n_world.z());
            sample_depths_.push_back(depth_scratch_[i]);
            stride_map_[static_cast<std::size_t>(gy) * cols + gx] = depth_scratch_[i];
            grid_rows.push_back(gy);
            grid_cols.push_back(gx);
        }
    }
    const std::size_t samples = sample_points_.size() / 3;
    fg_samples.clear();

    // Foreground gate: needs a long-baseline reference with the same grid
    // layout.
    const bool can_gate = !ref_gate_depth_.empty() &&
                          ref_gate_depth_.size() == stride_map_.size();
    if (!can_gate) {
        fg_samples.resize(samples);
        for (std::size_t i = 0; i < samples; ++i) {
            fg_samples[i] = i;
        }
        return;
    }
    const double med = median_valid_depth();
    const double thresh =
        std::max(config_.fg_depth_min_m, config_.fg_depth_ratio * med);
    const std::int64_t icols = static_cast<std::int64_t>(cols);
    const std::int64_t irows = static_cast<std::int64_t>(rows);
    for (std::size_t s = 0; s < samples; ++s) {
        const std::int64_t gy = grid_rows[s];
        const std::int64_t gx = grid_cols[s];
        bool moved = false;
        for (std::int64_t dg = -static_cast<std::int64_t>(kFgNeighborhood);
             dg <= static_cast<std::int64_t>(kFgNeighborhood) && !moved; ++dg) {
            for (std::int64_t dgx = -static_cast<std::int64_t>(kFgNeighborhood);
                 dgx <= static_cast<std::int64_t>(kFgNeighborhood) && !moved; ++dgx) {
                const std::int64_t ny = gy + dg;
                const std::int64_t nx = gx + dgx;
                if (ny < 0 || nx < 0 || ny >= irows || nx >= icols) {
                    continue;
                }
                const float ref_d =
                    ref_gate_depth_[static_cast<std::size_t>(ny) * cols +
                                    static_cast<std::size_t>(nx)];
                if (!std::isfinite(ref_d)) {
                    // No reference depth here: newly observed region counts
                    // as foreground (the object rotating into view).
                    moved = true;
                    break;
                }
                const double diff =
                    std::fabs(static_cast<double>(sample_depths_[s]) -
                              static_cast<double>(ref_d));
                if (diff >= thresh) {
                    moved = true;
                }
            }
        }
        // Near-vertical surfaces (tables, floors) cannot constrain a
        // rotation around +Y; excluding them keeps the foreground set on
        // the object even when the object sits on a supporting surface.
        if (moved && std::fabs(static_cast<double>(sample_normals_[s * 3 + 1])) <
                         kFgMaxNormalY) {
            fg_samples.push_back(s);
        }
    }
}

double TurntableStage::median_valid_depth() const {
    std::vector<double> depths(sample_depths_.begin(), sample_depths_.end());
    if (depths.empty()) {
        return 0.0;
    }
    const std::size_t mid = depths.size() / 2;
    std::nth_element(depths.begin(), depths.begin() + static_cast<std::ptrdiff_t>(mid),
                     depths.end());
    return depths[mid];
}

// Estimates the object rotation for the buffered CDF2 frame, emits it with
// the virtual pose or drops it.
Result<void, Error> TurntableStage::process_frame() {
    auto header = peek_frame_header(pending_.data(), pending_.size());
    if (!header) {
        return make_unexpected(header.error());
    }
    const geometry::DepthFrameHeader& h = header.value();
    ++frames_in_;

    if (!config_.enabled) {
        output_.insert(output_.end(), pending_.begin(), pending_.end());
        ++frames_emitted_;
        pending_.clear();
        current_frame_size_ = 0;
        return {};
    }

    const std::size_t pixels =
        static_cast<std::size_t>(h.width) * static_cast<std::size_t>(h.height);
    depth_scratch_.resize(pixels);
    std::memcpy(depth_scratch_.data(), pending_.data() + kFrameHeaderBytes,
                pixels * sizeof(float));

    std::vector<std::size_t> fg_samples;
    sample_frame(fg_samples);
    const std::size_t samples = sample_points_.size() / 3;
    const std::size_t fg_count = fg_samples.size();

    // Long-baseline gate reference: seeded on the first measurable frame,
    // then refreshed every config_.gate_ref_interval frames. Refreshing on
    // the CURRENT stride layout also re-anchors the gate after scale drift.
    if (fg_count != 0 || samples != 0) {
        ++gate_frames_;
        if (ref_gate_depth_.empty() || ref_gate_depth_.size() != stride_map_.size() ||
            gate_frames_ >= config_.gate_ref_interval) {
            ref_gate_depth_ = stride_map_;
            gate_frames_ = 0;
        }
    } else {
        gate_frames_ = 0;
    }

    if (samples < kMinPairs || fg_count < kMinPairs) {
        if (!has_ref_) {
            output_.insert(output_.end(), pending_.begin(), pending_.end());
            ++frames_emitted_;
            pending_.clear();
            current_frame_size_ = 0;
            return {};
        }
        // Unmeasurable frame: counts as a skip but still honors the
        // max_skip_frames fallback emission so a stalled gate never freezes
        // the preview (theta = 0 keeps the accumulated motion untouched).
        const bool emit = config_.max_skip_frames != 0 &&
                          skip_count_ + 1 >= config_.max_skip_frames;
        ++skip_count_;
        if (!emit) {
            pending_.clear();
            current_frame_size_ = 0;
            return {};
        }
        // Emit with the current accumulated motion (no new step).
        const Eigen::Matrix4d t_real = h.camera_pose.matrix();
        const double sin_a = std::sin(acc_angle_);
        const double cos_a = std::cos(acc_angle_);
        Eigen::Matrix4d v = Eigen::Matrix4d::Identity();
        v(0, 0) = cos_a;
        v(0, 2) = sin_a;
        v(2, 0) = -sin_a;
        v(2, 2) = cos_a;
        const Eigen::Vector2d p(pivot_[0], pivot_[2]);
        const Eigen::Vector2d offset = rot_y_xz(-p, sin_a, cos_a) + p +
                                       Eigen::Vector2d(acc_ux_, acc_uz_);
        v(0, 3) = offset.x();
        v(2, 3) = offset.y();
        const Eigen::Matrix4d virt = v * t_real;
        const Eigen::Quaterniond q(Eigen::Matrix3d(virt.block<3, 3>(0, 0)));
        std::uint8_t* out = pending_.data();
        wr_f64le(out + 72, q.x());
        wr_f64le(out + 80, q.y());
        wr_f64le(out + 88, q.z());
        wr_f64le(out + 96, q.w());
        wr_f64le(out + 104, virt(0, 3));
        wr_f64le(out + 112, virt(1, 3));
        wr_f64le(out + 120, virt(2, 3));
        output_.insert(output_.end(), pending_.begin(), pending_.end());
        ++frames_emitted_;
        skip_count_ = 0;
        pending_.clear();
        current_frame_size_ = 0;
        return {};
    }

    if (!has_ref_) {
        Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
        for (std::size_t i = 0; i < samples; ++i) {
            centroid += Eigen::Vector2d(sample_points_[i * 3 + 0], sample_points_[i * 3 + 2]);
        }
        centroid /= static_cast<double>(samples);
        pivot_[0] = centroid.x();
        pivot_[1] = 0.0;
        pivot_[2] = centroid.y();
        has_pivot_ = true;
        ref_points_ = sample_points_;
        ref_normals_ = sample_normals_;
        has_ref_ = true;
        acc_angle_ = 0.0;
        acc_ux_ = 0.0;
        acc_uz_ = 0.0;
        angle_since_emit_ = 0.0;
        skip_count_ = 0;
        reject_streak_ = 0;
        output_.insert(output_.end(), pending_.begin(), pending_.end());
        ++frames_emitted_;
        pending_.clear();
        current_frame_size_ = 0;
        return {};
    }

    double theta = 0.0;
    double ux = 0.0;
    double uz = 0.0;
    bool measured = false;
    if (has_ref_ && fg_count >= kMinPairs) {
        measured = estimate_step(fg_samples, theta, ux, uz);
        if (!measured) {
            // The pairs could not constrain the motion: zero step, the
            // frame counts as a skip below.
            theta = 0.0;
            ux = 0.0;
            uz = 0.0;
        }
    }
    if (measured && std::fabs(theta) > config_.max_step_rad) {
        ++frames_rejected_;
        ++reject_streak_;
        if (reject_streak_ >= kMaxRejectStreak) {
            // Give up: treat the object as static from this frame on. Re-key
            // without applying the untrusted motion; the next steps measure
            // against the fresh keyframe.
            ref_points_ = sample_points_;
            ref_normals_ = sample_normals_;
            angle_since_emit_ = 0.0;
            skip_count_ = 0;
            reject_streak_ = 0;
        }
        pending_.clear();
        current_frame_size_ = 0;
        return {};
    }
    if (measured) {
        reject_streak_ = 0;
    }

    // Compose the virtual undo transform: V_k = X_k o V_j, X = SE2(theta, u)
    // around the pivot (u is applied after the rotation).
    const double sin_t = std::sin(theta);
    const double cos_t = std::cos(theta);
    const Eigen::Vector2d rotated_u = rot_y_xz(Eigen::Vector2d(acc_ux_, acc_uz_), sin_t, cos_t);
    acc_angle_ += theta;
    acc_ux_ = rotated_u.x() + ux;
    acc_uz_ = rotated_u.y() + uz;
    angle_since_emit_ += theta;
    ++skip_count_;

    const bool emit = std::fabs(angle_since_emit_) >= config_.min_step_rad ||
                      (config_.max_skip_frames != 0 && skip_count_ >= config_.max_skip_frames);
    if (!emit) {
        pending_.clear();
        current_frame_size_ = 0;
        return {};
    }

    // Pivot recentering: slide the rotation centre onto the current
    // foreground centroid (the rotating object once the gate matures) and
    // retranslate the accumulated motion so the virtual poses stay
    // pointwise identical: V_p'(w) = V_p(w) requires acc' = acc and
    // acc'_u = acc_u + (I - R(acc))(p' - p).
    if (measured && fg_count >= kMinPairs) {
        Eigen::Vector2d fg_centroid = Eigen::Vector2d::Zero();
        for (const std::size_t idx : fg_samples) {
            fg_centroid += Eigen::Vector2d(sample_points_[idx * 3 + 0],
                                           sample_points_[idx * 3 + 2]);
        }
        fg_centroid /= static_cast<double>(fg_samples.size());
        const double sin_acc = std::sin(acc_angle_);
        const double cos_acc = std::cos(acc_angle_);
        const Eigen::Vector2d dp(fg_centroid.x() - pivot_[0],
                                 fg_centroid.y() - pivot_[2]);
        const Eigen::Vector2d shift = dp - rot_y_xz(dp, sin_acc, cos_acc);
        acc_ux_ += shift.x();
        acc_uz_ += shift.y();
        pivot_[0] = fg_centroid.x();
        pivot_[2] = fg_centroid.y();
        has_pivot_ = true;
    }

    // Virtual pose: V o T_real, V = pivot + Ry(acc) (x - pivot) + acc_u.
    const Eigen::Matrix4d t_real = h.camera_pose.matrix();
    const double sin_a = std::sin(acc_angle_);
    const double cos_a = std::cos(acc_angle_);
    Eigen::Matrix4d v = Eigen::Matrix4d::Identity();
    v(0, 0) = cos_a;
    v(0, 2) = sin_a;
    v(2, 0) = -sin_a;
    v(2, 2) = cos_a;
    const Eigen::Vector2d p(pivot_[0], pivot_[2]);
    const Eigen::Vector2d offset = rot_y_xz(-p, sin_a, cos_a) + p +
                                   Eigen::Vector2d(acc_ux_, acc_uz_);
    v(0, 3) = offset.x();
    v(2, 3) = offset.y();
    const Eigen::Matrix4d virt = v * t_real;
    const Eigen::Quaterniond q(Eigen::Matrix3d(virt.block<3, 3>(0, 0)));

    std::uint8_t* out = pending_.data();
    wr_f64le(out + 72, q.x());
    wr_f64le(out + 80, q.y());
    wr_f64le(out + 88, q.z());
    wr_f64le(out + 96, q.w());
    wr_f64le(out + 104, virt(0, 3));
    wr_f64le(out + 112, virt(1, 3));
    wr_f64le(out + 120, virt(2, 3));
    output_.insert(output_.end(), pending_.begin(), pending_.end());
    ++frames_emitted_;
    skip_count_ = 0;
    angle_since_emit_ = 0.0;
    ref_points_ = sample_points_;
    ref_normals_ = sample_normals_;
    pending_.clear();
    current_frame_size_ = 0;
    return {};
}

// Point-to-plane SE2(around +Y through the pivot) ICP against the keyframe
// samples, restricted to the foreground (rotating object) indices: three
// matching passes, Tukey weights, damped Gauss-Newton on (theta, ux, uz).
// False when the pairs cannot constrain the motion.
bool TurntableStage::estimate_step(const std::vector<std::size_t>& fg_indices,
                                   double& theta_out, double& ux_out, double& uz_out) {
    const std::size_t n = fg_indices.size();
    const std::size_t m = ref_points_.size() / 3;
    if (n == 0 || m == 0) {
        return false;
    }
    const double max_corr2 = config_.max_corr_m * config_.max_corr_m;

    double theta = 0.0;
    double ux = 0.0;
    double uz = 0.0;
    bool have_pairs = false;
    std::size_t pair_count = 0;
    double rot_info = 0.0;

    for (int iter = 0; iter < 4; ++iter) {
        // Coarse-to-fine IRLS: the first pass weighs residuals up to the
        // matching radius (quadratic-dominated, keeps the global alignment
        // direction when the object rotated far); later passes tighten to
        // the robust scale for precision.
        const double tukey_scale =
            iter == 0 ? std::max(config_.max_corr_m, kTukeyScaleM) : kTukeyScaleM;
        // Current transformed samples.
        const double s = std::sin(theta);
        const double c = std::cos(theta);
        cur_points_.resize(n * 3);
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t src = fg_indices[i] * 3;
            const Eigen::Vector2d xz(sample_points_[src + 0] - pivot_[0],
                                     sample_points_[src + 2] - pivot_[2]);
            const Eigen::Vector2d rxz = rot_y_xz(xz, s, c);
            cur_points_[i * 3 + 0] = pivot_[0] + rxz.x() + ux;
            cur_points_[i * 3 + 1] = sample_points_[src + 1];
            cur_points_[i * 3 + 2] = pivot_[2] + rxz.y() + uz;
        }

        Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
        Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
        pair_count = 0;
        rot_info = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const double px = cur_points_[i * 3 + 0];
            const double py = cur_points_[i * 3 + 1];
            const double pz = cur_points_[i * 3 + 2];
            std::size_t best = m;
            double best_d2 = max_corr2;
            for (std::size_t j = 0; j < m; ++j) {
                const double dx = px - ref_points_[j * 3 + 0];
                const double dy = py - ref_points_[j * 3 + 1];
                const double dz = pz - ref_points_[j * 3 + 2];
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best = j;
                }
            }
            if (best == m) {
                continue;
            }
            const double nx = ref_normals_[best * 3 + 0];
            const double ny = ref_normals_[best * 3 + 1];
            const double nz = ref_normals_[best * 3 + 2];
            const double e = nx * (px - ref_points_[best * 3 + 0]) +
                             ny * (py - ref_points_[best * 3 + 1]) +
                             nz * (pz - ref_points_[best * 3 + 2]);
            const double a = e / tukey_scale;
            if (a * a >= 1.0) {
                continue;
            }
            const double w = (1.0 - a * a) * (1.0 - a * a);
            const double vx = px - pivot_[0];
            const double vz = pz - pivot_[2];
            const double j_theta = nx * (-s * vx + c * vz) + nz * (-c * vx - s * vz);
            const Eigen::Vector3d j_row(j_theta, nx, nz);
            hessian += w * (j_row * j_row.transpose());
            gradient += w * j_row * e;
            rot_info += w * j_theta * j_theta;
            ++pair_count;
        }
        if (pair_count < kMinPairs) {
            return false;
        }
        have_pairs = true;
        // Per-axis Tikhonov prior on the nuisance translation only: on
        // flat/symmetric patches a translation direction can be
        // unobservable (its Hessian diagonal collapses to noise) and an
        // undamped solve amplifies the noise into a bogus step. The
        // rotation is never damped: its curvature stays data-dominated and
        // a trace-based prior would shrink the measured angle.
        hessian(1, 1) *= 1.0 + kTranslationPrior;
        hessian(2, 2) *= 1.0 + kTranslationPrior;
        const Eigen::Vector3d delta =
            -(hessian + Eigen::Matrix3d::Identity() * kDamping).ldlt().solve(gradient);
        if (!delta.allFinite()) {
            return false;
        }
        const double dtheta = std::clamp(delta.x(), -config_.max_step_rad, config_.max_step_rad);
        const double dux = std::clamp(delta.y(), -config_.max_corr_m, config_.max_corr_m);
        const double duz = std::clamp(delta.z(), -config_.max_corr_m, config_.max_corr_m);
        // Compose the step into the current motion the same way the
        // accumulator does (u_new = R(dtheta) u + du): a GN increment around
        // the current guess keeps the motion a proper SE2 transform at every
        // iteration, instead of cropping a correct large ux by the clamp.
        const double ds = std::sin(dtheta);
        const double dc = std::cos(dtheta);
        const Eigen::Vector2d rotated_u = rot_y_xz(Eigen::Vector2d(ux, uz), ds, dc);
        ux = rotated_u.x() + dux;
        uz = rotated_u.y() + duz;
        theta += dtheta;
        if (std::fabs(dtheta) < 1e-7 && std::fabs(dux) < 1e-7 && std::fabs(duz) < 1e-7) {
            break;
        }
    }
    if (!have_pairs || pair_count < kMinPairs || !(rot_info > kMinRotInfo)) {
        return false;
    }
    theta_out = theta;
    ux_out = ux;
    uz_out = uz;
    return true;
}

Result<void, Error> TurntableStage::on_pause(pipeline::CheckpointWriter& writer) {
    const std::uint64_t ref_points_count = static_cast<std::uint64_t>(ref_points_.size() / 3);
    const std::uint64_t ref_normals_count = static_cast<std::uint64_t>(ref_normals_.size() / 3);
    const std::uint64_t ref_depth_count = static_cast<std::uint64_t>(ref_gate_depth_.size());
    const std::uint64_t pending_count = static_cast<std::uint64_t>(pending_.size());
    const std::uint64_t output_count = static_cast<std::uint64_t>(output_.size());
    const std::uint8_t has_ref = has_ref_ ? 1u : 0u;
    const std::uint8_t has_pivot = has_pivot_ ? 1u : 0u;

    auto w0 = writer.write_bytes(kStateMarker.data(), kStateMarker.size());
    if (!w0) return w0;
    auto w1 = writer.write_pod(kStateVersion);
    if (!w1) return w1;
    auto w2 = writer.write_pod(config_);
    if (!w2) return w2;
    auto w3 = writer.write_pod(frames_in_);
    if (!w3) return w3;
    auto w4 = writer.write_pod(frames_emitted_);
    if (!w4) return w4;
    auto w5 = writer.write_pod(frames_rejected_);
    if (!w5) return w5;
    auto w6 = writer.write_pod(has_ref);
    if (!w6) return w6;
    auto w7 = writer.write_pod(has_pivot);
    if (!w7) return w7;
    auto w8 = writer.write_pod(ref_points_count);
    if (!w8) return w8;
    auto w9 = writer.write_pod(ref_normals_count);
    if (!w9) return w9;
    auto w9b = writer.write_pod(ref_depth_count);
    if (!w9b) return w9b;
    auto w10 = writer.write_pod(pivot_[0]);
    if (!w10) return w10;
    auto w11 = writer.write_pod(pivot_[1]);
    if (!w11) return w11;
    auto w12 = writer.write_pod(pivot_[2]);
    if (!w12) return w12;
    auto w13 = writer.write_pod(acc_angle_);
    if (!w13) return w13;
    auto w14 = writer.write_pod(acc_ux_);
    if (!w14) return w14;
    auto w15 = writer.write_pod(acc_uz_);
    if (!w15) return w15;
    auto w16 = writer.write_pod(angle_since_emit_);
    if (!w16) return w16;
    auto w17 = writer.write_pod(skip_count_);
    if (!w17) return w17;
    auto w18 = writer.write_pod(reject_streak_);
    if (!w18) return w18;
    auto w19 = writer.write_pod(pending_count);
    if (!w19) return w19;
    auto w20 = writer.write_pod(output_count);
    if (!w20) return w20;

    if (ref_points_count != 0) {
        auto wp = writer.write_bytes(ref_points_.data(), ref_points_.size() * sizeof(double));
        if (!wp) return wp;
    }
    if (ref_normals_count != 0) {
        auto wn = writer.write_bytes(ref_normals_.data(), ref_normals_.size() * sizeof(double));
        if (!wn) return wn;
    }
    if (ref_depth_count != 0) {
        auto wd =
            writer.write_bytes(ref_gate_depth_.data(), ref_gate_depth_.size() * sizeof(float));
        if (!wd) return wd;
    }
    if (pending_count != 0) {
        auto wp = writer.write_bytes(pending_.data(), pending_.size());
        if (!wp) return wp;
    }
    if (output_count != 0) {
        auto wo = writer.write_bytes(output_.data(), output_.size());
        if (!wo) return wo;
    }
    return {};
}

Result<void, Error> TurntableStage::on_resume(pipeline::CheckpointReader& reader) {
    std::array<std::uint8_t, 4> marker{};
    std::uint32_t version = 0;
    TurntableConfig stored_config{};
    std::uint32_t frames_in = 0;
    std::uint32_t frames_emitted = 0;
    std::uint32_t frames_rejected = 0;
    std::uint8_t has_ref = 0;
    std::uint8_t has_pivot = 0;
    std::uint64_t ref_points_count = 0;
    std::uint64_t ref_normals_count = 0;
    std::uint64_t ref_depth_count = 0;
    double px = 0.0;
    double py = 0.0;
    double pz = 0.0;
    double acc_angle = 0.0;
    double acc_ux = 0.0;
    double acc_uz = 0.0;
    double angle_since_emit = 0.0;
    std::uint32_t skip_count = 0;
    std::uint32_t reject_streak = 0;
    std::uint64_t pending_count = 0;
    std::uint64_t output_count = 0;

    auto r1 = reader.read_bytes(marker.data(), marker.size());
    if (!r1) return r1;
    auto r2 = reader.read_pod(version);
    if (!r2) return r2;
    auto r3 = reader.read_pod(stored_config);
    if (!r3) return r3;
    auto r4 = reader.read_pod(frames_in);
    if (!r4) return r4;
    auto r5 = reader.read_pod(frames_emitted);
    if (!r5) return r5;
    auto r6 = reader.read_pod(frames_rejected);
    if (!r6) return r6;
    auto r7 = reader.read_pod(has_ref);
    if (!r7) return r7;
    auto r8 = reader.read_pod(has_pivot);
    if (!r8) return r8;
    auto r9 = reader.read_pod(ref_points_count);
    if (!r9) return r9;
    auto r10 = reader.read_pod(ref_normals_count);
    if (!r10) return r10;
    auto r10b = reader.read_pod(ref_depth_count);
    if (!r10b) return r10b;
    auto r11 = reader.read_pod(px);
    if (!r11) return r11;
    auto r12 = reader.read_pod(py);
    if (!r12) return r12;
    auto r13 = reader.read_pod(pz);
    if (!r13) return r13;
    auto r14 = reader.read_pod(acc_angle);
    if (!r14) return r14;
    auto r15 = reader.read_pod(acc_ux);
    if (!r15) return r15;
    auto r16 = reader.read_pod(acc_uz);
    if (!r16) return r16;
    auto r17 = reader.read_pod(angle_since_emit);
    if (!r17) return r17;
    auto r18 = reader.read_pod(skip_count);
    if (!r18) return r18;
    auto r19 = reader.read_pod(reject_streak);
    if (!r19) return r19;
    auto r20 = reader.read_pod(pending_count);
    if (!r20) return r20;
    auto r21 = reader.read_pod(output_count);
    if (!r21) return r21;

    if (std::memcmp(marker.data(), kStateMarker.data(), marker.size()) != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 20});
    }
    if (version != kStateVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 21});
    }
    if (ref_points_count > kMaxRefSamples || ref_normals_count > kMaxRefSamples ||
        ref_points_count != ref_normals_count || ref_depth_count > kMaxRefSamples ||
        pending_count > kMaxPendingBytes || output_count > kMaxOutputBytes) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 22});
    }

    std::vector<double> ref_points(static_cast<std::size_t>(ref_points_count) * 3);
    std::vector<double> ref_normals(static_cast<std::size_t>(ref_normals_count) * 3);
    if (ref_points_count != 0) {
        auto rp = reader.read_bytes(ref_points.data(), ref_points.size() * sizeof(double));
        if (!rp) return rp;
        auto rn = reader.read_bytes(ref_normals.data(), ref_normals.size() * sizeof(double));
        if (!rn) return rn;
    }
    std::vector<float> ref_depths(static_cast<std::size_t>(ref_depth_count));
    if (ref_depth_count != 0) {
        auto rd = reader.read_bytes(ref_depths.data(), ref_depths.size() * sizeof(float));
        if (!rd) return rd;
    }
    std::vector<std::uint8_t> pending(static_cast<std::size_t>(pending_count));
    if (pending_count != 0) {
        auto rp = reader.read_bytes(pending.data(), pending.size());
        if (!rp) return rp;
    }
    std::vector<std::uint8_t> output(static_cast<std::size_t>(output_count));
    if (output_count != 0) {
        auto ro = reader.read_bytes(output.data(), output.size());
        if (!ro) return ro;
    }

    config_ = sanitize(stored_config);
    frames_in_ = frames_in;
    frames_emitted_ = frames_emitted;
    frames_rejected_ = frames_rejected;
    has_ref_ = has_ref != 0;
    has_pivot_ = has_pivot != 0;
    pivot_[0] = px;
    pivot_[1] = py;
    pivot_[2] = pz;
    acc_angle_ = acc_angle;
    acc_ux_ = acc_ux;
    acc_uz_ = acc_uz;
    angle_since_emit_ = angle_since_emit;
    skip_count_ = skip_count;
    reject_streak_ = reject_streak;
    ref_points_ = std::move(ref_points);
    ref_normals_ = std::move(ref_normals);
    ref_gate_depth_ = std::move(ref_depths);
    pending_ = std::move(pending);
    output_ = std::move(output);
    current_frame_size_ = 0;
    if (pending_.size() >= kFrameHeaderBytes) {
        auto header = peek_frame_header(pending_.data(), pending_.size());
        if (!header) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 23});
        }
        current_frame_size_ = frame_bytes_size(DepthFrame{header.value(), nullptr, 0});
        if (current_frame_size_ < pending_.size()) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 24});
        }
    }
    return {};
}

}  // namespace capture
}  // namespace camlidar
