#include "camlidar/capture/DepthFilterStage.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

namespace {

// CDF3 layout: the CDF2 128-byte header with offset 28 (reserved in CDF2)
// repurposed for flags; planes follow the depth plane.
constexpr std::size_t kFlagsOffset = 28;
constexpr std::uint32_t kFlagHasConfidence = 1u << 0;
constexpr std::uint32_t kFlagTrackingShift = 8;
constexpr std::uint32_t kFlagTrackingMask = 0xFFu << kFlagTrackingShift;

void wr_u32le(std::uint8_t* out, std::uint32_t v) noexcept {
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

std::uint32_t rd_u32le(const std::uint8_t* in) noexcept {
    std::uint32_t v = 0;
    for (int i = 0; i < 4; ++i) {
        v |= static_cast<std::uint32_t>(in[i]) << (8 * i);
    }
    return v;
}

std::uint64_t rd_u64le(const std::uint8_t* in) noexcept {
    std::uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<std::uint64_t>(in[i]) << (8 * i);
    }
    return v;
}

float rd_f32le(const std::uint8_t* in) noexcept {
    const std::uint32_t bits = rd_u32le(in);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

double rd_f64le(const std::uint8_t* in) noexcept {
    const std::uint64_t bits = rd_u64le(in);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

// CDF3 headers share the CDF2 field layout but carry the "DFC1" magic, so
// peek_frame_header (which validates "CDF2") cannot parse them; decode the
// fields directly.
Result<Cdf3Header, Error> decode_cdf3_header(const std::uint8_t* data) noexcept {
    Cdf3Header out;
    out.header.width = rd_u32le(data + 4);
    out.header.height = rd_u32le(data + 8);
    out.header.depth_scale = rd_f32le(data + 12);
    out.header.timestamp_ns = rd_u64le(data + 16);
    const std::int32_t tag = static_cast<std::int32_t>(rd_u32le(data + 24));
    out.header.source = static_cast<geometry::DepthSource>(tag);

    out.header.intrinsics.fx = rd_f64le(data + 32);
    out.header.intrinsics.fy = rd_f64le(data + 40);
    out.header.intrinsics.cx = rd_f64le(data + 48);
    out.header.intrinsics.cy = rd_f64le(data + 56);
    out.header.intrinsics.width = rd_u32le(data + 64);
    out.header.intrinsics.height = rd_u32le(data + 68);

    Eigen::Quaterniond& q = out.header.camera_pose.rotation;
    q.x() = rd_f64le(data + 72);
    q.y() = rd_f64le(data + 80);
    q.z() = rd_f64le(data + 88);
    q.w() = rd_f64le(data + 96);
    out.header.camera_pose.translation.x() = rd_f64le(data + 104);
    out.header.camera_pose.translation.y() = rd_f64le(data + 112);
    out.header.camera_pose.translation.z() = rd_f64le(data + 120);

    const std::uint32_t flags = rd_u32le(data + kFlagsOffset);
    out.has_confidence = (flags & kFlagHasConfidence) != 0;
    out.tracking = static_cast<TrackingState>((flags & kFlagTrackingMask) >> kFlagTrackingShift);

    if (out.header.width == 0 || out.header.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    return out;
}

double translation_speed_mps(const Eigen::Vector3d& prev, double prev_ts,
                             const Eigen::Vector3d& cur, double cur_ts) noexcept {
    const double dt = cur_ts - prev_ts;
    if (!(dt > 0.0)) {
        return 0.0;
    }
    const Eigen::Vector3d delta = cur - prev;
    return delta.norm() / dt;
}

void sanitize_config(DepthFilterConfig& config) noexcept {
    if (!(config.min_dist >= 0.0f)) {
        config.min_dist = 0.2f;
    }
    if (!(config.max_dist > config.min_dist)) {
        config.max_dist = 1.5f;
    }
    if (!(config.flying_pixel_abs_m >= 0.0f)) {
        config.flying_pixel_abs_m = 0.05f;
    }
    if (!(config.flying_pixel_rel >= 0.0f)) {
        config.flying_pixel_rel = 0.02f;
    }
    if (!(config.temporal_max_speed_mps > 0.0f)) {
        config.temporal_max_speed_mps = 0.5f;
    }
    if (!(config.temporal_max_translation_m >= 0.0f)) {
        config.temporal_max_translation_m = 0.002f;
    }
    if (!(config.temporal_max_rotation_rad >= 0.0f)) {
        config.temporal_max_rotation_rad = 0.0035f;
    }
    if (!(config.max_camera_speed_mps > 0.0f)) {
        config.max_camera_speed_mps = 2.0f;
    }
}

constexpr const char* kKernelRangeConf = "camlidar.depth_range_conf";
constexpr const char* kKernelFlyPx = "camlidar.depth_flypx";

// Scalars: [0]=min_dist [1]=max_dist [2]=min_confidence [3]=range_enabled
// [4]=confidence_enabled.
// Buffers: [0]=depth f32 in/out (gated pixels -> NaN), [1]=confidence u8,
// [2]=validity mask u8 in/out (0 = already dropped). work_items = pixels.
Result<void, Error> depth_range_conf_kernel(const compute::KernelLaunch& launch,
                                            const compute::CpuBufferView* buffers,
                                            std::uint32_t buffer_count) {
    if (buffer_count != 3 || launch.work_items == 0 || launch.scalar_count < 5) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    auto* depth = static_cast<float*>(buffers[0].data);
    const auto* conf = static_cast<const std::uint8_t*>(buffers[1].data);
    auto* mask = static_cast<std::uint8_t*>(buffers[2].data);
    if (buffers[0].size_bytes < static_cast<std::size_t>(launch.work_items) * sizeof(float) ||
        buffers[1].size_bytes < launch.work_items ||
        buffers[2].size_bytes < launch.work_items) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const float min_d = launch.scalars[0].as.f32;
    const float max_d = launch.scalars[1].as.f32;
    const std::uint8_t min_conf = static_cast<std::uint8_t>(launch.scalars[2].as.u32);
    const bool range_on = launch.scalars[3].as.u32 != 0;
    const bool conf_on = launch.scalars[4].as.u32 != 0;

    for (std::uint32_t i = 0; i < launch.work_items; ++i) {
        const float d = depth[i];
        bool keep = mask[i] != 0 && std::isfinite(d);
        if (keep && range_on) {
            keep = d >= min_d && d <= max_d;
        }
        if (keep && conf_on) {
            keep = conf[i] >= min_conf;
        }
        if (keep) {
            mask[i] = 1;
        } else {
            depth[i] = std::numeric_limits<float>::quiet_NaN();
            mask[i] = 0;
        }
    }
    return {};
}

// Flying-pixel guard: drop the pixel when |d - n| > max(abs_m, rel*d) for
// any in-image 4-neighbour n that is finite and non-zero (holes and NaN
// neighbours are skipped, borders use only in-image neighbours). Reads the
// gated plane, so it must run after depth_range_conf.
// Scalars: [0]=abs_m [1]=rel [2]=width [3]=height. Buffers [0]=depth
// (mutated), [1]=mask (mutated). work_items = width*height.
Result<void, Error> depth_flypx_kernel(const compute::KernelLaunch& launch,
                                       const compute::CpuBufferView* buffers,
                                       std::uint32_t buffer_count) {
    if (buffer_count != 2 || launch.work_items == 0 || launch.scalar_count < 4) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    auto* depth = static_cast<float*>(buffers[0].data);
    auto* mask = static_cast<std::uint8_t*>(buffers[1].data);
    if (buffers[0].size_bytes < static_cast<std::size_t>(launch.work_items) * sizeof(float) ||
        buffers[1].size_bytes < launch.work_items) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const float abs_m = launch.scalars[0].as.f32;
    const float rel = launch.scalars[1].as.f32;
    const std::uint32_t width = launch.scalars[2].as.u32;
    const std::uint32_t height = launch.scalars[3].as.u32;
    if (width == 0 || height == 0 ||
        static_cast<std::uint64_t>(width) * height != launch.work_items) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }

    // Two-pass: mark first (verdicts from input depths), apply second.
    for (std::uint32_t i = 0; i < launch.work_items; ++i) {
        if (mask[i] == 0) {
            continue;
        }
        const float d = depth[i];
        if (!std::isfinite(d)) {
            continue;
        }
        const float thr = std::max(abs_m, rel * d);
        const std::uint32_t x = i % width;
        const std::uint32_t y = i / width;
        bool drop = false;
        if (x > 0) {
            const float n = depth[i - 1];
            drop = drop || (std::isfinite(n) && n != 0.0f && std::fabs(n - d) > thr);
        }
        if (x + 1 < width) {
            const float n = depth[i + 1];
            drop = drop || (std::isfinite(n) && n != 0.0f && std::fabs(n - d) > thr);
        }
        if (y > 0) {
            const float n = depth[i - width];
            drop = drop || (std::isfinite(n) && n != 0.0f && std::fabs(n - d) > thr);
        }
        if (y + 1 < height) {
            const float n = depth[i + width];
            drop = drop || (std::isfinite(n) && n != 0.0f && std::fabs(n - d) > thr);
        }
        if (drop) {
            mask[i] = 2;  // marked, applied below
        }
    }
    for (std::uint32_t i = 0; i < launch.work_items; ++i) {
        if (mask[i] == 2) {
            depth[i] = std::numeric_limits<float>::quiet_NaN();
            mask[i] = 0;
        }
    }
    return {};
}

}  // namespace

std::size_t cdf3_bytes_size(std::uint32_t width, std::uint32_t height,
                            bool has_confidence) noexcept {
    return kFrameHeaderBytes +
           static_cast<std::size_t>(width) * height * (sizeof(float) + (has_confidence ? 1u : 0u));
}

Result<void, Error> encode_cdf3_bytes(const DepthFrame& frame,
                                      const std::uint8_t* confidence,
                                      TrackingState tracking,
                                      std::uint8_t* out,
                                      std::size_t out_size) noexcept {
    if (!frame.valid() || out == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const std::size_t needed = cdf3_bytes_size(frame.header.width, frame.header.height,
                                               confidence != nullptr);
    if (out_size < needed) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    // The canonical CDF2 encoder writes the shared 128-byte header and the
    // depth plane; patch magic and flags afterwards.
    auto encoded = encode_frame_bytes(frame, out, out_size);
    if (!encoded) {
        return encoded;
    }
    std::memcpy(out, kCdf3Magic.data(), kCdf3Magic.size());
    const std::uint32_t flags =
        (confidence != nullptr ? kFlagHasConfidence : 0u) |
        ((static_cast<std::uint32_t>(static_cast<std::uint8_t>(tracking)) << kFlagTrackingShift) &
         kFlagTrackingMask);
    wr_u32le(out + kFlagsOffset, flags);

    const std::size_t pixels =
        static_cast<std::size_t>(frame.header.width) * frame.header.height;
    if (confidence != nullptr) {
        std::memcpy(out + kFrameHeaderBytes + pixels * sizeof(float), confidence, pixels);
    }
    return {};
}

Result<std::vector<std::uint8_t>, Error> encode_cdf3_bytes(
    const DepthFrame& frame, const std::uint8_t* confidence, TrackingState tracking) {
    std::vector<std::uint8_t> out(
        cdf3_bytes_size(frame.header.width, frame.header.height, confidence != nullptr));
    auto encoded = encode_cdf3_bytes(frame, confidence, tracking, out.data(), out.size());
    if (!encoded.is_ok()) {
        return make_unexpected(encoded.error());
    }
    return out;
}

Result<Cdf3Header, Error> peek_cdf3_header(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size < kFrameHeaderBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (std::memcmp(data, kCdf3Magic.data(), kCdf3Magic.size()) != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    return decode_cdf3_header(data);
}

DepthFilterStage::DepthFilterStage(DepthFilterConfig config) noexcept {
    sanitize_config(config);
    config_ = config;
    // Fresh backend: both names are free, the calls cannot fail.
    (void)backend_.register_kernel(kKernelRangeConf, &depth_range_conf_kernel);
    (void)backend_.register_kernel(kKernelFlyPx, &depth_flypx_kernel);
}

Result<void, Error> DepthFilterStage::register_reference_kernels(compute::CpuBackend& backend) {
    auto r0 = backend.register_kernel(kKernelRangeConf, &depth_range_conf_kernel);
    if (!r0) {
        return r0;
    }
    return backend.register_kernel(kKernelFlyPx, &depth_flypx_kernel);
}

Result<void, Error> DepthFilterStage::set_config(DepthFilterConfig config) noexcept {
    if (!(config.min_dist >= 0.0f) || !(config.max_dist > config.min_dist) ||
        !(config.flying_pixel_abs_m >= 0.0f) || !(config.flying_pixel_rel >= 0.0f) ||
        !(config.temporal_max_speed_mps > 0.0f) || !(config.max_camera_speed_mps > 0.0f) ||
        !(config.temporal_max_translation_m >= 0.0f) ||
        !(config.temporal_max_rotation_rad >= 0.0f)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    config_ = config;
    return {};
}

Result<void, Error> DepthFilterStage::set_max_dist(double max_dist) noexcept {
    if (!std::isfinite(max_dist) || max_dist < 0.0 ||
        static_cast<double>(config_.min_dist) >= max_dist) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    config_.max_dist = static_cast<float>(max_dist);
    return {};
}

Result<void, Error> DepthFilterStage::ensure_buffers(std::uint32_t width, std::uint32_t height) {
    if (buf_width_ == width && buf_height_ == height && buf_depth_ != compute::kInvalidBuffer) {
        return {};
    }
    if (buf_depth_ != compute::kInvalidBuffer) {
        backend_.destroy_buffer(buf_depth_);
        backend_.destroy_buffer(buf_conf_);
        backend_.destroy_buffer(buf_mask_);
        buf_depth_ = compute::kInvalidBuffer;
        buf_conf_ = compute::kInvalidBuffer;
        buf_mask_ = compute::kInvalidBuffer;
    }
    compute::BufferDesc desc;
    desc.size_bytes = static_cast<std::size_t>(width) * height * sizeof(float);
    auto b0 = backend_.create_buffer(desc);
    if (!b0) {
        return make_unexpected(b0.error());
    }
    desc.size_bytes = static_cast<std::size_t>(width) * height;
    auto b1 = backend_.create_buffer(desc);
    auto b2 = backend_.create_buffer(desc);
    if (!b1 || !b2) {
        if (b1) {
            backend_.destroy_buffer(b1.value());
        }
        if (b2) {
            backend_.destroy_buffer(b2.value());
        }
        backend_.destroy_buffer(b0.value());
        return make_unexpected(!b1 ? b1.error() : b2.error());
    }
    buf_depth_ = b0.value();
    buf_conf_ = b1.value();
    buf_mask_ = b2.value();
    buf_width_ = width;
    buf_height_ = height;
    return {};
}

Result<pipeline::StageStatus, Error> DepthFilterStage::process_chunk(pipeline::ChunkView chunk) {
    auto consumed = consume_bytes(chunk.data, chunk.size_bytes);
    if (!consumed) {
        return make_unexpected(consumed.error());
    }
    return pipeline::StageStatus::Completed;
}

Result<void, Error> DepthFilterStage::consume_bytes(const std::byte* data, std::size_t size) {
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
            auto header = peek_cdf3_header(pending_.data(), pending_.size());
            if (!header) {
                return make_unexpected(header.error());
            }
            current_frame_size_ = cdf3_bytes_size(header.value().header.width,
                                                  header.value().header.height,
                                                  header.value().has_confidence);
        }

        const std::size_t need = current_frame_size_ - pending_.size();
        const std::size_t take = std::min(size - offset, need);
        pending_.insert(pending_.end(),
                        reinterpret_cast<const std::uint8_t*>(data) + offset,
                        reinterpret_cast<const std::uint8_t*>(data) + offset + take);
        offset += take;

        if (pending_.size() < current_frame_size_) {
            return {};  // frame still incomplete
        }
        auto handled = process_frame();
        if (!handled) {
            return handled;
        }
        pending_.clear();
        current_frame_size_ = 0;
    }
    return {};
}

Result<void, Error> DepthFilterStage::process_frame() {
    auto sniff = peek_cdf3_header(pending_.data(), pending_.size());
    if (!sniff) {
        return make_unexpected(sniff.error());
    }
    const Cdf3Header cdf3 = sniff.value();
    const std::uint32_t width = cdf3.header.width;
    const std::uint32_t height = cdf3.header.height;
    const std::size_t pixels = static_cast<std::size_t>(width) * height;
    ++frames_in_;

    const double now_ts = static_cast<double>(cdf3.header.timestamp_ns) * 1e-9;
    const double speed =
        has_last_pose_
            ? translation_speed_mps(last_translation_,
                                    static_cast<double>(last_timestamp_ns_) * 1e-9,
                                    cdf3.header.camera_pose.translation, now_ts)
            : 0.0;

    // ---- Filter 5: frame gate (tracking health + camera speed). ----
    if (config_.frame_gate_enabled) {
        const bool tracking_ok = cdf3.tracking == TrackingState::Normal;
        const bool speed_ok =
            !has_last_pose_ || speed <= static_cast<double>(config_.max_camera_speed_mps);
        if (!tracking_ok || !speed_ok) {
            ++frames_gated_;
            // Gated frames carry untrusted pixels: drop the temporal
            // history, keep the motion baseline up to date.
            hist_count_ = 0;
            has_last_pose_ = true;
            last_timestamp_ns_ = cdf3.header.timestamp_ns;
            last_translation_ = cdf3.header.camera_pose.translation;
            last_rotation_ = cdf3.header.camera_pose.rotation;
            return {};
        }
    }

    // ---- Decode depth plane (+confidence plane when present). ----
    depth_raw_.resize(pixels);
    std::memcpy(depth_raw_.data(), pending_.data() + kFrameHeaderBytes, pixels * sizeof(float));
    const bool has_conf = cdf3.has_confidence;
    if (has_conf) {
        conf_.resize(pixels);
        std::memcpy(conf_.data(), pending_.data() + kFrameHeaderBytes + pixels * sizeof(float),
                    pixels);
    }

    // ---- Filter 4: temporal median over 3 raw frames (current + 2
    // previous). History always stores raw planes: no cascaded medians. ----
    bool medianed = false;
    if (config_.temporal_median_enabled) {
        const bool fast_motion =
            has_last_pose_ && speed > static_cast<double>(config_.temporal_max_speed_mps);
        // Per-pixel windows are only comparable from the same viewpoint.
        const bool viewpoint_moved =
            has_last_pose_ &&
            ((cdf3.header.camera_pose.translation - last_translation_).norm() >
                 static_cast<double>(config_.temporal_max_translation_m) ||
             last_rotation_.angularDistance(cdf3.header.camera_pose.rotation) >
                 static_cast<double>(config_.temporal_max_rotation_rad));
        if (fast_motion || viewpoint_moved) {
            hist_count_ = 0;  // bypass: no stable per-pixel window
        } else if (hist_width_ == width && hist_height_ == height && hist_count_ == 2) {
            depth_work_.resize(pixels);
            for (std::size_t i = 0; i < pixels; ++i) {
                const float a = depth_raw_[i];
                const float b = hist_[0][i];
                const float c = hist_[1][i];
                // NaN propagates: a corrupted pixel stays invalid.
                const float hi = std::max(std::max(a, b), c);
                const float lo = std::min(std::min(a, b), c);
                depth_work_[i] = a + b + c - hi - lo;
            }
            medianed = true;
        }
    }

    // ---- Push the raw plane into history. ----
    if (hist_width_ != width || hist_height_ != height) {
        hist_[0].assign(pixels, 0.0f);
        hist_[1].assign(pixels, 0.0f);
        hist_width_ = width;
        hist_height_ = height;
        hist_count_ = 0;
    }
    if (hist_count_ == 2) {
        std::swap(hist_[0], hist_[1]);  // hist_[1] = previous frame
    }
    hist_[0] = depth_raw_;
    if (hist_count_ < 2) {
        ++hist_count_;
    }

    // ---- Filters 1-3 through the compute kernels. ----
    auto buffers_ready = ensure_buffers(width, height);
    if (!buffers_ready) {
        return buffers_ready;
    }
    filtered_depth_ = medianed ? depth_work_ : depth_raw_;
    mask_.assign(pixels, 1);

    auto u0 = backend_.upload(buf_depth_, filtered_depth_.data(), pixels * sizeof(float));
    if (!u0) {
        return make_unexpected(u0.error());
    }
    auto u1 = backend_.upload(buf_mask_, mask_.data(), pixels);
    if (!u1) {
        return make_unexpected(u1.error());
    }
    if (has_conf) {
        auto u2 = backend_.upload(buf_conf_, conf_.data(), pixels);
        if (!u2) {
            return make_unexpected(u2.error());
        }
    }

    compute::KernelLaunch launch;
    launch.buffers[0] = buf_depth_;
    launch.buffers[1] = buf_conf_;
    launch.buffers[2] = buf_mask_;
    launch.buffer_count = 3;
    launch.scalars[0] = compute::ScalarValue{compute::ScalarValue::Type::F32,
                                             {.f32 = config_.min_dist}};
    launch.scalars[1] = compute::ScalarValue{compute::ScalarValue::Type::F32,
                                             {.f32 = config_.max_dist}};
    launch.scalars[2] = compute::ScalarValue{compute::ScalarValue::Type::U32,
                                             {.u32 = config_.min_confidence}};
    launch.scalars[3] = compute::ScalarValue{
        compute::ScalarValue::Type::U32, {.u32 = config_.range_gate_enabled ? 1u : 0u}};
    launch.scalars[4] = compute::ScalarValue{
        compute::ScalarValue::Type::U32,
        {.u32 = (config_.confidence_gate_enabled && has_conf) ? 1u : 0u}};
    launch.scalar_count = 5;
    launch.work_items = static_cast<std::uint32_t>(pixels);

    auto r1 = backend_.dispatch(kKernelRangeConf, launch);
    if (!r1) {
        return make_unexpected(r1.error());
    }

    if (config_.flying_pixel_enabled) {
        launch.buffers[0] = buf_depth_;
        launch.buffers[1] = buf_mask_;
        launch.buffers[2] = compute::kInvalidBuffer;
        launch.buffer_count = 2;
        launch.scalars[0] = compute::ScalarValue{compute::ScalarValue::Type::F32,
                                                 {.f32 = config_.flying_pixel_abs_m}};
        launch.scalars[1] = compute::ScalarValue{compute::ScalarValue::Type::F32,
                                                 {.f32 = config_.flying_pixel_rel}};
        launch.scalars[2] =
            compute::ScalarValue{compute::ScalarValue::Type::U32, {.u32 = width}};
        launch.scalars[3] =
            compute::ScalarValue{compute::ScalarValue::Type::U32, {.u32 = height}};
        launch.scalar_count = 4;
        auto r2 = backend_.dispatch(kKernelFlyPx, launch);
        if (!r2) {
            return make_unexpected(r2.error());
        }
    }

    auto back = backend_.read_back(buf_depth_, filtered_depth_.data(), pixels * sizeof(float));
    if (!back) {
        return make_unexpected(back.error());
    }

    // ---- Emit canonical CDF2 with NaN where pixels were dropped. ----
    DepthFrame out_frame;
    out_frame.header = cdf3.header;
    out_frame.header.depth_scale = 1.0f;
    out_frame.depth_meters = filtered_depth_.data();
    out_frame.size_pixels = pixels;
    encode_scratch_.resize(frame_bytes_size(out_frame));
    auto encoded = encode_frame_bytes(out_frame, encode_scratch_.data(), encode_scratch_.size());
    if (!encoded) {
        return encoded;
    }
    output_.insert(output_.end(), encode_scratch_.begin(), encode_scratch_.end());
    ++frames_out_;

    has_last_pose_ = true;
    last_timestamp_ns_ = cdf3.header.timestamp_ns;
    last_translation_ = cdf3.header.camera_pose.translation;
    last_rotation_ = cdf3.header.camera_pose.rotation;
    return {};
}

Result<void, Error> DepthFilterStage::on_pause(pipeline::CheckpointWriter& writer) {
    // DFS1 stage state: config, counters, motion baseline, temporal history,
    // splitter state, accumulated output.
    const std::array<std::uint8_t, 4> kStateMarker = {'D', 'F', 'S', '1'};
    constexpr std::uint32_t kStateVersion = 2;  // 2: + baseline rotation

    const std::uint64_t pending_count = static_cast<std::uint64_t>(pending_.size());
    const std::uint64_t output_count = static_cast<std::uint64_t>(output_.size());
    const std::uint64_t hist_size = static_cast<std::uint64_t>(hist_width_) * hist_height_;
    const std::uint64_t tx = std::bit_cast<std::uint64_t>(last_translation_.x());
    const std::uint64_t ty = std::bit_cast<std::uint64_t>(last_translation_.y());
    const std::uint64_t tz = std::bit_cast<std::uint64_t>(last_translation_.z());

    auto w0 = writer.write_bytes(kStateMarker.data(), kStateMarker.size());
    if (!w0) return w0;
    auto w1 = writer.write_pod(kStateVersion);
    if (!w1) return w1;
    auto w2 = writer.write_pod(config_);
    if (!w2) return w2;
    auto w3 = writer.write_pod(frames_in_);
    if (!w3) return w3;
    auto w4 = writer.write_pod(frames_gated_);
    if (!w4) return w4;
    auto w5 = writer.write_pod(frames_out_);
    if (!w5) return w5;
    auto w6 = writer.write_pod(last_timestamp_ns_);
    if (!w6) return w6;
    const std::uint8_t has_pose = has_last_pose_ ? 1u : 0u;
    auto w7 = writer.write_pod(has_pose);
    if (!w7) return w7;
    auto w8 = writer.write_pod(tx);
    if (!w8) return w8;
    auto w9 = writer.write_pod(ty);
    if (!w9) return w9;
    auto w10 = writer.write_pod(tz);
    if (!w10) return w10;
    const std::array<double, 4> rot = {last_rotation_.x(), last_rotation_.y(),
                                       last_rotation_.z(), last_rotation_.w()};
    auto w10r = writer.write_bytes(rot.data(), sizeof(rot));
    if (!w10r) return w10r;
    auto w11 = writer.write_pod(hist_width_);
    if (!w11) return w11;
    auto w12 = writer.write_pod(hist_height_);
    if (!w12) return w12;
    auto w13 = writer.write_pod(hist_count_);
    if (!w13) return w13;
    auto w14 = writer.write_pod(pending_count);
    if (!w14) return w14;
    auto w15 = writer.write_pod(output_count);
    if (!w15) return w15;

    if (hist_size != 0) {
        auto wh0 = writer.write_bytes(hist_[0].data(), hist_size * sizeof(float));
        if (!wh0) return wh0;
        auto wh1 = writer.write_bytes(hist_[1].data(), hist_size * sizeof(float));
        if (!wh1) return wh1;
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

Result<void, Error> DepthFilterStage::on_resume(pipeline::CheckpointReader& reader) {
    const std::array<std::uint8_t, 4> kStateMarker = {'D', 'F', 'S', '1'};
    constexpr std::uint32_t kStateVersion = 2;

    std::array<std::uint8_t, 4> marker{};
    std::uint32_t version = 0;
    DepthFilterConfig stored_config{};
    std::uint32_t frames_in = 0;
    std::uint32_t frames_gated = 0;
    std::uint32_t frames_out = 0;
    std::uint64_t last_ts = 0;
    std::uint8_t has_pose = 0;
    std::uint64_t tx = 0;
    std::uint64_t ty = 0;
    std::uint64_t tz = 0;
    std::uint32_t hist_w = 0;
    std::uint32_t hist_h = 0;
    std::uint32_t hist_count = 0;
    std::uint64_t pending_count = 0;
    std::uint64_t output_count = 0;

    auto r1 = reader.read_bytes(marker.data(), marker.size());
    if (!r1) return r1;
    auto r2 = reader.read_pod(version);
    if (!r2) return r2;
    if (version != kStateVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 21});
    }
    auto r3 = reader.read_pod(stored_config);
    if (!r3) return r3;
    auto r4 = reader.read_pod(frames_in);
    if (!r4) return r4;
    auto r5 = reader.read_pod(frames_gated);
    if (!r5) return r5;
    auto r6 = reader.read_pod(frames_out);
    if (!r6) return r6;
    auto r7 = reader.read_pod(last_ts);
    if (!r7) return r7;
    auto r8 = reader.read_pod(has_pose);
    if (!r8) return r8;
    auto r9 = reader.read_pod(tx);
    if (!r9) return r9;
    auto r10 = reader.read_pod(ty);
    if (!r10) return r10;
    auto r11 = reader.read_pod(tz);
    if (!r11) return r11;
    std::array<double, 4> rot{};
    auto r11r = reader.read_bytes(rot.data(), sizeof(rot));
    if (!r11r) return r11r;
    auto r12 = reader.read_pod(hist_w);
    if (!r12) return r12;
    auto r13 = reader.read_pod(hist_h);
    if (!r13) return r13;
    auto r14 = reader.read_pod(hist_count);
    if (!r14) return r14;
    auto r15 = reader.read_pod(pending_count);
    if (!r15) return r15;
    auto r16 = reader.read_pod(output_count);
    if (!r16) return r16;

    if (std::memcmp(marker.data(), kStateMarker.data(), marker.size()) != 0) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 20});
    }
    const std::uint64_t hist_size = static_cast<std::uint64_t>(hist_w) * hist_h;
    if (hist_count > 2 || pending_count > (64u * 1024u * 1024u) ||
        output_count > (512u * 1024u * 1024u)) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 22});
    }

    std::vector<float> h0(static_cast<std::size_t>(hist_size));
    std::vector<float> h1(static_cast<std::size_t>(hist_size));
    if (hist_size != 0) {
        auto rh0 = reader.read_bytes(h0.data(), h0.size() * sizeof(float));
        if (!rh0) return rh0;
        auto rh1 = reader.read_bytes(h1.data(), h1.size() * sizeof(float));
        if (!rh1) return rh1;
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

    std::size_t frame_size = 0;
    if (pending.size() >= kFrameHeaderBytes) {
        auto header = peek_cdf3_header(pending.data(), pending.size());
        if (!header) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 23});
        }
        frame_size = cdf3_bytes_size(header.value().header.width, header.value().header.height,
                                     header.value().has_confidence);
        if (frame_size < pending.size()) {
            return make_unexpected(Error{CoreError::CheckpointMismatch, 24});
        }
    }

    sanitize_config(stored_config);
    config_ = stored_config;
    frames_in_ = frames_in;
    frames_gated_ = frames_gated;
    frames_out_ = frames_out;
    last_timestamp_ns_ = last_ts;
    has_last_pose_ = has_pose != 0;
    last_translation_ =
        Eigen::Vector3d(std::bit_cast<double>(tx), std::bit_cast<double>(ty),
                        std::bit_cast<double>(tz));
    last_rotation_ = Eigen::Quaterniond(rot[3], rot[0], rot[1], rot[2]);
    hist_width_ = hist_w;
    hist_height_ = hist_h;
    hist_count_ = hist_count;
    hist_[0] = std::move(h0);
    hist_[1] = std::move(h1);
    pending_ = std::move(pending);
    output_ = std::move(output);
    current_frame_size_ = frame_size;
    return {};
}

}  // namespace capture
}  // namespace camlidar
