// Implementation of the inline FrameCodec pieces (included at the end of
// FrameCodec.h; not a standalone header include target).

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace camlidar {
namespace capture {

namespace {

void put_u32le(std::uint8_t* out, std::uint32_t v) noexcept {
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

void put_u64le(std::uint8_t* out, std::uint64_t v) noexcept {
    for (int i = 0; i < 8; ++i) {
        out[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

std::uint32_t get_u32le(const std::uint8_t* in) noexcept {
    std::uint32_t v = 0;
    for (int i = 0; i < 4; ++i) {
        v |= static_cast<std::uint32_t>(in[i]) << (8 * i);
    }
    return v;
}

std::uint64_t get_u64le(const std::uint8_t* in) noexcept {
    std::uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<std::uint64_t>(in[i]) << (8 * i);
    }
    return v;
}

void put_f32le(std::uint8_t* out, float v) noexcept {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(v), "float32 expected");
    std::memcpy(&bits, &v, sizeof(bits));
    put_u32le(out, bits);
}

float get_f32le(const std::uint8_t* in) noexcept {
    const std::uint32_t bits = get_u32le(in);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

void put_f64le(std::uint8_t* out, double v) noexcept {
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(v), "float64 expected");
    std::memcpy(&bits, &v, sizeof(bits));
    put_u64le(out, bits);
}

double get_f64le(const std::uint8_t* in) noexcept {
    const std::uint64_t bits = get_u64le(in);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

}  // namespace

inline Result<void, Error> encode_frame_bytes(const DepthFrame& frame, std::uint8_t* out,
                                              std::size_t out_size) noexcept {
    if (!frame.valid() || out == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const std::size_t needed = frame_bytes_size(frame);
    if (out_size < needed) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    std::memcpy(out, kFrameMagic.data(), kFrameMagicBytes);
    put_u32le(out + 4, frame.header.width);
    put_u32le(out + 8, frame.header.height);
    put_f32le(out + 12, frame.header.depth_scale);
    put_u64le(out + 16, frame.header.timestamp_ns);
    put_u32le(out + 24, static_cast<std::uint32_t>(frame.header.source));
    put_u32le(out + 28, 0);  // reserved

    put_f64le(out + 32, frame.header.intrinsics.fx);
    put_f64le(out + 40, frame.header.intrinsics.fy);
    put_f64le(out + 48, frame.header.intrinsics.cx);
    put_f64le(out + 56, frame.header.intrinsics.cy);
    put_u32le(out + 64, frame.header.intrinsics.width);
    put_u32le(out + 68, frame.header.intrinsics.height);

    const Eigen::Quaterniond& q = frame.header.camera_pose.rotation;
    put_f64le(out + 72, q.x());
    put_f64le(out + 80, q.y());
    put_f64le(out + 88, q.z());
    put_f64le(out + 96, q.w());
    put_f64le(out + 104, frame.header.camera_pose.translation.x());
    put_f64le(out + 112, frame.header.camera_pose.translation.y());
    put_f64le(out + 120, frame.header.camera_pose.translation.z());

    const std::size_t pixels =
        static_cast<std::size_t>(frame.header.width) * frame.header.height;
    for (std::size_t i = 0; i < pixels; ++i) {
        put_f32le(out + kFrameHeaderBytes + i * sizeof(float), frame.depth_meters[i]);
    }
    return {};
}

inline Result<std::vector<std::uint8_t>, Error> encode_frame_bytes(const DepthFrame& frame) {
    std::vector<std::uint8_t> out(frame_bytes_size(frame));
    auto encoded = encode_frame_bytes(frame, out.data(), out.size());
    if (!encoded.is_ok()) {
        return make_unexpected(encoded.error());
    }
    return out;
}

inline Result<geometry::DepthFrameHeader, Error> peek_frame_header(const std::uint8_t* data,
                                                                   std::size_t size) noexcept {
    if (data == nullptr || size < kFrameHeaderBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (std::memcmp(data, kFrameMagic.data(), kFrameMagicBytes) != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    geometry::DepthFrameHeader header;
    header.width = get_u32le(data + 4);
    header.height = get_u32le(data + 8);
    header.depth_scale = get_f32le(data + 12);
    header.timestamp_ns = get_u64le(data + 16);
    const std::int32_t tag = static_cast<std::int32_t>(get_u32le(data + 24));
    header.source = static_cast<geometry::DepthSource>(tag);

    header.intrinsics.fx = get_f64le(data + 32);
    header.intrinsics.fy = get_f64le(data + 40);
    header.intrinsics.cx = get_f64le(data + 48);
    header.intrinsics.cy = get_f64le(data + 56);
    header.intrinsics.width = get_u32le(data + 64);
    header.intrinsics.height = get_u32le(data + 68);

    Eigen::Quaterniond& q = header.camera_pose.rotation;
    q.x() = get_f64le(data + 72);
    q.y() = get_f64le(data + 80);
    q.z() = get_f64le(data + 88);
    q.w() = get_f64le(data + 96);
    header.camera_pose.translation.x() = get_f64le(data + 104);
    header.camera_pose.translation.y() = get_f64le(data + 112);
    header.camera_pose.translation.z() = get_f64le(data + 120);

    if (header.width == 0 || header.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    return header;
}

}  // namespace capture
}  // namespace camlidar
