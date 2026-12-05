// Implementation of the inline FrameCodec pieces (included at the end of
// FrameCodec.h; not a standalone header include target).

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

}  // namespace

Result<void, Error> encode_frame_bytes(const DepthFrame& frame, std::uint8_t* out,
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
    const std::size_t pixels =
        static_cast<std::size_t>(frame.header.width) * frame.header.height;
    for (std::size_t i = 0; i < pixels; ++i) {
        put_f32le(out + kFrameHeaderBytes + i * sizeof(float), frame.depth_meters[i]);
    }
    return {};
}

Result<std::vector<std::uint8_t>, Error> encode_frame_bytes(const DepthFrame& frame) {
    std::vector<std::uint8_t> out(frame_bytes_size(frame));
    auto encoded = encode_frame_bytes(frame, out.data(), out.size());
    if (!encoded.is_ok()) {
        return make_unexpected(encoded.error());
    }
    return out;
}

Result<geometry::DepthFrameHeader, Error> peek_frame_header(const std::uint8_t* data,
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
    if (header.width == 0 || header.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    return header;
}

}  // namespace capture
}  // namespace camlidar
