#include "camlidar/license/LicenseTypes.h"

#include <cstring>

namespace camlidar {
namespace license {

namespace {

constexpr std::uint8_t kMagic[4] = {'C', 'L', 'L', '1'};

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

}  // namespace

PayloadBytes encode_payload(const LicensePayload& payload) noexcept {
    PayloadBytes out{};
    out[0] = payload.format_version;
    out[1] = static_cast<std::uint8_t>(payload.product);
    std::memcpy(out.data() + 2, payload.device_id.data(), kDeviceIdBytes);
    put_u64le(out.data() + 18, payload.issued_unix);
    put_u64le(out.data() + 26, payload.expiry_unix);
    return out;
}

Result<LicensePayload, Error> decode_payload(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size != kLicensePayloadBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (data[0] != 1 || (data[1] != static_cast<std::uint8_t>(Product::OneTime) &&
                         data[1] != static_cast<std::uint8_t>(Product::Subscription))) {
        return make_unexpected(Error{CoreError::LicenseRequired, 0});
    }
    LicensePayload payload;
    payload.format_version = data[0];
    payload.product = static_cast<Product>(data[1]);
    std::memcpy(payload.device_id.data(), data + 2, kDeviceIdBytes);
    payload.issued_unix = get_u64le(data + 18);
    payload.expiry_unix = get_u64le(data + 26);
    return payload;
}

Result<WireBytes, Error> serialize_license(const License& license) noexcept {
    WireBytes out{};
    for (int i = 0; i < 4; ++i) {
        out[static_cast<std::size_t>(i)] = kMagic[i];
    }
    put_u32le(out.data() + 4, static_cast<std::uint32_t>(kLicensePayloadBytes));
    const PayloadBytes payload = encode_payload(license.payload);
    std::memcpy(out.data() + 8, payload.data(), kLicensePayloadBytes);
    std::memcpy(out.data() + 8 + kLicensePayloadBytes, license.signature.data(), kSignatureBytes);
    return out;
}

Result<License, Error> parse_license(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size != kLicenseWireBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (std::memcmp(data, kMagic, 4) != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    if (get_u32le(data + 4) != static_cast<std::uint32_t>(kLicensePayloadBytes)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    auto payload = decode_payload(data + 8, kLicensePayloadBytes);
    if (!payload.is_ok()) {
        return make_unexpected(payload.error());
    }
    License license;
    license.payload = payload.value();
    std::memcpy(license.signature.data(), data + 8 + kLicensePayloadBytes, kSignatureBytes);
    return license;
}

}  // namespace license
}  // namespace camlidar
