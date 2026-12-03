#pragma once

// Signed license data model (docs/monetization.md). Fixed-size canonical
// little-endian encoding: signatures always cover exactly the canonical
// bytes, so payloads are byte-stable across platforms.
//
// Payload layout (34 bytes):
//   [0]      format version (currently 1)
//   [1]      product (0 = one-time, 1 = subscription)
//   [2..17]  device id (16 bytes, all-zero = not device-bound)
//   [18..25] issued unix time (uint64 LE)
//   [26..33] expiry unix time (uint64 LE, 0 = no expiry)
//
// Wire license layout (106 bytes):
//   [0..3]   magic "CLL1"
//   [4..7]   payload length, uint32 LE (34)
//   [8..41]  payload
//   [42..105] Ed25519 signature over the payload bytes

#include <array>
#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace license {

inline constexpr std::size_t kDeviceIdBytes = 16;
inline constexpr std::size_t kSignatureBytes = 64;
inline constexpr std::size_t kLicensePayloadBytes = 34;
inline constexpr std::size_t kLicenseWireBytes = 8 + kLicensePayloadBytes + kSignatureBytes;

enum class Product : std::uint8_t {
    OneTime = 0,
    Subscription = 1,
};

struct LicensePayload {
    std::uint8_t format_version = 1;
    Product product = Product::OneTime;
    std::array<std::uint8_t, kDeviceIdBytes> device_id{};
    std::uint64_t issued_unix = 0;
    std::uint64_t expiry_unix = 0;

    bool operator==(const LicensePayload&) const = default;
};

struct License {
    LicensePayload payload;
    std::array<std::uint8_t, kSignatureBytes> signature{};
};

using PayloadBytes = std::array<std::uint8_t, kLicensePayloadBytes>;
using WireBytes = std::array<std::uint8_t, kLicenseWireBytes>;

[[nodiscard]] PayloadBytes encode_payload(const LicensePayload& payload) noexcept;

// Structural problems (null data, wrong size) are InvalidArgument; content a
// verifier would reject (unknown version or product) is LicenseRequired so
// callers get the uniform "no license" answer (docs/monetization.md).
[[nodiscard]] Result<LicensePayload, Error> decode_payload(const std::uint8_t* data,
                                                           std::size_t size) noexcept;

[[nodiscard]] Result<WireBytes, Error> serialize_license(const License& license) noexcept;
[[nodiscard]] Result<License, Error> parse_license(const std::uint8_t* data,
                                                   std::size_t size) noexcept;

}  // namespace license
}  // namespace camlidar
