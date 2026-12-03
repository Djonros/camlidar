#pragma once

// Ed25519 public key every license signature is verified against. The
// matching private key never enters the repository: it lives only in the
// LICENSE_SIGNING_KEY GitHub secret and is used locally via
// tools/license-tool. To rotate, run `license-tool gen-keypair`, replace the
// hex string below, and regenerate the committed test fixtures
// (core/tests/fixtures/license_fixtures.h) with the new key - the pair must
// change together. Tests that need a fully controlled keypair use their own
// key via LicenseVerifier::verify_with_key, never production material.

#include <array>
#include <cstddef>
#include <cstdint>

namespace camlidar {
namespace license {
namespace detail {

constexpr int hex_nibble(char c) noexcept {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

consteval bool is_valid_key_hex(const char* hex) noexcept {
    for (std::size_t i = 0; i < 64; ++i) {
        if (hex_nibble(hex[i]) < 0) {
            return false;
        }
    }
    return hex[64] == '\0';
}

consteval std::array<std::uint8_t, 32> parse_public_key(const char* hex) noexcept {
    std::array<std::uint8_t, 32> key{};
    for (std::size_t i = 0; i < 32; ++i) {
        key[i] = static_cast<std::uint8_t>((hex_nibble(hex[2 * i]) << 4) |
                                           hex_nibble(hex[2 * i + 1]));
    }
    return key;
}

}  // namespace detail

inline constexpr char kLicensePublicKeyHex[] =
    "d576ae68a09e4034c7d3e82b544c220460345b3b40df2d77ba230756b536af19";

static_assert(detail::is_valid_key_hex(kLicensePublicKeyHex),
              "kLicensePublicKeyHex must be exactly 64 hex chars");

inline constexpr std::array<std::uint8_t, 32> kLicensePublicKey =
    detail::parse_public_key(kLicensePublicKeyHex);

}  // namespace license
}  // namespace camlidar
