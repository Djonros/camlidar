#pragma once

// Offline Ed25519 license verification against the public key embedded in
// the binary (LicensePublicKey.h). The constant-time signature comparison
// happens inside the vendored ed25519 implementation (third_party/ed25519).

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/license/LicenseTypes.h"

namespace camlidar {
namespace license {

class LicenseVerifier {
public:
    LicenseVerifier() = delete;

    // Verifies a payload signature against an explicit 32-byte public key.
    // Production verify() delegates here; tests use their own keypair so no
    // signing material is needed in test code.
    [[nodiscard]] static Result<LicensePayload, Error> verify_with_key(
        const std::uint8_t* payload, std::size_t payload_size, const std::uint8_t* signature,
        const std::uint8_t* public_key) noexcept;

    // Verifies against the production public key embedded in the binary.
    // Structural problems (null, wrong size) are InvalidArgument; any content
    // or signature failure is LicenseRequired, keeping "absent" and "forged"
    // indistinguishable to callers (docs/monetization.md).
    [[nodiscard]] static Result<LicensePayload, Error> verify(const std::uint8_t* payload,
                                                              std::size_t payload_size,
                                                              const std::uint8_t* signature) noexcept;
};

}  // namespace license
}  // namespace camlidar
