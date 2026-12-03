#include "camlidar/license/LicenseVerifier.h"

#include "camlidar/license/LicensePublicKey.h"
#include "ed25519.h"

namespace camlidar {
namespace license {

Result<LicensePayload, Error> LicenseVerifier::verify_with_key(
    const std::uint8_t* payload, std::size_t payload_size, const std::uint8_t* signature,
    const std::uint8_t* public_key) noexcept {
    if (payload == nullptr || signature == nullptr || public_key == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (payload_size != kLicensePayloadBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    // The ref10-style curve decoder accepts the identity point, whose
    // encoding is 32 zero bytes; with such a "key" even a zero signature
    // verifies. A placeholder or corrupted embedded key must fail closed.
    bool key_is_zero = true;
    for (std::size_t i = 0; i < 32; ++i) {
        if (public_key[i] != 0) {
            key_is_zero = false;
            break;
        }
    }
    if (key_is_zero) {
        return make_unexpected(Error{CoreError::LicenseRequired, 4});
    }
    auto decoded = decode_payload(payload, payload_size);
    if (!decoded.is_ok()) {
        return make_unexpected(decoded.error());
    }
    if (ed25519_verify(signature, payload, payload_size, public_key) != 1) {
        return make_unexpected(Error{CoreError::LicenseRequired, 0});
    }
    return decoded.value();
}

Result<LicensePayload, Error> LicenseVerifier::verify(const std::uint8_t* payload,
                                                      std::size_t payload_size,
                                                      const std::uint8_t* signature) noexcept {
    return verify_with_key(payload, payload_size, signature, kLicensePublicKey.data());
}

}  // namespace license
}  // namespace camlidar
