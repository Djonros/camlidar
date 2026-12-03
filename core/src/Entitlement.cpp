#include "camlidar/license/Entitlement.h"

#include <cstring>

#include "camlidar/license/LicenseVerifier.h"

namespace camlidar {
namespace license {

Entitlement& Entitlement::instance() noexcept {
    static Entitlement instance;
    return instance;
}

Result<void, Error> Entitlement::install(const License& license, std::uint64_t now_unix,
                                         const std::uint8_t* device_id) noexcept {
    const PayloadBytes bytes = encode_payload(license.payload);
    auto verified = LicenseVerifier::verify(bytes.data(), bytes.size(), license.signature.data());
    if (!verified.is_ok()) {
        return make_unexpected(verified.error());
    }
    return install_verified(verified.value(), now_unix, device_id);
}

Result<void, Error> Entitlement::install_verified(const LicensePayload& payload,
                                                  std::uint64_t now_unix,
                                                  const std::uint8_t* device_id) noexcept {
    // Subscription licenses must carry a finite validity window.
    if (payload.product == Product::Subscription && payload.expiry_unix == 0) {
        return make_unexpected(Error{CoreError::LicenseRequired, 1});
    }
    if (payload.expiry_unix != 0 && payload.expiry_unix <= now_unix) {
        return make_unexpected(Error{CoreError::LicenseRequired, 2});
    }

    bool bound = false;
    for (std::size_t i = 0; i < kDeviceIdBytes; ++i) {
        if (payload.device_id[i] != 0) {
            bound = true;
            break;
        }
    }
    if (bound) {
        if (device_id == nullptr ||
            std::memcmp(device_id, payload.device_id.data(), kDeviceIdBytes) != 0) {
            return make_unexpected(Error{CoreError::LicenseRequired, 3});
        }
    }

    payload_ = payload;
    has_license_ = true;
    return {};
}

void Entitlement::clear() noexcept {
    has_license_ = false;
    payload_ = LicensePayload{};
}

bool Entitlement::has_license() const noexcept {
    return has_license_;
}

const LicensePayload* Entitlement::current() const noexcept {
    return has_license_ ? &payload_ : nullptr;
}

Result<void, Error> Entitlement::check_export() const noexcept {
    if (!has_license_) {
        return make_unexpected(Error{CoreError::LicenseRequired, 0});
    }
    return {};
}

}  // namespace license
}  // namespace camlidar
