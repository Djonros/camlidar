#pragma once

// Process-wide entitlement state (docs/monetization.md). The platform layer
// installs a store-verified license at app start or after a purchase;
// exporters consult check_export() right before writing any file.

#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/license/LicenseTypes.h"

namespace camlidar {
namespace license {

class Entitlement {
public:
    // Verifies the license against the embedded production key and installs
    // it on success. now_unix is the verification clock reading (validity is
    // fixed at install time; the platform re-installs at each app start).
    // device_id points at kDeviceIdBytes bytes, or is null when the platform
    // has no device identity (then only unbound licenses install). Every
    // failure - bad signature, wrong device, expired - returns
    // CoreError::LicenseRequired, and the previous state stays untouched.
    [[nodiscard]] Result<void, Error> install(const License& license, std::uint64_t now_unix,
                                              const std::uint8_t* device_id) noexcept;

    // Policy-only install for a payload whose signature was already verified
    // (LicenseVerifier::verify). Platform code must prefer install(); tests
    // use this to exercise policy without production signing material.
    [[nodiscard]] Result<void, Error> install_verified(const LicensePayload& payload,
                                                       std::uint64_t now_unix,
                                                       const std::uint8_t* device_id) noexcept;

    void clear() noexcept;

    [[nodiscard]] bool has_license() const noexcept;

    // Null when nothing is installed; exposed for platform UI (expiry).
    [[nodiscard]] const LicensePayload* current() const noexcept;

    // The single export gate every exporter must consult before writing.
    [[nodiscard]] Result<void, Error> check_export() const noexcept;

    // Not thread-safe: install/check_export must run on one thread (the
    // platform main thread).
    static Entitlement& instance() noexcept;

private:
    Entitlement() = default;

    bool has_license_ = false;
    LicensePayload payload_{};
};

}  // namespace license
}  // namespace camlidar
