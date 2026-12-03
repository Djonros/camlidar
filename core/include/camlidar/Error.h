#pragma once

#include <cstddef>
#include <cstdint>

namespace camlidar {

// Error codes shared by core subsystems. Values are stable: platform bridges
// map them to localized strings; do not reorder existing entries.
enum class CoreError : int {
    None = 0,
    InvalidArgument = 1,
    Unsupported = 2,
    OutOfMemory = 3,
    IoFailure = 4,
    CheckpointMismatch = 5,
    Cancelled = 6,
    // Entitlement gate (docs/monetization.md): no valid export license.
    LicenseRequired = 7,
};

struct Error {
    CoreError code = CoreError::None;
    int native = 0;  // OS/errno-style detail code, 0 when not applicable.

    Error() = default;
    Error(CoreError c, int n = 0) noexcept : code(c), native(n) {}

    bool operator==(const Error&) const = default;
};

}  // namespace camlidar
