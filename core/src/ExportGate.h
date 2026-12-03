#pragma once

// Shared monetization gate for every IExporter implementation
// (docs/monetization.md): the entitlement must be consulted before any
// filesystem access, and "no license" / "bad license" stay
// indistinguishable to callers. New exporters must call this before
// writing, never after.

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/license/Entitlement.h"

namespace camlidar {
namespace export_ {
namespace detail {

[[nodiscard]] inline Result<void, Error> check_export_allowed() noexcept {
    return license::Entitlement::instance().check_export();
}

}  // namespace detail
}  // namespace export_
}  // namespace camlidar
