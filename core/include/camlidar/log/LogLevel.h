#pragma once

// Severity levels for the camlidar core logger.

namespace camlidar {

enum class LogLevel : int {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warning = 3,
    Error = 4,
    Off = 5,
};

const char* log_level_name(LogLevel level) noexcept;

}  // namespace camlidar
