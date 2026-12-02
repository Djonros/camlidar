#pragma once

// Minimal logging facade for the core library.
//
// The core never allocates for logging on the hot path: sinks receive
// preformatted views only when a message passes the threshold. The platform
// layer (Swift/JNI) injects its own sink implementation at startup; the
// console sink exists for desktop builds and tests.

#include <cstddef>

#include "camlidar/log/LogLevel.h"

namespace camlidar {

class ILoggerSink {
public:
    virtual ~ILoggerSink() = default;

    // Single virtual call per accepted message; must not throw and must not
    // allocate in the implementation for the common case.
    virtual void write(LogLevel level, const char* tag, const char* message) = 0;
};

class Logger {
public:
    Logger() noexcept = default;

    // Not copyable: one logger per process, sink ownership stays with the host.
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    void set_sink(ILoggerSink* sink) noexcept { sink_ = sink; }
    void set_level(LogLevel level) noexcept { level_ = level; }
    [[nodiscard]] LogLevel level() const noexcept { return level_; }

    bool should_log(LogLevel level) const noexcept {
        return sink_ != nullptr && static_cast<int>(level) >= static_cast<int>(level_) &&
               level_ != LogLevel::Off;
    }

    void log(LogLevel level, const char* tag, const char* message) {
        if (should_log(level)) {
            sink_->write(level, tag, message);
        }
    }

    static Logger& instance() noexcept {
        static Logger logger;
        return logger;
    }

private:
    ILoggerSink* sink_ = nullptr;
    LogLevel level_ = LogLevel::Info;
};

}  // namespace camlidar
