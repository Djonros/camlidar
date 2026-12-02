#include "doctest.h"

#include "camlidar/log/Logger.h"
#include "camlidar/log/LogLevel.h"

#include <cstring>
#include <string>
#include <vector>

namespace {

using camlidar::ILoggerSink;
using camlidar::Logger;
using camlidar::LogLevel;

class RecordingSink final : public ILoggerSink {
public:
    void write(LogLevel level, const char* tag, const char* message) override {
        entries.emplace_back(static_cast<int>(level), tag ? tag : "", message ? message : "");
    }

    struct Entry {
        int level;
        std::string tag;
        std::string message;
    };

    std::vector<Entry> entries;
};

}  // namespace

TEST_CASE("level names are stable strings") {
    CHECK(std::strcmp(camlidar::log_level_name(LogLevel::Trace), "TRACE") == 0);
    CHECK(std::strcmp(camlidar::log_level_name(LogLevel::Info), "INFO") == 0);
    CHECK(std::strcmp(camlidar::log_level_name(LogLevel::Error), "ERROR") == 0);
}

TEST_CASE("logger delivers only messages above threshold") {
    RecordingSink sink;
    Logger log;  // local instance: no global state bleed between tests
    log.set_sink(&sink);
    log.set_level(LogLevel::Warning);

    log.log(LogLevel::Trace, "t", "dropped");
    log.log(LogLevel::Debug, "t", "dropped");
    log.log(LogLevel::Info, "t", "dropped");
    CHECK(sink.entries.empty());

    log.log(LogLevel::Warning, "tag1", "kept1");
    log.log(LogLevel::Error, "tag2", "kept2");
    REQUIRE(sink.entries.size() == 2);
    CHECK(sink.entries[0].level == static_cast<int>(LogLevel::Warning));
    CHECK(sink.entries[0].tag == "tag1");
    CHECK(sink.entries[0].message == "kept1");
    CHECK(sink.entries[1].level == static_cast<int>(LogLevel::Error));
    CHECK(sink.entries[1].message == "kept2");
}

TEST_CASE("off level silences everything") {
    RecordingSink sink;
    Logger log;
    log.set_sink(&sink);
    log.set_level(LogLevel::Off);
    log.log(LogLevel::Error, "t", "dropped");
    CHECK(sink.entries.empty());
}

TEST_CASE("null sink means nothing is delivered") {
    Logger log;
    log.set_sink(nullptr);
    log.set_level(LogLevel::Trace);
    // Must not crash and must not deliver anything.
    log.log(LogLevel::Error, "t", "nowhere");
    CHECK_FALSE(log.should_log(LogLevel::Error));
}

TEST_CASE("should_log matches delivery exactly") {
    RecordingSink sink;
    Logger log;
    log.set_sink(&sink);
    log.set_level(LogLevel::Info);
    CHECK(log.should_log(LogLevel::Info));
    CHECK(log.should_log(LogLevel::Error));
    CHECK_FALSE(log.should_log(LogLevel::Debug));
}
