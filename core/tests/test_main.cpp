#define DOCTEST_CONFIG_IMPLEMENT
#include "doctest.h"

#include "camlidar/log/Logger.h"

#include <cstdio>

namespace {

// Console sink for tests: proves the sink interface works end to end and
// gives visible log lines when running ctest with -V.
class TestConsoleSink final : public camlidar::ILoggerSink {
public:
    void write(camlidar::LogLevel level, const char* tag, const char* message) override {
        std::fprintf(stderr, "[%s] %s: %s\n", camlidar::log_level_name(level), tag, message);
    }
};

}  // namespace

int main(int argc, char** argv) {
    static TestConsoleSink sink;
    camlidar::Logger::instance().set_sink(&sink);
    camlidar::Logger::instance().set_level(camlidar::LogLevel::Warning);

    return doctest::Context(argc, argv).run();
}
