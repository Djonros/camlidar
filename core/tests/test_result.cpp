#include "doctest.h"

#include "camlidar/Result.h"

#include <string>
#include <utility>

namespace {

using camlidar::Empty;
using camlidar::Result;
using camlidar::Unexpected;
using camlidar::make_unexpected;

enum class TestError { Bad = 1, Worse = 2 };

}  // namespace

TEST_CASE("result holds value and reads back") {
    const Result<int, TestError> r(42);
    CHECK(r.is_ok());
    CHECK(static_cast<bool>(r));
    CHECK(r.value() == 42);
}

TEST_CASE("result holds error and preserves code") {
    auto r = Result<int, TestError>(make_unexpected(TestError::Bad));
    CHECK_FALSE(r.is_ok());
    CHECK_FALSE(static_cast<bool>(r));
    CHECK(r.error() == TestError::Bad);
}

TEST_CASE("unexpected stores value moved in") {
    Unexpected<std::string> u{std::string("boom")};
    Result<int, std::string> r(u);
    CHECK_FALSE(r.is_ok());
    CHECK(r.error() == "boom");
}

TEST_CASE("take moves payload out") {
    Result<std::string, TestError> r(std::string("payload"));
    std::string out = std::move(r).take();
    CHECK(out == "payload");
}

TEST_CASE("void result has ok and error states") {
    Result<void, TestError> ok{};
    CHECK(ok.is_ok());

    auto err = Result<void, TestError>(make_unexpected(TestError::Worse));
    CHECK_FALSE(err.is_ok());
    CHECK(err.error() == TestError::Worse);
}

TEST_CASE("empty payload alias works for non-void ok state") {
    const Result<Empty, TestError> r{Empty{}};
    CHECK(r.is_ok());
}

TEST_CASE("nodiscard triggers warning as error path compiles clean") {
    // The class is [[nodiscard]]; this simply exercises construction in
    // discarded-statement-free context.
    auto make = []() -> Result<int, TestError> { return 7; };
    auto r = make();
    REQUIRE(r.is_ok());
    CHECK(r.value() == 7);
}
