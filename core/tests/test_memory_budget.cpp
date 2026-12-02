#include "doctest.h"

#include "camlidar/memory/MemoryBudget.h"

namespace {

using camlidar::CoreError;
using camlidar::memory::MemoryBudget;

// Fresh instance per test (global budget is shared; tests use locals).
// MemoryBudget is non-copyable, so configure in place.
void configure_budget(MemoryBudget& b, std::uint64_t total) { b.set_total_ram_bytes(total); }

}  // namespace

TEST_CASE("budget is exactly 40 percent of total ram") {
    MemoryBudget b; configure_budget(b, 1'000'000'000);  // 1 GiB
    CHECK(b.budget_bytes() == 400'000'000);
    CHECK(b.total_ram_bytes() == 1'000'000'000);
}

TEST_CASE("budget rounds down on non-multiple totals") {
    MemoryBudget b; configure_budget(b, 999);
    CHECK(b.budget_bytes() == 360);  // 999/100*40 = 360 (integer floor)
}

TEST_CASE("zero and absurd totals are rejected") {
    MemoryBudget b;
    b.set_total_ram_bytes(0);
    CHECK(b.budget_bytes() == 0);
    // Reserve without budget fails with Unsupported, not OOM.
    auto r = b.reserve(1);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::Unsupported);
}

TEST_CASE("reserve and release accounting stays exact") {
    MemoryBudget b; configure_budget(b, 10'000'000);
    CHECK(b.available_bytes() == 4'000'000);

    auto r1 = b.reserve(1'000'000);
    CHECK(r1.is_ok());
    CHECK(b.reserved_bytes() == 1'000'000);
    CHECK(b.available_bytes() == 3'000'000);

    b.release(400'000);
    CHECK(b.reserved_bytes() == 600'000);

    auto r2 = b.reserve(3'400'000);
    CHECK(r2.is_ok());
    CHECK(b.available_bytes() == 0);

    // Budget exhausted: next reservation must fail with OutOfMemory.
    auto r3 = b.reserve(1);
    REQUIRE_FALSE(r3.is_ok());
    CHECK(r3.error().code == CoreError::OutOfMemory);

    b.release(1'000'000);
    CHECK(b.available_bytes() == 1'000'000);
}

TEST_CASE("over-reservation is rejected atomically") {
    MemoryBudget b; configure_budget(b, 100);
    auto big = b.reserve(101);
    REQUIRE_FALSE(big.is_ok());
    CHECK(big.error().code == CoreError::OutOfMemory);
    CHECK(b.reserved_bytes() == 0);
}

TEST_CASE("release never underflows") {
    MemoryBudget b; configure_budget(b, 1000);
    b.release(500);
    CHECK(b.reserved_bytes() == 0);
    CHECK(b.available_bytes() == 400);
}

TEST_CASE("reset clears reservations") {
    MemoryBudget b; configure_budget(b, 1000);
    CHECK(b.reserve(400).is_ok());
    b.reset();
    CHECK(b.reserved_bytes() == 0);
    CHECK(b.available_bytes() == 400);
}

TEST_CASE("size_t clamp on huge totals does not lose the budget") {
    MemoryBudget b; configure_budget(b, 1ULL << 62);  // 4 EiB: 40% = 1.6 EiB, clamped to SIZE_MAX
    CHECK(b.budget_bytes() <= static_cast<std::uint64_t>(~static_cast<std::size_t>(0)));
    CHECK(b.budget_bytes() > 0);
    // Reservations within size_t range still work.
    CHECK(b.reserve(1024).is_ok());
}
