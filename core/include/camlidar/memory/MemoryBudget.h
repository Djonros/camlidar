#pragma once

// Memory budget: hard cap of 40% of device RAM for all core allocations.
//
// The core never queries the OS itself. The platform adapter calls
// set_total_ram_bytes() once at startup (iOS: os_proc_available_memory() +
// NSProcessInfo physicalMemory; Android: ActivityManager.MemoryInfo;
// desktop tests: synthetic values) and the core tracks reservations against
// the 40% cap. Reservation is advisory at this stage; once allocator hooks
// land (next increment) every core allocation routes through it.

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace memory {

class MemoryBudget {
public:
    // Fraction of total RAM the core may use. 0.40 per product requirement.
    static constexpr double kBudgetFraction = 0.40;

    MemoryBudget() = default;

    MemoryBudget(const MemoryBudget&) = delete;
    MemoryBudget& operator=(const MemoryBudget&) = delete;

    // Must be called once before any reservation. Ignores zero/overflowing values.
    void set_total_ram_bytes(std::uint64_t total_bytes) noexcept;

    [[nodiscard]] std::uint64_t total_ram_bytes() const noexcept { return total_ram_bytes_; }
    [[nodiscard]] std::uint64_t budget_bytes() const noexcept { return budget_bytes_; }
    [[nodiscard]] std::uint64_t reserved_bytes() const noexcept { return reserved_.load(std::memory_order_relaxed); }

    // Attempts to reserve n bytes. Fails with CoreError::OutOfMemory when the
    // reservation would exceed the budget. Overflow-safe.
    [[nodiscard]] Result<void, Error> reserve(std::size_t n) noexcept;

    // Releases a previously granted reservation. Never increases above budget.
    void release(std::size_t n) noexcept;

    // Drops all reservations; used on session reset, not on normal paths.
    void reset() noexcept;

    [[nodiscard]] std::size_t available_bytes() const noexcept;

private:
    static constexpr std::uint64_t kMaxBytes = ~static_cast<std::uint64_t>(0);

    std::atomic<std::uint64_t> reserved_{0};
    std::uint64_t total_ram_bytes_ = 0;
    std::uint64_t budget_bytes_ = 0;
};

MemoryBudget& global_memory_budget() noexcept;

}  // namespace memory
}  // namespace camlidar
