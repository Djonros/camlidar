#include "camlidar/memory/MemoryBudget.h"

#include <limits>

namespace camlidar {
namespace memory {

void MemoryBudget::set_total_ram_bytes(std::uint64_t total_bytes) noexcept {
    if (total_bytes == 0 || total_bytes > kMaxBytes / 2) {
        return;  // reject nonsensical values; budget stays unset
    }
    total_ram_bytes_ = total_bytes;
    const std::uint64_t scaled = total_bytes / 100u * 40u;  // exact 40%
    budget_bytes_ = scaled > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())
                        ? static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())
                        : scaled;
}

Result<void, Error> MemoryBudget::reserve(std::size_t n) noexcept {
    if (budget_bytes_ == 0) {
        return make_unexpected(Error{CoreError::Unsupported, 0});
    }
    // Relaxed is fine: this is an accounting counter, not a synchronization tool.
    std::uint64_t current = reserved_.load(std::memory_order_relaxed);
    for (;;) {
        const std::uint64_t requested = current + static_cast<std::uint64_t>(n);
        if (requested < current || requested > budget_bytes_) {
            return make_unexpected(Error{CoreError::OutOfMemory, 0});
        }
        if (reserved_.compare_exchange_weak(current, requested, std::memory_order_relaxed)) {
            return {};
        }
    }
}

void MemoryBudget::release(std::size_t n) noexcept {
    std::uint64_t current = reserved_.load(std::memory_order_relaxed);
    for (;;) {
        const std::uint64_t updated = (n > current) ? 0 : current - static_cast<std::uint64_t>(n);
        if (reserved_.compare_exchange_weak(current, updated, std::memory_order_relaxed)) {
            return;
        }
    }
}

void MemoryBudget::reset() noexcept {
    reserved_.store(0, std::memory_order_relaxed);
}

std::size_t MemoryBudget::available_bytes() const noexcept {
    const std::uint64_t budget = budget_bytes_;
    const std::uint64_t used = reserved_.load(std::memory_order_relaxed);
    return budget > used ? static_cast<std::size_t>(budget - used) : 0;
}

MemoryBudget& global_memory_budget() noexcept {
    static MemoryBudget budget;
    return budget;
}

}  // namespace memory
}  // namespace camlidar
