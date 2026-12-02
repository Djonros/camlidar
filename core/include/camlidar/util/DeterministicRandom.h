#pragma once

// Deterministic PRNG for tests and reproducible algorithms.
// PCG32 (O'Neill, public domain) with a fixed default seed; every call site
// that affects results must use an explicit seed constant so runs are
// bit-identical across platforms.

#include <cstdint>

namespace camlidar {

class DeterministicRandom {
public:
    // Default seed is fixed by policy: no clock/random_device seeding anywhere.
    static constexpr std::uint64_t kDefaultSeed = 0x853C49E6748FEA9BULL;
    static constexpr std::uint64_t kDefaultStream = 0xDA3E39CB94B95BDBULL;

    explicit DeterministicRandom(
        std::uint64_t seed = kDefaultSeed,
        std::uint64_t stream = kDefaultStream) noexcept
        : state_(0), inc_((stream << 1u) | 1u) {
        next_u32();
        state_ += seed;
        next_u32();
    }

    std::uint32_t next_u32() noexcept {
        const std::uint64_t old = state_;
        state_ = old * 6364136223846793005ULL + inc_;
        const std::uint32_t xorshifted =
            static_cast<std::uint32_t>(((old >> 18u) ^ old) >> 27u);
        const std::uint32_t rot = static_cast<std::uint32_t>(old >> 59u);
        // (32 - rot) mod 32 == (-rot) mod 32 without unary minus on unsigned.
        return (xorshifted >> rot) | (xorshifted << ((32u - rot) & 31u));
    }

    // Uniform in [0, 1). Deterministic across platforms (no floats from OS).
    double next_double() noexcept {
        // 53 significant bits: high-32 and low-5 combined, divided by 2^53.
        const std::uint64_t v =
            (static_cast<std::uint64_t>(next_u32()) << 21u) ^
            static_cast<std::uint64_t>(next_u32() >> 11u);
        return static_cast<double>(v) * (1.0 / 9007199254740992.0);  // 2^53
    }

    // Uniform integer in [lo, hi]. hi must be >= lo.
    std::uint32_t next_range(std::uint32_t lo, std::uint32_t hi) noexcept {
        const std::uint64_t span = static_cast<std::uint64_t>(hi) - lo + 1u;
        return lo + static_cast<std::uint32_t>(next_u32() % span);
    }

private:
    std::uint64_t state_;
    std::uint64_t inc_;
};

}  // namespace camlidar
