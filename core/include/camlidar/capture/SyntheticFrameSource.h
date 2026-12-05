#pragma once

// Deterministic synthetic depth source for tests and offline pipeline
// experiments (docs/architecture.md: "GPU == CPU-reference"). Generates a
// fixed geometric pattern per frame index - no randomness, no clock - so
// pipeline tests are reproducible byte-for-byte across platforms.
//
// Not a platform capture implementation: it exists to exercise IFrameSource
// consumers before ARKit/ARCore land and to keep ctest device-free.

#include <cstdint>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/IFrameSource.h"

namespace camlidar {
namespace capture {

class SyntheticFrameSource final : public IFrameSource {
public:
    struct Config {
        std::uint32_t width = 8;
        std::uint32_t height = 6;
        float min_depth = 0.5f;
        float max_depth = 4.0f;
        std::uint32_t frame_count = 5;  // finite stream
        geometry::DepthSource tag = geometry::DepthSource::None;
    };

    explicit SyntheticFrameSource(Config config) noexcept;

    [[nodiscard]] std::uint32_t source_id() const noexcept override;
    [[nodiscard]] geometry::Intrinsics intrinsics() const noexcept override;
    [[nodiscard]] Result<DepthFrame, Error> next_frame(FrameRequest request) override;

    // Frame index the next call to next_frame(Next) would produce.
    [[nodiscard]] std::uint32_t frames_served() const noexcept { return served_; }

private:
    // Deterministic depth for (frame, x, y): a slow-moving diagonal plane
    // plus a per-frame offset, clamped to [min_depth, max_depth]. Pure
    // function - same inputs always yield the same bits.
    [[nodiscard]] float pattern(std::uint32_t frame, std::uint32_t x,
                                std::uint32_t y) const noexcept;

    Config config_;
    std::vector<float> buffer_;
    std::uint32_t served_ = 0;
    bool has_current_ = false;
};

}  // namespace capture
}  // namespace camlidar
