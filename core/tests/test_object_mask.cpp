// ObjectMask (depth-continuity flood fill) tests: seed validation,
// separation by depth steps, background cut-off, determinism and the
// min_pixels guard.

#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "camlidar/capture/ObjectMask.h"

namespace {

using camlidar::capture::ObjectMaskBuilder;
using camlidar::capture::ObjectMaskConfig;

constexpr std::uint64_t seed_xy(std::uint32_t x, std::uint32_t y) {
    return (static_cast<std::uint64_t>(x) << 16) | y;
}

}  // namespace

TEST_CASE("object mask: rejects malformed inputs") {
    std::vector<float> depth(16, 1.0f);
    ObjectMaskConfig config;

    const auto r1 = ObjectMaskBuilder::build(nullptr, 16, 4, 4, seed_xy(2, 2), config);
    CHECK(r1.error().code == camlidar::CoreError::InvalidArgument);

    const auto r2 = ObjectMaskBuilder::build(depth.data(), 15, 4, 4, seed_xy(2, 2), config);
    CHECK(r2.error().code == camlidar::CoreError::InvalidArgument);

    const auto r3 = ObjectMaskBuilder::build(depth.data(), 16, 4, 4, seed_xy(4, 2), config);
    CHECK(r3.error().code == camlidar::CoreError::InvalidArgument);  // x out of range
    const auto r4 = ObjectMaskBuilder::build(depth.data(), 16, 4, 4, seed_xy(2, 4), config);
    CHECK(r4.error().code == camlidar::CoreError::InvalidArgument);  // y out of range

    depth[5] = std::nanf("");
    const auto r5 = ObjectMaskBuilder::build(depth.data(), 16, 4, 4, seed_xy(1, 1), config);
    CHECK(r5.error().code == camlidar::CoreError::InvalidArgument);  // NaN seed

    depth[5] = 0.0f;
    const auto r6 = ObjectMaskBuilder::build(depth.data(), 16, 4, 4, seed_xy(1, 1), config);
    CHECK(r6.error().code == camlidar::CoreError::InvalidArgument);  // zero seed
}

TEST_CASE("object mask: planar object separates from the background step") {
    // 8x8 grid: rows 0-3 at 1.0 m (background), rows 4-7 at 0.6 m (object).
    // The 0.4 m step is far beyond both tolerances: the flood from a seed on
    // the object covers exactly the object half.
    const std::uint32_t w = 8, h = 8;
    std::vector<float> depth(static_cast<std::size_t>(w) * h);
    for (std::uint32_t y = 0; y < h; ++y) {
        const float d = y < 4 ? 1.0f : 0.6f;
        for (std::uint32_t x = 0; x < w; ++x) {
            depth[y * w + x] = d;
        }
    }
    ObjectMaskConfig config;
    config.min_pixels = 16;  // the object half is 32 px
    auto mask = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                         seed_xy(4, 6), config);
    REQUIRE(mask.is_ok());
    CHECK(mask.value().width == w);
    CHECK(mask.value().height == h);
    CHECK(mask.value().active_count == static_cast<std::size_t>(4) * w);
    for (std::uint32_t y = 0; y < h; ++y) {
        for (std::uint32_t x = 0; x < w; ++x) {
            const std::uint8_t want = y >= 4 ? 1 : 0;
            CHECK(mask.value().pixels[y * w + x] == want);
        }
    }
}

TEST_CASE("object mask: smooth slope joins, sharp step stops") {
    // 16 columns, 1 row of depth ramp 0.8 m -> 1.1 m (30 cm over 16 px =
    // 18.75 mm per px, within the 25 mm slope tolerance), then a hard 40 cm
    // step to the background. The region grows across the whole ramp but
    // not past the step. Range tolerance is lifted (0.5 m): this test
    // isolates the slope criterion.
    const std::uint32_t w = 24, h = 1;
    std::vector<float> depth(w);
    for (std::uint32_t x = 0; x < 16; ++x) {
        depth[x] = 0.8f + 0.3f * static_cast<float>(x) / 15.0f;
    }
    for (std::uint32_t x = 16; x < w; ++x) {
        depth[x] = 1.5f;
    }
    ObjectMaskConfig config;
    config.slope_tolerance = 0.04f;  // slope = 32 mm > the 20 mm steps
    config.range_tolerance = 0.5f;
    config.min_pixels = 4;
    auto mask = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                         seed_xy(0, 0), config);
    REQUIRE(mask.is_ok());
    CHECK(mask.value().active_count == 16);
    CHECK(mask.value().pixels[15] == 1);
    CHECK(mask.value().pixels[16] == 0);
}

TEST_CASE("object mask: range tolerance stops the slow-leak ramp") {
    // Endless smooth ramp: every local step passes the slope tolerance, but
    // the range tolerance (vs the seed depth) stops the growth.
    const std::uint32_t w = 32, h = 1;
    std::vector<float> depth(w);
    for (std::uint32_t x = 0; x < w; ++x) {
        depth[x] = 0.5f + 0.02f * static_cast<float>(x);
    }
    ObjectMaskConfig config;
    config.slope_tolerance = 0.05f;  // slope = 25 mm > the 20 mm steps
    config.min_pixels = 4;
    auto mask = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                         seed_xy(0, 0), config);
    REQUIRE(mask.is_ok());
    // |d - 0.5| <= 0.10 + slope*d (0.125): float arithmetic stops at
    // x=6 (d=0.62); d(7)=0.64 exceeds the range by float rounding.
    CHECK(mask.value().active_count == 7);
    CHECK(mask.value().pixels[6] == 1);
    CHECK(mask.value().pixels[7] == 0);
}

TEST_CASE("object mask: min_pixels guard rejects a noise tap") {
    // Single-pixel island: seed alone cannot pass min_pixels.
    const std::uint32_t w = 8, h = 8;
    std::vector<float> depth(static_cast<std::size_t>(w) * h, 1.5f);
    depth[3 * w + 3] = 0.4f;  // isolated drop, 1.1 m step everywhere
    ObjectMaskConfig config;
    config.min_pixels = 64;
    const auto r = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                            seed_xy(3, 3), config);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == camlidar::CoreError::InvalidArgument);
}

TEST_CASE("object mask: same input yields a bit-identical mask") {
    // Determinism: run twice, compare the pixel arrays byte for byte.
    const std::uint32_t w = 24, h = 16;
    std::vector<float> depth(static_cast<std::size_t>(w) * h);
    for (std::uint32_t y = 0; y < h; ++y) {
        for (std::uint32_t x = 0; x < w; ++x) {
            // Sphere-ish blob: depth drops toward the center with noise.
            const double dx = static_cast<double>(x) - 11.5;
            const double dy = static_cast<double>(y) - 7.5;
            const double r2 = dx * dx + dy * dy;
            depth[y * w + x] = r2 < 36.0 ? 0.6f + 0.004f * static_cast<float>(r2)
                                         : 1.4f;
        }
    }
    // Determinism: run twice, compare the pixel arrays byte for byte. The
    // blob steps reach 28 mm/px near its edge, so the config loosens the
    // slope tolerance (seed 0.6 m -> 36 mm) to keep the blob connected.
    auto cfg = ObjectMaskConfig{};
    cfg.slope_tolerance = 0.06f;
    auto a = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                      seed_xy(12, 8), cfg);
    auto b = ObjectMaskBuilder::build(depth.data(), depth.size(), w, h,
                                      seed_xy(12, 8), cfg);
    REQUIRE(a.is_ok());
    REQUIRE(b.is_ok());
    REQUIRE(a.value().pixels.size() == b.value().pixels.size());
    CHECK(std::memcmp(a.value().pixels.data(), b.value().pixels.data(),
                      a.value().pixels.size()) == 0);
    CHECK(a.value().active_count == b.value().active_count);
}
