#include "camlidar/capture/ScreenSpaceMesher.h"

#include <array>
#include <unordered_map>

#include "camlidar/memory/MemoryBudget.h"

namespace camlidar {
namespace capture {

namespace {

// Hash map from packed pixel_xy to the cloud vertex slot. Reserved from the
// MemoryBudget before filling; an Over-budget frame is rejected before any
// growth (allocation hooks land later; reservation is the guard today).
struct PackedPixelHash {
    std::size_t operator()(std::uint64_t v) const noexcept {
        std::uint64_t h = v * 0x9E3779B97F4A7C15ull;
        h ^= h >> 29;
        h *= 0xBF58476D1CE4E5B9ull;
        h ^= h >> 32;
        return static_cast<std::size_t>(h);
    }
};

}  // namespace

Result<void, Error> ScreenSpaceMesher::append_triangles(const UnprojectedFrame& frame,
                                                        std::uint32_t base,
                                                        std::vector<std::uint32_t>& indices) {
    if (frame.points.size() != frame.normals.size() ||
        frame.point_count() != frame.pixel_indices.size() ||
        frame.point_count() != frame.pixel_xy.size()) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    std::unordered_map<std::uint64_t, std::uint32_t, PackedPixelHash> pixel_slot;
    pixel_slot.reserve(frame.point_count());

    // Budget: one map node per point (key + value + node overhead). The
    // estimate stays coarse-but-safe: 32 bytes per entry. Only enforced
    // when the platform configured the global budget; unset budgets (host
    // tools/tests) skip accounting and rely on the hard bounds elsewhere.
    auto& budget = memory::global_memory_budget();
    const std::size_t map_bytes = frame.point_count() * 32u;
    bool reserved_accounting = false;
    if (budget.budget_bytes() != 0) {
        auto reserved = budget.reserve(map_bytes);
        if (!reserved) {
            return make_unexpected(reserved.error());
        }
        reserved_accounting = true;
    }
    for (std::size_t i = 0; i < frame.point_count(); ++i) {
        pixel_slot.emplace(frame.pixel_xy[i], static_cast<std::uint32_t>(i));
    }

    for (std::size_t i = 0; i < frame.point_count(); ++i) {
        const std::uint64_t packed = frame.pixel_xy[i];
        const std::uint32_t x = static_cast<std::uint32_t>(packed & 0xFFFFFFFFull);
        const std::uint32_t y = static_cast<std::uint32_t>(packed >> 32);
        if (x == 0u || y == 0u) {
            continue;  // needs a left and an up neighbour
        }
        const std::uint64_t key_left = (static_cast<std::uint64_t>(y) << 32) | (x - 1);
        const std::uint64_t key_up = ((y - 1ull) << 32) | x;
        const std::uint64_t key_diag = ((y - 1ull) << 32) | (x - 1);
        const auto left = pixel_slot.find(key_left);
        const auto up = pixel_slot.find(key_up);
        const auto diag = pixel_slot.find(key_diag);
        if (left == pixel_slot.end() || up == pixel_slot.end() ||
            diag == pixel_slot.end()) {
            continue;  // incomplete quad (border or filtered neighbour)
        }
        // Normal-gated: skip quads where any corner has no normal (depth
        // discontinuity or frame border) - zero normal marks those.
        const std::array<std::size_t, 4> slots = {
            static_cast<std::size_t>(diag->second), static_cast<std::size_t>(left->second),
            static_cast<std::size_t>(i), static_cast<std::size_t>(up->second)};
        bool ok = true;
        for (const std::size_t s : slots) {
            const double nx = frame.normals[s * 3 + 0];
            const double ny = frame.normals[s * 3 + 1];
            const double nz = frame.normals[s * 3 + 2];
            if (nx == 0.0 && ny == 0.0 && nz == 0.0) {
                ok = false;
                break;
            }
        }
        if (!ok) {
            continue;
        }
        // Winding: camera looks along +z; (x-1,y-1) -> (x,y-1) -> (x,y) is
        // counter-clockwise on screen and faces the sensor.
        indices.push_back(base + diag->second);
        indices.push_back(base + left->second);
        indices.push_back(base + static_cast<std::uint32_t>(i));
        indices.push_back(base + diag->second);
        indices.push_back(base + static_cast<std::uint32_t>(i));
        indices.push_back(base + up->second);
    }

    if (reserved_accounting) {
        budget.release(map_bytes);
    }
    return {};
}

}  // namespace capture
}  // namespace camlidar
