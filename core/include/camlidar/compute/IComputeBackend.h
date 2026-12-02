#pragma once

// Thin compute abstraction over Metal (iOS) and Vulkan compute (Android).
//
// Contract notes:
// - dispatch() enqueues one kernel; wait_idle() blocks until completion.
//   The CPU reference backend runs kernels synchronously inside dispatch().
// - Buffer handles are backend-owned ids; the core never holds raw GPU
//   pointers across frames. Zero-copy import (CVMetalTextureCache /
//   AHardwareBuffer) attaches to create_buffer via backend-specific options
//   in the capture increment; the id-based contract already avoids copies
//   between upload and dispatch.
// - GPU kernels must be deterministic (no atomics-order-dependent math);
//   the CPU implementation of the same kernel is the reference for tests.

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace compute {

enum class BufferUsage : int {
    Storage = 0,   // read/write in kernels
    Uniform = 1,   // small constants
    ReadBack = 2,  // written by kernels, read by CPU
};

struct BufferDesc {
    std::size_t size_bytes = 0;
    BufferUsage usage = BufferUsage::Storage;
};

using BufferId = std::uint64_t;
inline constexpr BufferId kInvalidBuffer = 0;

// Fixed-size scalar slots for kernel parameters. Keep small enough to map to
// Metal setBytes / Vulkan push constants without allocations.
struct ScalarValue {
    enum class Type : int { U32 = 0, U64 = 1, F32 = 2, F64 = 3 };
    Type type;
    union {
        std::uint32_t u32;
        std::uint64_t u64;
        float f32;
        double f64;
    } as;
};

struct KernelLaunch {
    static constexpr std::size_t kMaxBuffers = 8;
    static constexpr std::size_t kMaxScalars = 16;

    BufferId buffers[kMaxBuffers] = {};
    std::uint32_t buffer_count = 0;

    ScalarValue scalars[kMaxScalars] = {};
    std::uint32_t scalar_count = 0;

    // Number of work items; CPU kernels iterate [0, work_items),
    // GPU implementations map this to threadgroup grid.
    std::uint32_t work_items = 0;
};

class IComputeBackend {
public:
    virtual ~IComputeBackend() = default;

    // Stable backend name ("cpu", "metal", "vulkan") for logs and tests.
    [[nodiscard]] virtual const char* name() const noexcept = 0;

    [[nodiscard]] virtual Result<BufferId, Error> create_buffer(const BufferDesc& desc) = 0;
    [[nodiscard]] virtual Result<void, Error> upload(BufferId id, const void* src, std::size_t size_bytes) = 0;
    [[nodiscard]] virtual Result<void, Error> read_back(BufferId id, void* dst, std::size_t size_bytes) = 0;
    virtual void destroy_buffer(BufferId id) noexcept = 0;

    [[nodiscard]] virtual Result<void, Error> dispatch(const char* kernel_name, const KernelLaunch& launch) = 0;
    [[nodiscard]] virtual Result<void, Error> wait_idle() noexcept = 0;
};

}  // namespace compute
}  // namespace camlidar
