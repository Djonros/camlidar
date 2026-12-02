#pragma once

// CPU reference compute backend.
//
// Every GPU kernel lands here first (project rule: naive CPU implementation
// + unit test before the GPU version). Buffers are 64-byte-aligned host
// allocations; kernels are plain function pointers over raw buffer views,
// so kernel inner loops contain no virtual calls and no allocations.
// Tests use this backend to verify GPU results against the CPU reference.

#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/compute/IComputeBackend.h"

namespace camlidar {
namespace compute {

// Raw view of one bound buffer, passed to CPU kernels.
struct CpuBufferView {
    void* data = nullptr;
    std::size_t size_bytes = 0;
};

// CPU kernel signature. Must not allocate and must not throw.
// Returns Error only for misuse (bad sizes), never for "not implemented".
using CpuKernelFn = Result<void, Error> (*)(const KernelLaunch& launch,
                                            const CpuBufferView* buffers,
                                            std::uint32_t buffer_count);

class CpuBackend final : public IComputeBackend {
public:
    CpuBackend() = default;
    ~CpuBackend() override;

    CpuBackend(const CpuBackend&) = delete;
    CpuBackend& operator=(const CpuBackend&) = delete;

    [[nodiscard]] const char* name() const noexcept override { return "cpu"; }

    [[nodiscard]] Result<BufferId, Error> create_buffer(const BufferDesc& desc) override;
    [[nodiscard]] Result<void, Error> upload(BufferId id, const void* src, std::size_t size_bytes) override;
    [[nodiscard]] Result<void, Error> read_back(BufferId id, void* dst, std::size_t size_bytes) override;
    void destroy_buffer(BufferId id) noexcept override;

    [[nodiscard]] Result<void, Error> dispatch(const char* kernel_name, const KernelLaunch& launch) override;
    [[nodiscard]] Result<void, Error> wait_idle() noexcept override;

    // Registers a named kernel. Duplicate names are rejected. Callers keep
    // the name pointer alive (string literals only).
    [[nodiscard]] Result<void, Error> register_kernel(const char* kernel_name, CpuKernelFn fn);

private:
    struct Slot {
        void* data = nullptr;      // aligned allocation, nullptr = free
        std::size_t size_bytes = 0;
    };

    struct KernelEntry {
        const char* name = nullptr;
        CpuKernelFn fn = nullptr;
    };

    static constexpr std::size_t kMaxBuffers = 64;
    static constexpr std::size_t kMaxKernels = 32;

    Slot slots_[kMaxBuffers] = {};
    KernelEntry kernels_[kMaxKernels] = {};
    std::size_t kernel_count_ = 0;
};

}  // namespace compute
}  // namespace camlidar
