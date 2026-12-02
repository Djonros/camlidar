#include "camlidar/compute/CpuBackend.h"

#include <cstdlib>
#include <cstring>
#include <new>

namespace camlidar {
namespace compute {

namespace {
constexpr std::size_t kAlignment = 64;  // cache-line alignment for reference kernels

void* aligned_alloc_64(std::size_t size) {
#if defined(_MSC_VER)
    return _aligned_malloc(size, kAlignment);
#else
    return std::aligned_alloc(kAlignment, size);
#endif
}

void aligned_free_64(void* p) noexcept {
#if defined(_MSC_VER)
    _aligned_free(p);
#else
    std::free(p);
#endif
}
}  // namespace

CpuBackend::~CpuBackend() {
    for (auto& slot : slots_) {
        if (slot.data != nullptr) {
            aligned_free_64(slot.data);
            slot.data = nullptr;
        }
    }
}

Result<BufferId, Error> CpuBackend::create_buffer(const BufferDesc& desc) {
    if (desc.size_bytes == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    for (std::size_t i = 0; i < kMaxBuffers; ++i) {
        if (slots_[i].data == nullptr) {
            void* p = aligned_alloc_64(desc.size_bytes);
            if (p == nullptr) {
                return make_unexpected(Error{CoreError::OutOfMemory, 0});
            }
            slots_[i].data = p;
            slots_[i].size_bytes = desc.size_bytes;
            return static_cast<BufferId>(i + 1);  // ids are 1-based; 0 = invalid
        }
    }
    return make_unexpected(Error{CoreError::OutOfMemory, 1});  // table full
}

Result<void, Error> CpuBackend::upload(BufferId id, const void* src, std::size_t size_bytes) {
    if (id == kInvalidBuffer || id > kMaxBuffers || src == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    Slot& slot = slots_[id - 1];
    if (slot.data == nullptr || size_bytes > slot.size_bytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    std::memcpy(slot.data, src, size_bytes);
    return {};
}

Result<void, Error> CpuBackend::read_back(BufferId id, void* dst, std::size_t size_bytes) {
    if (id == kInvalidBuffer || id > kMaxBuffers || dst == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    const Slot& slot = slots_[id - 1];
    if (slot.data == nullptr || size_bytes > slot.size_bytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    std::memcpy(dst, slot.data, size_bytes);
    return {};
}

void CpuBackend::destroy_buffer(BufferId id) noexcept {
    if (id == kInvalidBuffer || id > kMaxBuffers) {
        return;
    }
    Slot& slot = slots_[id - 1];
    if (slot.data != nullptr) {
        aligned_free_64(slot.data);
        slot.data = nullptr;
    }
    slot.size_bytes = 0;
}

Result<void, Error> CpuBackend::register_kernel(const char* kernel_name, CpuKernelFn fn) {
    if (kernel_name == nullptr || fn == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    for (std::size_t i = 0; i < kernel_count_; ++i) {
        if (std::strcmp(kernels_[i].name, kernel_name) == 0) {
            return make_unexpected(Error{CoreError::InvalidArgument, 1});
        }
    }
    if (kernel_count_ >= kMaxKernels) {
        return make_unexpected(Error{CoreError::OutOfMemory, 2});
    }
    kernels_[kernel_count_].name = kernel_name;
    kernels_[kernel_count_].fn = fn;
    ++kernel_count_;
    return {};
}

Result<void, Error> CpuBackend::dispatch(const char* kernel_name, const KernelLaunch& launch) {
    if (kernel_name == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    const KernelEntry* entry = nullptr;
    for (std::size_t i = 0; i < kernel_count_; ++i) {
        if (std::strcmp(kernels_[i].name, kernel_name) == 0) {
            entry = &kernels_[i];
            break;
        }
    }
    if (entry == nullptr) {
        return make_unexpected(Error{CoreError::Unsupported, 0});
    }
    if (launch.buffer_count > KernelLaunch::kMaxBuffers ||
        launch.scalar_count > KernelLaunch::kMaxScalars) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    for (std::uint32_t b = 0; b < launch.buffer_count; ++b) {
        const BufferId id = launch.buffers[b];
        if (id == kInvalidBuffer || id > kMaxBuffers || slots_[id - 1].data == nullptr) {
            return make_unexpected(Error{CoreError::InvalidArgument, 2});
        }
    }

    CpuBufferView views[KernelLaunch::kMaxBuffers] = {};
    for (std::uint32_t b = 0; b < launch.buffer_count; ++b) {
        const Slot& slot = slots_[launch.buffers[b] - 1];
        views[b].data = slot.data;
        views[b].size_bytes = slot.size_bytes;
    }
    return entry->fn(launch, views, launch.buffer_count);
}

Result<void, Error> CpuBackend::wait_idle() noexcept {
    return {};  // CPU kernels complete synchronously inside dispatch()
}

}  // namespace compute
}  // namespace camlidar
