#include "doctest.h"

#include "camlidar/compute/CpuBackend.h"
#include "camlidar/util/DeterministicRandom.h"

#include <cstring>
#include <vector>

namespace {

using camlidar::CoreError;
using camlidar::compute::BufferDesc;
using camlidar::compute::CpuBackend;
using camlidar::compute::CpuBufferView;
using camlidar::compute::KernelLaunch;
using camlidar::compute::ScalarValue;
using camlidar::compute::kInvalidBuffer;

// Reference kernel: dst[i] = src[i] * multiplier + addend (uint32 lanes).
// Demonstrates the kernel contract: no allocations, no exceptions,
// pure function over buffer views + scalar params.
camlidar::Result<void, camlidar::Error> mul_add_kernel(const KernelLaunch& launch,
                                                       const CpuBufferView* buffers,
                                                       std::uint32_t buffer_count) {
    if (buffer_count != 2 || launch.work_items == 0) {
        return camlidar::make_unexpected(camlidar::Error{CoreError::InvalidArgument, 0});
    }
    const auto* src = static_cast<const std::uint32_t*>(buffers[0].data);
    auto* dst = static_cast<std::uint32_t*>(buffers[1].data);
    const std::uint32_t multiplier = launch.scalars[0].as.u32;
    const std::uint32_t addend = launch.scalars[1].as.u32;
    if (buffers[0].size_bytes < launch.work_items * sizeof(std::uint32_t) ||
        buffers[1].size_bytes < launch.work_items * sizeof(std::uint32_t)) {
        return camlidar::make_unexpected(camlidar::Error{CoreError::InvalidArgument, 1});
    }
    for (std::uint32_t i = 0; i < launch.work_items; ++i) {
        dst[i] = src[i] * multiplier + addend;
    }
    return {};
}

// Kernel with deterministic pseudo-random output pinned to the seed.
camlidar::Result<void, camlidar::Error> lcg_fill_kernel(const KernelLaunch& launch,
                                                        const CpuBufferView* buffers,
                                                        std::uint32_t buffer_count) {
    if (buffer_count != 1) {
        return camlidar::make_unexpected(camlidar::Error{CoreError::InvalidArgument, 0});
    }
    auto* dst = static_cast<std::uint32_t*>(buffers[0].data);
    const std::uint32_t seed = launch.scalars[0].as.u32;
    std::uint32_t state = seed;
    for (std::uint32_t i = 0; i < launch.work_items; ++i) {
        state = state * 1664525u + 1013904223u;
        dst[i] = state;
    }
    return {};
}

constexpr const char* kKernelMulAdd = "test.mul_add_u32";
constexpr const char* kKernelLcgFill = "test.lcg_fill_u32";

void register_test_kernels(CpuBackend& backend) {
    CHECK(backend.register_kernel(kKernelMulAdd, &mul_add_kernel).is_ok());
    CHECK(backend.register_kernel(kKernelLcgFill, &lcg_fill_kernel).is_ok());
}

ScalarValue u32_scalar(std::uint32_t v) {
    ScalarValue s{};
    s.type = ScalarValue::Type::U32;
    s.as.u32 = v;
    return s;
}

}  // namespace

TEST_CASE("buffer lifecycle: create, upload, read back, destroy") {
    CpuBackend backend;

    BufferDesc desc;
    desc.size_bytes = 16 * sizeof(std::uint32_t);
    auto buf = backend.create_buffer(desc);
    REQUIRE(buf.is_ok());
    const auto id = buf.value();
    CHECK(id != kInvalidBuffer);

    std::vector<std::uint32_t> host(16);
    for (std::uint32_t i = 0; i < 16; ++i) {
        host[i] = i * 3u + 1u;
    }
    CHECK(backend.upload(id, host.data(), host.size() * sizeof(std::uint32_t)).is_ok());

    std::vector<std::uint32_t> back(16, 0);
    CHECK(backend.read_back(id, back.data(), back.size() * sizeof(std::uint32_t)).is_ok());
    CHECK(std::memcmp(host.data(), back.data(), host.size() * sizeof(std::uint32_t)) == 0);

    backend.destroy_buffer(id);
    // Buffer gone: further ops fail cleanly.
    CHECK(backend.read_back(id, back.data(), back.size() * sizeof(std::uint32_t)).error().code ==
          CoreError::InvalidArgument);
}

TEST_CASE("buffer id 0 is invalid; oversize upload rejected") {
    CpuBackend backend;
    BufferDesc desc;
    desc.size_bytes = 8;
    auto buf = backend.create_buffer(desc);
    REQUIRE(buf.is_ok());

    const std::uint32_t junk[2] = {1, 2};
    CHECK(backend.upload(kInvalidBuffer, junk, sizeof(junk)).error().code ==
          CoreError::InvalidArgument);
    CHECK(backend.upload(buf.value(), junk, sizeof(junk) + 8).error().code ==
          CoreError::InvalidArgument);
}

TEST_CASE("mul_add kernel matches CPU math and respects scalars") {
    CpuBackend backend;
    register_test_kernels(backend);

    constexpr std::uint32_t n = 257;  // non-power-of-two on purpose
    BufferDesc dsrc, ddst;
    dsrc.size_bytes = n * sizeof(std::uint32_t);
    ddst.size_bytes = n * sizeof(std::uint32_t);
    auto src = backend.create_buffer(dsrc);
    auto dst = backend.create_buffer(ddst);
    REQUIRE(src.is_ok());
    REQUIRE(dst.is_ok());

    // Deterministic input values.
    camlidar::DeterministicRandom rng(0xC0FFEE);
    std::vector<std::uint32_t> input(n);
    for (auto& v : input) {
        v = rng.next_u32();
    }
    REQUIRE(backend.upload(src.value(), input.data(), input.size() * sizeof(std::uint32_t)).is_ok());

    KernelLaunch launch;
    launch.buffers[0] = src.value();
    launch.buffers[1] = dst.value();
    launch.buffer_count = 2;
    launch.scalars[0] = u32_scalar(3);
    launch.scalars[1] = u32_scalar(7);
    launch.scalar_count = 2;
    launch.work_items = n;

    auto ran = backend.dispatch(kKernelMulAdd, launch);
    REQUIRE(ran.is_ok());
    CHECK(backend.wait_idle().is_ok());

    std::vector<std::uint32_t> got(n, 0);
    REQUIRE(backend.read_back(dst.value(), got.data(), got.size() * sizeof(std::uint32_t)).is_ok());
    for (std::uint32_t i = 0; i < n; ++i) {
        const std::uint32_t expected = input[i] * 3u + 7u;  // CPU reference math
        CHECK_MESSAGE(got[i] == expected, "lane ", i, ": got ", got[i], ", want ", expected);
    }
}

TEST_CASE("dispatch of unknown kernel fails with Unsupported") {
    CpuBackend backend;
    register_test_kernels(backend);
    KernelLaunch launch;
    auto ran = backend.dispatch("no.such.kernel", launch);
    REQUIRE_FALSE(ran.is_ok());
    CHECK(ran.error().code == CoreError::Unsupported);
}

TEST_CASE("duplicate kernel registration is rejected") {
    CpuBackend backend;
    CHECK(backend.register_kernel("k", &mul_add_kernel).is_ok());
    auto dup = backend.register_kernel("k", &mul_add_kernel);
    CHECK_FALSE(dup.is_ok());
    CHECK(dup.error().code == CoreError::InvalidArgument);
}

TEST_CASE("dispatch validates buffer table size and invalid ids") {
    CpuBackend backend;
    register_test_kernels(backend);

    KernelLaunch launch;
    launch.buffer_count = KernelLaunch::kMaxBuffers + 1;
    CHECK(backend.dispatch(kKernelMulAdd, launch).error().code == CoreError::InvalidArgument);

    launch.buffer_count = 2;
    launch.buffers[0] = kInvalidBuffer;
    launch.buffers[1] = kInvalidBuffer;
    CHECK(backend.dispatch(kKernelMulAdd, launch).error().code == CoreError::InvalidArgument);
}

TEST_CASE("determinism: same seed produces identical output on every run") {
    CpuBackend backend;
    register_test_kernels(backend);

    constexpr std::uint32_t n = 64;
    BufferDesc desc;
    desc.size_bytes = n * sizeof(std::uint32_t);
    auto buf = backend.create_buffer(desc);
    REQUIRE(buf.is_ok());

    auto run_once = [&](std::uint32_t seed, std::vector<std::uint32_t>& out) {
        KernelLaunch launch;
        launch.buffers[0] = buf.value();
        launch.buffer_count = 1;
        launch.scalars[0] = u32_scalar(seed);
        launch.scalar_count = 1;
        launch.work_items = n;
        REQUIRE(backend.dispatch(kKernelLcgFill, launch).is_ok());
        out.resize(n);
        REQUIRE(backend.read_back(buf.value(), out.data(), out.size() * sizeof(std::uint32_t)).is_ok());
    };

    std::vector<std::uint32_t> a, b, c;
    run_once(42, a);
    run_once(42, b);
    run_once(43, c);
    CHECK(a == b);   // identical seed -> identical bytes (rule 5)
    CHECK(a != c);   // different seed -> different stream
}

TEST_CASE("backend reports its name for logs and tests") {
    CpuBackend backend;
    CHECK(std::strcmp(backend.name(), "cpu") == 0);
}
