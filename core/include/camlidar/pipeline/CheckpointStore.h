#pragma once

// Checkpoint serialization on memory-mapped files (crash-safe by design:
// the file survives process death; finalization flips a valid flag).
//
// Layout: [CheckpointHeader(32B)][runner state][stage state][payload hash].
// All POD, little-endian (both target platforms are little-endian; a
// big-endian guard is a compile-time static_assert, not silent corruption).

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/io/MappedFile.h"

namespace camlidar {
namespace pipeline {

inline constexpr std::uint32_t kCheckpointMagic = 0x314D5043;  // "CPM1"
inline constexpr std::uint32_t kCheckpointFormatVersion = 1;
inline constexpr std::uint64_t kFnvOffset64 = 14695981039346656037ULL;
inline constexpr std::uint64_t kFnvPrime64 = 1099511628211ULL;

// FNV-1a 64-bit over raw bytes; deterministic across platforms.
[[nodiscard]] std::uint64_t fnv1a64(const void* data, std::size_t size, std::uint64_t seed = kFnvOffset64) noexcept;

struct CheckpointHeader {
    std::uint32_t magic = kCheckpointMagic;
    std::uint32_t format_version = kCheckpointFormatVersion;
    std::uint32_t stage_type_id = 0;
    std::uint32_t header_size = sizeof(CheckpointHeader);
    std::uint64_t payload_size = 0;  // everything after the header
    std::uint64_t payload_hash = 0;  // FNV-1a over payload, seed kFnvOffset64
};
static_assert(sizeof(CheckpointHeader) == 32, "checkpoint header must stay 32 bytes");
static_assert(std::is_trivially_copyable_v<CheckpointHeader>,
              "checkpoint header is written via memcpy");

class CheckpointWriter {
public:
    // Takes ownership-scope reference; file must not be open elsewhere.
    // Creates/truncates path with capacity for header + payload_capacity bytes.
    [[nodiscard]] static Result<CheckpointWriter, Error> create(const char* path,
                                                                std::uint32_t stage_type_id,
                                                                std::size_t payload_capacity);

    CheckpointWriter(CheckpointWriter&& other) noexcept;
    CheckpointWriter& operator=(CheckpointWriter&& other) noexcept;
    CheckpointWriter(const CheckpointWriter&) = delete;
    CheckpointWriter& operator=(const CheckpointWriter&) = delete;
    ~CheckpointWriter();

    // Appends trivially copyable data (memcpy; no endian conversion).
    template <typename T>
    [[nodiscard]] Result<void, Error> write_pod(const T& value) {
        static_assert(std::is_trivially_copyable_v<T>, "write_pod requires trivially copyable T");
        return write_bytes(&value, sizeof(T));
    }

    [[nodiscard]] Result<void, Error> write_bytes(const void* data, std::size_t size);

    // Writes the final header (sizes + hash) and flushes. After finalize the
    // file is valid for CheckpointReader. Idempotent guard: second call fails.
    [[nodiscard]] Result<void, Error> finalize();

private:
    CheckpointWriter() = default;
    ::camlidar::io::MappedFile file_;
    std::uint32_t stage_type_id_ = 0;
    std::uint64_t payload_size_ = 0;
    std::uint64_t payload_hash_ = kFnvOffset64;
    bool finalized_ = false;
};

class CheckpointReader {
public:
    CheckpointReader() = default;
    ~CheckpointReader() = default;
    CheckpointReader(const CheckpointReader&) = delete;
    CheckpointReader& operator=(const CheckpointReader&) = delete;

    // Opens and validates magic/version/hash; payload must be fully present.
    [[nodiscard]] Result<void, Error> open(const char* path, std::uint32_t expected_stage_type_id);

    [[nodiscard]] std::uint32_t stage_type_id() const noexcept { return header_.stage_type_id; }
    [[nodiscard]] std::uint64_t payload_size() const noexcept { return header_.payload_size; }

    template <typename T>
    [[nodiscard]] Result<void, Error> read_pod(T& out) {
        static_assert(std::is_trivially_copyable_v<T>, "read_pod requires trivially copyable T");
        return read_bytes(&out, sizeof(T));
    }

    [[nodiscard]] Result<void, Error> read_bytes(void* dst, std::size_t size);

private:
    ::camlidar::io::MappedFile file_;
    CheckpointHeader header_{};
    std::uint64_t read_offset_ = 0;
};

}  // namespace pipeline
}  // namespace camlidar
