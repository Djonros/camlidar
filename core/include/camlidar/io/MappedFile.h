#pragma once

// Memory-mapped file access for tiled processing and checkpoints.
//
// Windows: MapViewOfFile; POSIX (iOS/Android/Linux/macOS): mmap.
// The API is read/write on a byte range; ownership stays with the handle.
// Aligned reads/writes via typed views; no copies are made by this class.

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"

namespace camlidar {
namespace io {

enum class MapMode : int {
    ReadOnly,
    ReadWrite,  // file must exist; grows via flush_tail
};

class MappedFile {
public:
    MappedFile() = default;
    ~MappedFile();

    MappedFile(const MappedFile&) = delete;
    MappedFile& operator=(const MappedFile&) = delete;

    MappedFile(MappedFile&& other) noexcept;
    MappedFile& operator=(MappedFile&& other) noexcept;

    // path is UTF-8 on all platforms.
    [[nodiscard]] Result<void, Error> open(const char* path, MapMode mode);

    // Creates or truncates the file to size bytes and maps it read-write.
    [[nodiscard]] Result<void, Error> create(const char* path, std::uint64_t size);

    void close() noexcept;

    [[nodiscard]] bool is_open() const noexcept { return data_ != nullptr; }
    [[nodiscard]] std::uint64_t size() const noexcept { return size_; }

    // Whole-map views; caller checks is_open() and size() first.
    [[nodiscard]] const std::byte* data() const noexcept { return data_; }
    [[nodiscard]] std::byte* data() noexcept { return data_; }

    // Flushes dirty pages to disk. Returns IO failure code on error.
    [[nodiscard]] Result<void, Error> flush() noexcept;

    // Grows a read-write mapping to new_size and remaps in place.
    // Only valid when is_open() and mode was ReadWrite (or created).
    [[nodiscard]] Result<void, Error> resize(std::uint64_t new_size);

private:
    struct Impl;
    Impl* impl_ = nullptr;  // platform struct; allocated in open/create
    std::byte* data_ = nullptr;
    std::uint64_t size_ = 0;
    int mode_ = static_cast<int>(MapMode::ReadOnly);
};

}  // namespace io
}  // namespace camlidar
