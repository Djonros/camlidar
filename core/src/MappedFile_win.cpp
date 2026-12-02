#include "camlidar/io/MappedFile.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace camlidar {
namespace io {

struct MappedFile::Impl {
    HANDLE file = INVALID_HANDLE_VALUE;
    HANDLE mapping = nullptr;
};

MappedFile::~MappedFile() {
    close();
}

MappedFile::MappedFile(MappedFile&& other) noexcept
    : impl_(other.impl_), data_(other.data_), size_(other.size_), mode_(other.mode_) {
    other.impl_ = nullptr;
    other.data_ = nullptr;
    other.size_ = 0;
}

MappedFile& MappedFile::operator=(MappedFile&& other) noexcept {
    if (this != &other) {
        close();
        impl_ = other.impl_;
        data_ = other.data_;
        size_ = other.size_;
        mode_ = other.mode_;
        other.impl_ = nullptr;
        other.data_ = nullptr;
        other.size_ = 0;
    }
    return *this;
}

Result<void, Error> MappedFile::open(const char* path, MapMode mode) {
    close();
    if (path == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    Impl* impl = new Impl;

    const DWORD access = (mode == MapMode::ReadOnly) ? GENERIC_READ : (GENERIC_READ | GENERIC_WRITE);
    const DWORD share = (mode == MapMode::ReadOnly) ? FILE_SHARE_READ : 0;
    const DWORD disposition = (mode == MapMode::ReadOnly) ? OPEN_EXISTING : OPEN_ALWAYS;

    // UTF-8 -> wide path conversion.
    const int wlen = MultiByteToWideChar(CP_UTF8, 0, path, -1, nullptr, 0);
    if (wlen <= 0) {
        delete impl;
        return make_unexpected(Error{CoreError::InvalidArgument, static_cast<int>(GetLastError())});
    }
    wchar_t* wpath = static_cast<wchar_t*>(LocalAlloc(LMEM_FIXED, static_cast<size_t>(wlen) * sizeof(wchar_t)));
    if (wpath == nullptr) {
        delete impl;
        return make_unexpected(Error{CoreError::OutOfMemory, static_cast<int>(GetLastError())});
    }
    MultiByteToWideChar(CP_UTF8, 0, path, -1, wpath, wlen);

    impl->file = CreateFileW(wpath, access, share, nullptr, disposition, FILE_ATTRIBUTE_NORMAL, nullptr);
    LocalFree(wpath);
    if (impl->file == INVALID_HANDLE_VALUE) {
        const DWORD err = GetLastError();
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }

    if (mode == MapMode::ReadOnly) {
        LARGE_INTEGER sz;
        if (!GetFileSizeEx(impl->file, &sz)) {
            const DWORD err = GetLastError();
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
        }
        size_ = static_cast<std::uint64_t>(sz.QuadPart);
        if (size_ == 0) {
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, 0});
        }
        impl->mapping = CreateFileMappingW(impl->file, nullptr, PAGE_READONLY, 0, 0, nullptr);
        if (impl->mapping == nullptr) {
            const DWORD err = GetLastError();
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
        }
        data_ = static_cast<std::byte*>(MapViewOfFile(impl->mapping, FILE_MAP_READ, 0, 0, 0));
    } else {
        LARGE_INTEGER sz;
        if (!GetFileSizeEx(impl->file, &sz)) {
            const DWORD err = GetLastError();
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
        }
        size_ = static_cast<std::uint64_t>(sz.QuadPart);
        if (size_ == 0) {
            // Zero-length file cannot be mapped read-write; require create().
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, 0});
        }
        impl->mapping = CreateFileMappingW(impl->file, nullptr, PAGE_READWRITE, 0, 0, nullptr);
        if (impl->mapping == nullptr) {
            const DWORD err = GetLastError();
            CloseHandle(impl->file);
            delete impl;
            return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
        }
        data_ = static_cast<std::byte*>(MapViewOfFile(impl->mapping, FILE_MAP_WRITE, 0, 0, 0));
    }

    if (data_ == nullptr) {
        const DWORD err = GetLastError();
        if (impl->mapping != nullptr) CloseHandle(impl->mapping);
        if (impl->file != INVALID_HANDLE_VALUE) CloseHandle(impl->file);
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }

    impl_ = impl;
    mode_ = static_cast<int>(mode);
    return {};
}

Result<void, Error> MappedFile::create(const char* path, std::uint64_t size) {
    close();
    if (path == nullptr || size == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    Impl* impl = new Impl;

    const int wlen = MultiByteToWideChar(CP_UTF8, 0, path, -1, nullptr, 0);
    if (wlen <= 0) {
        delete impl;
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    wchar_t* wpath = static_cast<wchar_t*>(LocalAlloc(LMEM_FIXED, static_cast<size_t>(wlen) * sizeof(wchar_t)));
    if (wpath == nullptr) {
        delete impl;
        return make_unexpected(Error{CoreError::OutOfMemory, static_cast<int>(GetLastError())});
    }
    MultiByteToWideChar(CP_UTF8, 0, path, -1, wpath, wlen);

    impl->file = CreateFileW(wpath, GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                             CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    LocalFree(wpath);
    if (impl->file == INVALID_HANDLE_VALUE) {
        const DWORD err = GetLastError();
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }

    LARGE_INTEGER li;
    li.QuadPart = static_cast<LONGLONG>(size);
    if (!SetFilePointerEx(impl->file, li, nullptr, FILE_BEGIN)) {
        const DWORD err = GetLastError();
        CloseHandle(impl->file);
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }
    if (!SetEndOfFile(impl->file)) {
        const DWORD err = GetLastError();
        CloseHandle(impl->file);
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }

    impl->mapping = CreateFileMappingW(impl->file, nullptr, PAGE_READWRITE,
                                       static_cast<DWORD>(size >> 32),
                                       static_cast<DWORD>(size & 0xFFFFFFFFu), nullptr);
    if (impl->mapping == nullptr) {
        const DWORD err = GetLastError();
        CloseHandle(impl->file);
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }
    data_ = static_cast<std::byte*>(MapViewOfFile(impl->mapping, FILE_MAP_WRITE, 0, 0, 0));
    if (data_ == nullptr) {
        const DWORD err = GetLastError();
        CloseHandle(impl->mapping);
        CloseHandle(impl->file);
        delete impl;
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(err)});
    }

    impl_ = impl;
    size_ = size;
    mode_ = static_cast<int>(MapMode::ReadWrite);
    return {};
}

void MappedFile::close() noexcept {
    if (impl_ == nullptr) {
        data_ = nullptr;
        size_ = 0;
        return;
    }
    if (data_ != nullptr) {
        UnmapViewOfFile(data_);
        data_ = nullptr;
    }
    if (impl_->mapping != nullptr) {
        CloseHandle(impl_->mapping);
        impl_->mapping = nullptr;
    }
    if (impl_->file != INVALID_HANDLE_VALUE) {
        CloseHandle(impl_->file);
        impl_->file = INVALID_HANDLE_VALUE;
    }
    delete impl_;
    impl_ = nullptr;
    size_ = 0;
}

Result<void, Error> MappedFile::flush() noexcept {
    if (impl_ == nullptr || data_ == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (!FlushViewOfFile(data_, 0)) {
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(GetLastError())});
    }
    if (impl_->mapping != nullptr && !FlushFileBuffers(impl_->file)) {
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(GetLastError())});
    }
    return {};
}

Result<void, Error> MappedFile::resize(std::uint64_t new_size) {
    if (impl_ == nullptr || impl_->file == INVALID_HANDLE_VALUE) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (mode_ != static_cast<int>(MapMode::ReadWrite)) {
        return make_unexpected(Error{CoreError::Unsupported, 0});
    }
    if (new_size == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    if (data_ != nullptr) {
        UnmapViewOfFile(data_);
        data_ = nullptr;
    }
    if (impl_->mapping != nullptr) {
        CloseHandle(impl_->mapping);
        impl_->mapping = nullptr;
    }

    LARGE_INTEGER li;
    li.QuadPart = static_cast<LONGLONG>(new_size);
    if (!SetFilePointerEx(impl_->file, li, nullptr, FILE_BEGIN) || !SetEndOfFile(impl_->file)) {
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(GetLastError())});
    }

    impl_->mapping = CreateFileMappingW(impl_->file, nullptr, PAGE_READWRITE,
                                        static_cast<DWORD>(new_size >> 32),
                                        static_cast<DWORD>(new_size & 0xFFFFFFFFu), nullptr);
    if (impl_->mapping == nullptr) {
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(GetLastError())});
    }
    data_ = static_cast<std::byte*>(MapViewOfFile(impl_->mapping, FILE_MAP_WRITE, 0, 0, 0));
    if (data_ == nullptr) {
        return make_unexpected(Error{CoreError::IoFailure, static_cast<int>(GetLastError())});
    }
    size_ = new_size;
    return {};
}

}  // namespace io
}  // namespace camlidar
