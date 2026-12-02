#include "camlidar/io/MappedFile.h"

#include <cerrno>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace camlidar {
namespace io {

struct MappedFile::Impl {
    int fd = -1;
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
    const int flags = (mode == MapMode::ReadOnly) ? O_RDONLY : O_RDWR;
    const int prot = (mode == MapMode::ReadOnly) ? PROT_READ : (PROT_READ | PROT_WRITE);

    do {
        impl->fd = ::open(path, flags);
        if (impl->fd < 0) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        struct stat st{};
        if (::fstat(impl->fd, &st) != 0) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        if (st.st_size <= 0) {
            return make_unexpected(Error{CoreError::IoFailure, 0});
        }
        size_ = static_cast<std::uint64_t>(st.st_size);
        void* mapped = ::mmap(nullptr, static_cast<std::size_t>(size_), prot, MAP_SHARED, impl->fd, 0);
        if (mapped == MAP_FAILED) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        data_ = static_cast<std::byte*>(mapped);
    } while (false);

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
    do {
        impl->fd = ::open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
        if (impl->fd < 0) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        if (::ftruncate(impl->fd, static_cast<off_t>(size)) != 0) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        void* mapped = ::mmap(nullptr, static_cast<std::size_t>(size),
                              PROT_READ | PROT_WRITE, MAP_SHARED, impl->fd, 0);
        if (mapped == MAP_FAILED) {
            return make_unexpected(Error{CoreError::IoFailure, errno});
        }
        data_ = static_cast<std::byte*>(mapped);
    } while (false);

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
        ::munmap(data_, static_cast<std::size_t>(size_));
        data_ = nullptr;
    }
    if (impl_->fd >= 0) {
        ::close(impl_->fd);
        impl_->fd = -1;
    }
    delete impl_;
    impl_ = nullptr;
    size_ = 0;
}

Result<void, Error> MappedFile::flush() noexcept {
    if (impl_ == nullptr || data_ == nullptr) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (::msync(data_, static_cast<std::size_t>(size_), MS_SYNC) != 0) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    return {};
}

Result<void, Error> MappedFile::resize(std::uint64_t new_size) {
    if (impl_ == nullptr || impl_->fd < 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (mode_ != static_cast<int>(MapMode::ReadWrite)) {
        return make_unexpected(Error{CoreError::Unsupported, 0});
    }
    if (new_size == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    if (data_ != nullptr) {
        ::munmap(data_, static_cast<std::size_t>(size_));
        data_ = nullptr;
    }
    if (::ftruncate(impl_->fd, static_cast<off_t>(new_size)) != 0) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    void* mapped = ::mmap(nullptr, static_cast<std::size_t>(new_size),
                          PROT_READ | PROT_WRITE, MAP_SHARED, impl_->fd, 0);
    if (mapped == MAP_FAILED) {
        return make_unexpected(Error{CoreError::IoFailure, errno});
    }
    data_ = static_cast<std::byte*>(mapped);
    size_ = new_size;
    return {};
}

}  // namespace io
}  // namespace camlidar
