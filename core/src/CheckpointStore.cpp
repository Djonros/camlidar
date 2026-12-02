#include "camlidar/pipeline/CheckpointStore.h"

#include <cstring>

namespace camlidar {
namespace pipeline {

std::uint64_t fnv1a64(const void* data, std::size_t size, std::uint64_t seed) noexcept {
    const auto* bytes = static_cast<const unsigned char*>(data);
    std::uint64_t hash = seed;
    for (std::size_t i = 0; i < size; ++i) {
        hash ^= static_cast<std::uint64_t>(bytes[i]);
        hash *= kFnvPrime64;
    }
    return hash;
}

// ---- CheckpointWriter ----

Result<CheckpointWriter, Error> CheckpointWriter::create(const char* path,
                                                         std::uint32_t stage_type_id,
                                                         std::size_t payload_capacity) {
    CheckpointWriter writer;
    const std::uint64_t total = static_cast<std::uint64_t>(sizeof(CheckpointHeader)) +
                                static_cast<std::uint64_t>(payload_capacity);
    auto opened = writer.file_.create(path, total);
    if (!opened) {
        return make_unexpected(opened.error());
    }
    writer.stage_type_id_ = stage_type_id;
    return writer;
}

CheckpointWriter::CheckpointWriter(CheckpointWriter&& other) noexcept
    : file_(std::move(other.file_)),
      stage_type_id_(other.stage_type_id_),
      payload_size_(other.payload_size_),
      payload_hash_(other.payload_hash_),
      finalized_(other.finalized_) {
    other.stage_type_id_ = 0;
    other.payload_size_ = 0;
    other.payload_hash_ = kFnvOffset64;
    other.finalized_ = false;
}

CheckpointWriter& CheckpointWriter::operator=(CheckpointWriter&& other) noexcept {
    if (this != &other) {
        file_ = std::move(other.file_);
        stage_type_id_ = other.stage_type_id_;
        payload_size_ = other.payload_size_;
        payload_hash_ = other.payload_hash_;
        finalized_ = other.finalized_;
        other.stage_type_id_ = 0;
        other.payload_size_ = 0;
        other.payload_hash_ = kFnvOffset64;
        other.finalized_ = false;
    }
    return *this;
}

CheckpointWriter::~CheckpointWriter() = default;

Result<void, Error> CheckpointWriter::write_bytes(const void* data, std::size_t size) {
    if (finalized_) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (data == nullptr && size != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    const std::uint64_t capacity = file_.size() - sizeof(CheckpointHeader);
    if (payload_size_ + static_cast<std::uint64_t>(size) > capacity) {
        return make_unexpected(Error{CoreError::OutOfMemory, 0});
    }
    std::memcpy(file_.data() + sizeof(CheckpointHeader) + payload_size_, data, size);
    payload_hash_ = fnv1a64(data, size, payload_hash_);
    payload_size_ += static_cast<std::uint64_t>(size);
    return {};
}

Result<void, Error> CheckpointWriter::finalize() {
    if (finalized_) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    CheckpointHeader header{};
    header.stage_type_id = stage_type_id_;
    header.payload_size = payload_size_;
    header.payload_hash = payload_hash_;

    std::memcpy(file_.data(), &header, sizeof(header));

    auto flushed = file_.flush();
    if (!flushed) {
        return flushed;
    }
    finalized_ = true;
    return {};
}

// ---- CheckpointReader ----

Result<void, Error> CheckpointReader::open(const char* path, std::uint32_t expected_stage_type_id) {
    auto opened = file_.open(path, ::camlidar::io::MapMode::ReadOnly);
    if (!opened) {
        return opened;
    }
    if (file_.size() < sizeof(CheckpointHeader)) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 0});
    }
    std::memcpy(&header_, file_.data(), sizeof(header_));
    if (header_.magic != kCheckpointMagic) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 1});
    }
    if (header_.format_version != kCheckpointFormatVersion) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 2});
    }
    if (header_.stage_type_id != expected_stage_type_id) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 3});
    }
    if (header_.header_size != sizeof(CheckpointHeader)) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 4});
    }
    if (header_.payload_size > file_.size() - sizeof(CheckpointHeader)) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 5});
    }
    const std::uint64_t actual_hash =
        fnv1a64(file_.data() + sizeof(CheckpointHeader),
                static_cast<std::size_t>(header_.payload_size));
    if (actual_hash != header_.payload_hash) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 6});
    }
    read_offset_ = 0;
    return {};
}

Result<void, Error> CheckpointReader::read_bytes(void* dst, std::size_t size) {
    if (dst == nullptr && size != 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    if (read_offset_ + static_cast<std::uint64_t>(size) > header_.payload_size) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 7});
    }
    std::memcpy(dst,
                file_.data() + sizeof(CheckpointHeader) + read_offset_,
                size);
    read_offset_ += static_cast<std::uint64_t>(size);
    return {};
}

}  // namespace pipeline
}  // namespace camlidar
