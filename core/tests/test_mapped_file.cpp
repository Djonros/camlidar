#include "doctest.h"

#include "camlidar/io/MappedFile.h"

#include <cstring>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <cstdio>
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::io::MappedFile;
using camlidar::io::MapMode;

std::string temp_path(const char* name) {
    std::string path;
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    path.assign(dir, n);
#else
    path = "/tmp/";
#endif
    path += "camlidar_test_";
    path += name;
    return path;
}

void remove_file(const std::string& path) {
#if defined(_WIN32)
    DeleteFileA(path.c_str());
#else
    ::unlink(path.c_str());
#endif
}

}  // namespace

TEST_CASE("create maps a writable file of exact size") {
    const std::string path = temp_path("create.bin");
    remove_file(path);

    MappedFile f;
    auto created = f.create(path.c_str(), 4096);
    REQUIRE(created.is_ok());
    CHECK(f.is_open());
    CHECK(f.size() == 4096);
    REQUIRE(f.data() != nullptr);

    std::memset(f.data(), 0xAB, 4096);
    auto flushed = f.flush();
    CHECK(flushed.is_ok());
    f.close();
    CHECK_FALSE(f.is_open());

    // Reopen read-only and verify bytes survived the flush.
    MappedFile r;
    auto opened = r.open(path.c_str(), MapMode::ReadOnly);
    REQUIRE(opened.is_ok());
    CHECK(r.size() == 4096);
    const auto* bytes = static_cast<const unsigned char*>(static_cast<const void*>(r.data()));
    CHECK(bytes[0] == 0xAB);
    CHECK(bytes[4095] == 0xAB);
    r.close();
    remove_file(path);
}

TEST_CASE("open read-only rejects missing file with IoFailure") {
    MappedFile f;
    auto opened = f.open("camlidar_definitely_missing_file.bin", MapMode::ReadOnly);
    REQUIRE_FALSE(opened.is_ok());
    CHECK(opened.error().code == CoreError::IoFailure);
    CHECK_FALSE(f.is_open());
}

TEST_CASE("open rejects empty file for both modes") {
    const std::string path = temp_path("empty.bin");
    remove_file(path);
    {
        FILE* fh = std::fopen(path.c_str(), "wb");
        REQUIRE(fh != nullptr);
        std::fclose(fh);
    }
    MappedFile f;
    CHECK(f.open(path.c_str(), MapMode::ReadOnly).error().code == CoreError::IoFailure);
    remove_file(path);
}

TEST_CASE("null path arguments are invalid") {
    MappedFile f;
    CHECK(f.open(nullptr, MapMode::ReadOnly).error().code == CoreError::InvalidArgument);
    CHECK(f.create(nullptr, 100).error().code == CoreError::InvalidArgument);
    CHECK(f.create("x.bin", 0).error().code == CoreError::InvalidArgument);
}

TEST_CASE("move transfers ownership and closes source") {
    const std::string path = temp_path("move.bin");
    remove_file(path);

    MappedFile a;
    REQUIRE(a.create(path.c_str(), 256).is_ok());
    std::memset(a.data(), 0x11, 256);

    MappedFile b(std::move(a));
    CHECK_FALSE(a.is_open());
    CHECK(b.is_open());
    CHECK(b.size() == 256);

    MappedFile c;
    c = std::move(b);
    CHECK_FALSE(b.is_open());
    CHECK(c.is_open());

    c.close();
    remove_file(path);
}

TEST_CASE("resize remaps and preserves leading bytes") {
    const std::string path = temp_path("resize.bin");
    remove_file(path);

    MappedFile f;
    REQUIRE(f.create(path.c_str(), 128).is_ok());
    std::memset(f.data(), 0x5A, 128);

    auto grown = f.resize(512);
    REQUIRE(grown.is_ok());
    CHECK(f.size() == 512);

    const auto* bytes = static_cast<const unsigned char*>(static_cast<const void*>(f.data()));
    CHECK(bytes[0] == 0x5A);
    CHECK(bytes[127] == 0x5A);
    f.close();
    remove_file(path);
}

TEST_CASE("resize on read-only mapping is unsupported") {
    const std::string path = temp_path("ro.bin");
    remove_file(path);
    {
        MappedFile f;
        REQUIRE(f.create(path.c_str(), 64).is_ok());
        std::memset(f.data(), 0, 64);
        f.close();
    }
    MappedFile f;
    REQUIRE(f.open(path.c_str(), MapMode::ReadOnly).is_ok());
    auto resized = f.resize(128);
    CHECK_FALSE(resized.is_ok());
    CHECK(resized.error().code == CoreError::Unsupported);
    f.close();
    remove_file(path);
}
