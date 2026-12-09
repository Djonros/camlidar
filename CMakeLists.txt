cmake_minimum_required(VERSION 3.25)

project(camlidar
    VERSION 0.1.22
    DESCRIPTION "Camlidar - mobile 3D scanning core"
    LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CAMLIDAR_WARNINGS_AS_ERRORS ON CACHE BOOL "Treat compiler warnings as errors")
set(CAMLIDAR_BUILD_TESTS ON CACHE BOOL "Build camlidar core unit tests")

include(cmake/CompilerWarnings.cmake)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CAMLIDAR_BUILD_TESTS)
    enable_testing()
endif()

# Vendored Ed25519 (C): license signature verification (docs/monetization.md).
add_subdirectory(third_party/ed25519)
add_subdirectory(core)

# Host-only developer tooling; device toolchains (iOS, Android) skip it.
if(NOT CMAKE_SYSTEM_NAME MATCHES "^(iOS|Android)$")
    add_subdirectory(tools/license-tool)
endif()
