cmake_minimum_required(VERSION 3.22)
project(camlidar_jni LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# cpp -> main -> src -> app -> android -> platform -> repo root: six levels.
set(CAMLIDAR_CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../core)
set(CAMLIDAR_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../)

# Extract vendored Eigen (header-only) once per build tree.
set(_eigen_extract_dir "${CMAKE_BINARY_DIR}/_deps/eigen-3.4.0")
if(NOT EXISTS "${_eigen_extract_dir}/signature_of_eigen3_matrix_library")
    file(ARCHIVE_EXTRACT
        INPUT "${CAMLIDAR_ROOT_DIR}/third_party/eigen/eigen-3.4.0.tar.gz"
        DESTINATION "${CMAKE_BINARY_DIR}/_deps")
endif()

add_library(camlidar_jni SHARED
    CamlidarJni.cpp
    # Core sources are compiled into the JNI shared object; the JNI layer is
    # the only exported surface (all camlidar symbols stay hidden).
    ${CAMLIDAR_CORE_DIR}/src/Logger.cpp
    ${CAMLIDAR_CORE_DIR}/src/MemoryBudget.cpp
    ${CAMLIDAR_CORE_DIR}/src/CheckpointStore.cpp
    ${CAMLIDAR_CORE_DIR}/src/PipelineRunner.cpp
    ${CAMLIDAR_CORE_DIR}/src/PlyWriter.cpp
    ${CAMLIDAR_CORE_DIR}/src/CpuBackend.cpp
    ${CAMLIDAR_CORE_DIR}/src/MappedFile_posix.cpp
)

target_include_directories(camlidar_jni
    PRIVATE
        ${CAMLIDAR_CORE_DIR}/include
        ${_eigen_extract_dir}
)

find_library(log-lib log)
target_link_libraries(camlidar_jni PRIVATE ${log-lib} android)

# Hide all symbols except the explicit JNI exports.
target_compile_options(camlidar_jni PRIVATE -fvisibility=hidden)
target_link_options(camlidar_jni PRIVATE -Wl,--exclude-libs,ALL)
