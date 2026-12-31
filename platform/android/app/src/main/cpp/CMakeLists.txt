cmake_minimum_required(VERSION 3.22)
project(camlidar_jni LANGUAGES C CXX)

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

# Vendored Ed25519 (C) for offline license verification; seed.c is excluded
# inside that CMakeLists, so no RNG/wincrypt code enters the app.
add_subdirectory(${CAMLIDAR_ROOT_DIR}/third_party/ed25519 ${CMAKE_BINARY_DIR}/ed25519)

add_library(camlidar_jni SHARED
    CamlidarJni.cpp
    CamlidarCapture.cpp
    # Core sources are compiled into the JNI shared object; the JNI layer is
    # the only exported surface (all camlidar symbols stay hidden).
    ${CAMLIDAR_CORE_DIR}/src/Logger.cpp
    # Capture increment: unproject + mesh + fusion feed the scan session.
    ${CAMLIDAR_CORE_DIR}/src/DepthUnprojector.cpp
    ${CAMLIDAR_CORE_DIR}/src/ObjectMask.cpp
    ${CAMLIDAR_CORE_DIR}/src/ScreenSpaceMesher.cpp
    ${CAMLIDAR_CORE_DIR}/src/TsdfVolume.cpp
    ${CAMLIDAR_CORE_DIR}/src/SurfaceExtractor.cpp
    ${CAMLIDAR_CORE_DIR}/src/FusionStage.cpp
    ${CAMLIDAR_CORE_DIR}/src/ScanProfile.cpp
    # F2.8/F2.9: depth filter pipeline + mesh post-processing.
    ${CAMLIDAR_CORE_DIR}/src/DepthFilterStage.cpp
    ${CAMLIDAR_CORE_DIR}/src/MeshCleanup.cpp
    # Export editing overlay: sphere crop / recenter / scale before writers.
    ${CAMLIDAR_CORE_DIR}/src/MeshEdit.cpp
    # Turntable mode: virtual camera poses from the object's rotation.
    ${CAMLIDAR_CORE_DIR}/src/TurntableStage.cpp
    # P1: .cmlscan v1 keyframe-RGB track (device writer).
    ${CAMLIDAR_CORE_DIR}/src/KeyframeTrack.cpp
    # Mesh from keyframe photos, computed on the phone.
    ${CAMLIDAR_CORE_DIR}/src/PhotoReconstruct.cpp
    ${CAMLIDAR_CORE_DIR}/src/MemoryBudget.cpp
    ${CAMLIDAR_CORE_DIR}/src/CheckpointStore.cpp
    ${CAMLIDAR_CORE_DIR}/src/PipelineRunner.cpp
    ${CAMLIDAR_CORE_DIR}/src/PlyWriter.cpp
    ${CAMLIDAR_CORE_DIR}/src/ObjWriter.cpp
    ${CAMLIDAR_CORE_DIR}/src/StlWriter.cpp
    ${CAMLIDAR_CORE_DIR}/src/ModelFile.cpp
    ${CAMLIDAR_CORE_DIR}/src/CpuBackend.cpp
    ${CAMLIDAR_CORE_DIR}/src/MappedFile_posix.cpp
    ${CAMLIDAR_CORE_DIR}/src/LicenseTypes.cpp
    ${CAMLIDAR_CORE_DIR}/src/LicenseVerifier.cpp
    ${CAMLIDAR_CORE_DIR}/src/Entitlement.cpp
)

target_include_directories(camlidar_jni
    PRIVATE
        ${CAMLIDAR_CORE_DIR}/include
        ${_eigen_extract_dir}
)

# App version string for cmlscan.json (kept in sync with build.gradle.kts
# versionName by CI release workflow; update both on a version bump).
target_compile_definitions(camlidar_jni PRIVATE CAMLIDAR_APP_VERSION="0.1.37")

find_library(log-lib log)
target_link_libraries(camlidar_jni PRIVATE ${log-lib} android ed25519)

# Hide all symbols except the explicit JNI exports.
target_compile_options(camlidar_jni PRIVATE -fvisibility=hidden)
target_link_options(camlidar_jni PRIVATE -Wl,--exclude-libs,ALL)
