add_library(camlidar_core STATIC
    src/Logger.cpp
    src/MemoryBudget.cpp
    src/CheckpointStore.cpp
    src/PipelineRunner.cpp
    src/PlyWriter.cpp
    src/ObjWriter.cpp
    src/StlWriter.cpp
    src/ModelFile.cpp
    src/CpuBackend.cpp
    src/LicenseTypes.cpp
    src/LicenseVerifier.cpp
    src/Entitlement.cpp
    src/SyntheticFrameSource.cpp
    src/DepthUnprojector.cpp
    src/ObjectMask.cpp
    src/ScreenSpaceMesher.cpp
    src/TsdfVolume.cpp
    src/SurfaceExtractor.cpp
    src/FusionStage.cpp
    src/DepthFilterStage.cpp
    src/TurntableStage.cpp
    src/MeshCleanup.cpp
    src/MeshEdit.cpp
    src/ScanProfile.cpp
    src/KeyframeTrack.cpp
    src/PhotoReconstruct.cpp
)

if(WIN32)
    target_sources(camlidar_core PRIVATE src/MappedFile_win.cpp)
elseif(APPLE OR UNIX)
    target_sources(camlidar_core PRIVATE src/MappedFile_posix.cpp)
endif()

add_library(camlidar::core ALIAS camlidar_core)

target_include_directories(camlidar_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(camlidar_core
    PUBLIC
        Eigen3::Eigen
    PRIVATE
        ed25519
        camlidar_warnings
)

target_compile_features(camlidar_core PUBLIC cxx_std_20)

if(WIN32)
    target_compile_definitions(camlidar_core PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _CRT_SECURE_NO_WARNINGS)
elseif(APPLE OR UNIX)
    target_compile_definitions(camlidar_core PRIVATE _POSIX_C_SOURCE=200809L)
endif()

if(APPLE)
    # Eigen 3.4.0 expects alloca to be predeclared; newer Apple SDKs stopped
    # leaking the declaration from libc headers (Xcode 15+). PUBLIC: the
    # consumers (tests, app targets) include Eigen headers as well.
    target_compile_options(camlidar_core PUBLIC -include alloca.h)
endif()

# Warnings-as-errors applies to core sources only; test TUs (doctest) stay
# advisory so a third-party header cannot block the test suite.
if(CAMLIDAR_WARNINGS_AS_ERRORS)
    if(MSVC)
        target_compile_options(camlidar_core PRIVATE /WX)
    else()
        target_compile_options(camlidar_core PRIVATE -Werror)
    endif()
endif()

# --- Eigen (vendored tarball, header-only) ---
set(_eigen_extract_dir "${CMAKE_BINARY_DIR}/_deps/eigen-3.4.0")
if(NOT EXISTS "${_eigen_extract_dir}/signature_of_eigen3_matrix_library")
    file(ARCHIVE_EXTRACT
        INPUT "${CMAKE_SOURCE_DIR}/third_party/eigen/eigen-3.4.0.tar.gz"
        DESTINATION "${CMAKE_BINARY_DIR}/_deps")
endif()
add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
set_target_properties(Eigen3::Eigen PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${_eigen_extract_dir}")

# --- Tests ---
if(CAMLIDAR_BUILD_TESTS)
    add_subdirectory(tests)
endif()
