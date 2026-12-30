set(CAMLIDAR_BUILD_TESTS ON CACHE BOOL "" FORCE)

add_executable(camlidar_core_tests
    test_main.cpp
    test_result.cpp
    test_logger.cpp
    test_memory_budget.cpp
    test_mapped_file.cpp
    test_checkpoint_pipeline.cpp
    test_ply_writer.cpp
    test_obj_writer.cpp
    test_stl_writer.cpp
    test_model_file.cpp
    test_cpu_backend.cpp
    test_license.cpp
    test_capture_source.cpp
    test_fusion.cpp
    test_noise_bench.cpp
    test_meshing.cpp
    test_object_mask.cpp
    test_tsdf_volume.cpp
    test_depth_filter.cpp
    test_turntable.cpp
    test_mesh_cleanup.cpp
    test_mesh_edit.cpp
    test_scan_profile.cpp
    test_keyframe_track.cpp
    test_photo_reconstruct.cpp
)

target_include_directories(camlidar_core_tests PRIVATE ${CMAKE_SOURCE_DIR}/third_party/doctest)

target_link_libraries(camlidar_core_tests
    PRIVATE
        camlidar::core
        ed25519
        camlidar_warnings
)

# doctest needs exceptions internally; the core library stays exception-free
# by policy (no throw/try anywhere under core/include and core/src).
if(MSVC)
    target_compile_options(camlidar_core_tests PRIVATE /EHsc)
endif()

find_package(Threads)
if(Threads_FOUND)
    target_link_libraries(camlidar_core_tests PRIVATE Threads::Threads)
endif()

add_test(NAME camlidar_core_tests COMMAND camlidar_core_tests)

# The Xcode generator requires a bundle identifier for every target and
# refuses to sign ad-hoc test bundles without a team. These attributes are
# ignored by all other generators; ctest still executes the binary directly.
set_target_properties(camlidar_core_tests PROPERTIES
    XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "ru.camlidar.core.tests"
    XCODE_ATTRIBUTE_CODE_SIGNING_ALLOWED "NO")
