# Host-only developer tool (signing happens outside CI, see
# docs/monetization.md). The root CMakeLists skips this directory for mobile
# system configurations.
add_executable(license-tool
    main.cpp
    ${CMAKE_SOURCE_DIR}/core/src/LicenseTypes.cpp
)

target_include_directories(license-tool PRIVATE ${CMAKE_SOURCE_DIR}/core/include)

target_link_libraries(license-tool
    PRIVATE
        ed25519
        camlidar_warnings
)

target_compile_features(license-tool PRIVATE cxx_std_20)

if(WIN32)
    target_compile_definitions(license-tool PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

if(CAMLIDAR_WARNINGS_AS_ERRORS)
    if(MSVC)
        target_compile_options(license-tool PRIVATE /WX)
    else()
        target_compile_options(license-tool PRIVATE -Werror)
    endif()
endif()
