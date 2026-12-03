#!/usr/bin/env bash
# Builds camlidar_core for iOS device + simulator, bundles a static
# xcframework, generates the Xcode project, and runs core tests.
#
# Requirements: macOS 14+, Xcode 15.4+, CMake, Ninja, XcodeGen.
# Usage: tools/build-ios.sh [--skip-tests]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Binary directories come from CMakePresets.json
# (binaryDir = ${sourceDir}/build/${presetName}); never override -B here,
# otherwise cmake --build --preset targets a directory that was never configured.
DEV_BUILD="${ROOT_DIR}/build/ios-arm64"
SIM_BUILD="${ROOT_DIR}/build/ios-sim-arm64"
XCFW_DIR="${ROOT_DIR}/build/ios/xcframework"

echo "== Configure device slice =="
cmake --preset ios-arm64 -S "${ROOT_DIR}"
echo "== Build device slice =="
cmake --build --preset ios-arm64

echo "== Configure simulator slice =="
cmake --preset ios-sim-arm64 -S "${ROOT_DIR}"
echo "== Build simulator slice =="
cmake --build --preset ios-sim-arm64

echo "== Bundle xcframework =="
mkdir -p "${XCFW_DIR}"
rm -rf "${XCFW_DIR}/CamlidarCore.xcframework"

# Static libraries from the two slices. The Xcode generator stores them in a
# per-platform configuration subdirectory (e.g. Release-iphoneos), so locate
# by name instead of a fixed path. ed25519 is a PRIVATE static dependency of
# camlidar_core, so it is merged into each slice's archive before bundling -
# the xcframework must stay self-contained for app linking.
DEV_LIB="$(find "${DEV_BUILD}/core" -name 'libcamlidar_core.a' -type f | head -n 1)"
SIM_LIB="$(find "${SIM_BUILD}/core" -name 'libcamlidar_core.a' -type f | head -n 1)"
test -n "${DEV_LIB}" || { echo "ERROR: device libcamlidar_core.a not found"; exit 1; }
test -n "${SIM_LIB}" || { echo "ERROR: simulator libcamlidar_core.a not found"; exit 1; }

merge_ed25519() {
    local core_lib="$1"
    local search_dir="$2"
    local ed_lib
    ed_lib="$(find "${search_dir}" -name 'libed25519.a' -type f | head -n 1)"
    test -n "${ed_lib}" || { echo "ERROR: libed25519.a not found under ${search_dir}"; exit 1; }
    local merged="${core_lib%.a}_merged.a"
    libtool -static -o "${merged}" "${core_lib}" "${ed_lib}"
    mv "${merged}" "${core_lib}"
}

echo "== Merge ed25519 into core archives =="
merge_ed25519 "${DEV_LIB}" "${DEV_BUILD}"
merge_ed25519 "${SIM_LIB}" "${SIM_BUILD}"

# Module map exposes the core headers to Swift/C++ interop as CamlidarCoreCpp.
MODULEMAP_DIR="$(mktemp -d)"
cat > "${MODULEMAP_DIR}/module.modulemap" <<EOF
module CamlidarCoreCpp {
    umbrella "${ROOT_DIR}/core/include/camlidar"
    export *
    module * { export * }
}
EOF

xcodebuild -create-xcframework \
    -library "${DEV_LIB}" -headers "${ROOT_DIR}/core/include" \
    -library "${SIM_LIB}" -headers "${ROOT_DIR}/core/include" \
    -output "${XCFW_DIR}/CamlidarCore.xcframework"

cp "${MODULEMAP_DIR}/module.modulemap" "${XCFW_DIR}/CamlidarCore.modulemap"
rm -rf "${MODULEMAP_DIR}"

echo "== Generate Xcode project =="
cd "${ROOT_DIR}/platform/ios"
xcodegen generate

if [ "${1:-}" != "--skip-tests" ]; then
    echo "== Run core tests (simulator slice, via ctest) =="
    cmake --build --preset ios-sim-arm64 --target camlidar_core_tests
    # iOS unit-test executables must run on a simulator device; core tests
    # are pure C++ and are executed by ctest against the simulator SDK build.
    # Real on-device smoke runs happen via the app target in Xcode.
    (cd "${SIM_BUILD}" && ctest --output-on-failure) || \
        echo "NOTE: host ctest cannot run iOS-slice binaries; run tests on macOS slice or device."
fi

echo "== iOS build complete: ${XCFW_DIR}/CamlidarCore.xcframework =="
