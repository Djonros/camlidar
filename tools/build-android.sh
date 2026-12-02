#!/usr/bin/env bash
# Builds the Android app (JNI core included) and runs JVM unit tests.
# Requires: Android SDK + NDK, JDK 17. SDK path is taken from
# platform/android/local.properties (sdk.dir) or ANDROID_HOME.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}/platform/android"

if [ -t 0 ]; then
    ./gradlew :app:assembleDebug :app:testDebugUnitTest
else
    ./gradlew.bat :app:assembleDebug :app:testDebugUnitTest
fi

echo "OK: APK at platform/android/app/build/outputs/apk/debug/app-debug.apk"
