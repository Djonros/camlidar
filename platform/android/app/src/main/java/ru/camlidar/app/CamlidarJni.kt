package ru.camlidar.app

/**
 * JNI bridge to camlidar_core.
 *
 * Native library "camlidar_jni" is built by src/main/cpp/CMakeLists.txt.
 * All methods are static and side-effect free unless documented; capture
 * pipelines will add lifecycle-bound sessions behind the same class.
 */
object CamlidarJni {
    init {
        System.loadLibrary("camlidar_jni")
    }

    /** Semantic version string from the CMake project. */
    external fun coreVersion(): String

    /** Compute backend identifier ("cpu" until Metal/Vulkan land). */
    external fun backendName(): String

    /** Core memory budget in bytes: 40% of the given total device RAM. */
    external fun memoryBudgetBytes(totalRamBytes: Long): Long

    /** CoreError values surfaced to Kotlin (Error.h must stay in sync). */
    const val ERR_OK = 0
    const val ERR_INVALID_ARGUMENT = 1
    const val ERR_OUT_OF_MEMORY = 3
    const val ERR_CANCELLED = 6
    const val ERR_LICENSE_REQUIRED = 7

    /**
     * Verifies and installs a .license file (raw wire bytes, 106).
     * Returns CoreError: ERR_OK, ERR_INVALID_ARGUMENT (damaged/not a
     * license) or ERR_LICENSE_REQUIRED (bad signature / other device /
     * expired - indistinguishable by design, docs/monetization.md).
     * deviceId is 16 raw bytes from DeviceCode.
     */
    external fun licenseInstall(data: ByteArray, nowUnix: Long, deviceId: ByteArray): Int

    /** 0 when an export is currently allowed. */
    external fun licenseCheckExport(): Int

    external fun licenseHas(): Boolean

    /** [installed, product (-1 none / 0 onetime / 1 subscription), issued, expiry]. */
    external fun licenseInfo(): LongArray

    external fun licenseClear()
}
