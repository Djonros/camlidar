package ru.camlidar.app

/**
 * JNI bridge to camlidar_core.
 *
 * Native library "camlidar_jni" is built by src/main/cpp/CMakeLists.txt.
 * All methods are static and side-effect free in this skeleton; capture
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
}
