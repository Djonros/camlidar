package ru.camlidar.app

/**
 * JNI bridge to the scan session (CamlidarCapture.cpp). One fusion session
 * per process; all calls must come from the GL render thread (ScanRenderer),
 * mirroring the ARCore update loop. Error codes follow CoreError (Error.h):
 * 0 ok, 1 invalid argument, 3 out of memory, 6 cancelled, 7 license
 * required.
 */
object CamlidarCapture {
    init {
        System.loadLibrary("camlidar_jni")
    }

    /** Creates (or recreates) the fusion session; sets the memory budget. */
    external fun scanStart(totalRamBytes: Long): Int

    /** Drops the session without freeing preview buffers held in Kotlin. */
    external fun scanStop()

    /** Full reset: session + last error. */
    external fun scanReset()

    /**
     * Feeds one CDF3-encoded frame (F2.8: "DFC1" magic; depth + optional
     * confidence plane + tracking state in header flags). The depth filter
     * emits CDF2 into the fusion stage. [length] bytes from the front.
     */
    external fun scanAddFrame(frameBytes: ByteArray, length: Int): Int

    /** [framesFused, pointCount, triangleCount] or null before scanStart. */
    external fun scanStats(): LongArray?

    /** Last CoreError code from any scan call (0 after scanReset). */
    external fun scanGetLastError(): Int

    /** Packed float32 [x,y,z,nx,ny,nz] per point for the GL preview. */
    external fun scanMeshVertices(): FloatArray?

    /** Flat triangle vertex indices (3 per face) for the GL preview. */
    external fun scanMeshIndices(): IntArray?

    /**
     * Writes the fused mesh: format 0 = PLY, 1 = OBJ, 2 = STL (binary).
     * Exporters consult the entitlement gate, so ERR_LICENSE_REQUIRED means
     * "export locked".
     */
    external fun scanExport(pathBytes: ByteArray, format: Int): Int

    /**
     * Sphere volume clip applied from the next fused frame. Returns a
     * CoreError code (invalid radius, no session).
     */
    external fun scanSetVolume(
        enabled: Boolean,
        cx: Double,
        cy: Double,
        cz: Double,
        radius: Double,
    ): Int

    /** Number of in-memory frames kept for reprocess (may be < frames fused). */
    external fun scanFramesStored(): Long

    /**
     * Rebuilds the fusion session and replays stored frames with the current
     * volume. Holds the fusion mutex for the whole replay (same as export).
     */
    external fun scanReprocess(): Int

    /**
     * Turntable mode: the phone stays put, the object rotates. When
     * enabled, the core rewrites frame poses into an orbiting virtual
     * camera so the fusion stage sees a static object. Applies from the
     * next frame; reprocess replays stored frames with the new mode.
     */
    external fun scanSetTurntable(enabled: Boolean): Int
}
