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

    // Scan profile enum values shared with core (ScanProfile.h).
    const val PROFILE_AUTO = 0
    const val PROFILE_SMALL = 1
    const val PROFILE_MEDIUM = 2
    const val PROFILE_LARGE = 3
    const val LIGHTING_NORMAL = 0
    const val LIGHTING_LOW = 1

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

    /**
     * Object tap seed (world-space 3D point): every subsequent frame
     * integrates only the depth-continuity region around the point where
     * the seed reprojects in that frame's depth grid. The mask follows the
     * object as the camera moves. Returns a CoreError code.
     */
    external fun scanSetObjectSeed(sx: Double, sy: Double, sz: Double): Int

    /** Removes the object tap seed; the next frame integrates unmasked. */
    external fun scanClearObjectSeed(): Int

    /** Number of in-memory frames kept for reprocess (may be < frames fused). */
    external fun scanFramesStored(): Long

    /** Frames rejected by the 200 MiB replay buffer; >0 means partial replay. */
    external fun scanFramesDropped(): Long

    /**
     * Rebuilds the fusion session and replays stored frames with the current
     * volume. Holds the fusion mutex for the whole replay (same as export).
     */
    external fun scanReprocess(): Int

    /**
     * Applies a scan profile (object class + lighting + measured median
     * distance). [rebuild] forces a fresh TSDF session because voxel size
     * and the depth window are fixed for a FusionStage; without it only the
     * live-settable knobs (depth filter, observation gate, cleanup, mask
     * tolerances) change. Returns
     * [resolved, minMm, maxMm, targetMm, volumeRadiusMm, voxelMm,
     * requestedSize, requestedLighting] or null.
     */
    external fun scanSetProfile(
        size: Int,
        lighting: Int,
        distanceM: Float,
        rebuild: Boolean,
    ): LongArray?

    /** Current profile info; same layout as [scanSetProfile]. */
    external fun scanProfileInfo(): LongArray?

    /**
     * Turntable mode: the phone stays put, the object rotates. When
     * enabled, the core rewrites frame poses into an orbiting virtual
     * camera so the fusion stage sees a static object. Applies from the
     * next frame; reprocess replays stored frames with the new mode.
     */
    external fun scanSetTurntable(enabled: Boolean): Int

    /**
     * Configures the export-edit overlay the viewer shows and scanExport
     * writes: crop the mesh with a sphere (cx, cy, cz, radius) when
     * [cropEnabled], recenter to the bbox center when [recenterEnabled],
     * scale by [scaleFactor] when [scaleEnabled]. Returns a CoreError code.
     */
    external fun scanSetMeshEdit(
        cropEnabled: Boolean,
        cx: Double,
        cy: Double,
        cz: Double,
        radius: Double,
        recenterEnabled: Boolean,
        scaleEnabled: Boolean,
        scaleFactor: Double,
    ): Int

    /**
     * [editVersion, cropDroppedTris, recenteredVerts, scaledVerts,
     * editedPoints, editedTriangles] after applying the overlay; null
     * before scanStart.
     */
    external fun scanMeshEditInfo(): LongArray?

    /** Packed float32 [x,y,z,nx,ny,nz] per point of the EDITED mesh. */
    external fun scanMeshEditedVertices(): FloatArray?

    /** Flat triangle vertex indices (3 per face) of the EDITED mesh. */
    external fun scanMeshEditedIndices(): IntArray?

    /** Vertex colours of the edited mesh, r g b bytes; empty without colour. */
    external fun scanMeshEditedColors(): ByteArray?

    // ---- P1: .cmlscan v1 keyframe-RGB track ----

    /**
     * Enables keyframe-track collection for the next scan (docs/
     * cmlscan-format.md §4a). [maxQuality] = true records full-resolution
     * frames (no downscale); false uses the default budget (2560 px long
     * side, JPEG q 0.85, cap 200 with uniform pose thinning). Call before
     * scanStart.
     */
    external fun scanSetKeyframeTrack(enabled: Boolean, maxQuality: Boolean): Int

    /**
     * Adds one keyframe: [jpeg] blob, world->camera pose as
     * (qw, qx, qy, qz, tx, ty, tz), RGB intrinsics as
     * (fx, fy, cx, cy, width, height), the frame timestamp and its index
     * in the capture stream. Call off the GL thread (the async writer).
     */
    external fun scanAddKeyframe(
        jpeg: ByteArray,
        poseWxyz: DoubleArray,
        intrinsics: DoubleArray,
        width: Int,
        height: Int,
        timestampNs: Long,
        streamIndex: Int,
        quality: Float,
    ): Int

    /** [keyframesStored, droppedByOverflow] for the current track. */
    external fun scanKeyframeTrackStats(): LongArray?

    /**
     * Appends the track (track/NNNNNN.jpg + .meta, spec §4a) to the ZIP
     * archive at [pathBytes] - call it after scanExport wrote the PLY so
     * the archive holds both. Returns a CoreError code.
     */
    external fun scanKeyframeExport(pathBytes: ByteArray): Int

    // ---- mesh from keyframe photos, see PhotoMesher ----

    /** Starts a job; keyframe count, or -1 while another job runs. */
    external fun scanPhotoBegin(): Int

    /** Stages keyframe [index] and returns its JPEG for decoding. */
    external fun scanPhotoLoad(index: Int): ByteArray?

    /** ARGB pixels of the keyframe staged last. */
    external fun scanPhotoSetArgb(argb: IntArray, width: Int, height: Int): Int

    /** Blocking reconstruction; always ends the job. CoreError code. */
    external fun scanPhotoRun(threads: Int): Int

    /** 0..1000 while [scanPhotoRun] works. */
    external fun scanPhotoProgress(): Int

    external fun scanPhotoCancel()

    /** [frames used, tracks, reprojection px * 100, prior f, refined f]. */
    external fun scanPhotoStats(): LongArray?

    /**
     * What the viewer shows: [source, photos used, voxel in 0.1 mm, percent
     * of the object surface completed without photos].
     * Source: 0 depth scan, 1 photos (whole scene), 2 photos (object only),
     * 3 photos (object, floor shown again).
     */
    external fun scanMeshSource(): LongArray?

    /** Shows or hides the floor of a photo mesh, for viewer and export. */
    external fun scanSetPhotoFloor(show: Boolean)

    // ---- saved models, see ModelStore ----

    /** Saves the shown mesh without edits. Off the main thread. CoreError. */
    external fun scanModelSave(pathBytes: ByteArray): Int

    /** Shows a saved model; needs a session (scanStart). CoreError. */
    external fun scanModelLoad(pathBytes: ByteArray): Int

    /** Size of the edited mesh in mm [x, height, z]; null without a mesh. */
    external fun scanMeshSize(): LongArray?
}
