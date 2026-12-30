package ru.camlidar.app

import android.content.Context
import android.graphics.Bitmap
import android.media.Image
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import com.google.ar.core.CameraConfigFilter
import com.google.ar.core.Config
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.google.ar.core.exceptions.NotTrackingException
import com.google.ar.core.exceptions.NotYetAvailableException
import com.google.ar.core.exceptions.TextureNotSetException
import com.google.ar.core.exceptions.UnavailableApkTooOldException
import com.google.ar.core.exceptions.UnavailableArcoreNotInstalledException
import com.google.ar.core.exceptions.UnavailableDeviceNotCompatibleException
import com.google.ar.core.exceptions.UnavailableSdkTooOldException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Capture control surfaced to the UI: IDLE waits for Start, ARMED waits
 * for active tracking (start-on-aim), CAPTURING feeds the fusion stage,
 * PAUSED stops feeding frames but keeps the accumulated cloud.
 */
enum class CaptureState { IDLE, ARMED, CAPTURING, PAUSED }

data class VolumeState(
    val enabled: Boolean = false,
    val cx: Double = 0.0,
    val cy: Double = 0.0,
    val cz: Double = 0.0,
    val radius: Double = ArCoreMath.VOLUME_DEFAULT_RADIUS,
)

/**
 * ARCore capture loop (docs/architecture.md, capture increment) plus the
 * free 3D point-cloud preview.
 *
 * Threading mirrors canonical ARCore apps: the session lives on the GL
 * thread; onDrawFrame calls session.update(), converts the depth image to
 * CDF2 bytes and feeds CamlidarCapture. Compose reads stats through the
 * callback, always marshalled onto the main thread.
 */
class ScanRenderer(
    private val context: Context,
    private val onStats: (
        frames: Long,
        points: Long,
        triangles: Long,
        gatePermille: Long,
        tracking: Boolean,
        capturing: Boolean,
        rawDepth: Boolean,
    ) -> Unit,
    private val onCaptureState: (state: CaptureState) -> Unit,
    private val onError: (message: String) -> Unit,
    private val onVolumeInfo: (enabled: Boolean, radius: Double, distM: Double) -> Unit,
    private val onObjectSeed: (seeded: Boolean) -> Unit = {},
    // Measured working distance: median depth of the central third (m) and
    // the share of valid depth pixels. Feeds the "closer / farther" line and
    // the one-shot Auto profile resolution.
    private val onDistance: (distanceM: Double, validRatio: Double) -> Unit = { _, _ -> },
    // [resolved, minMm, maxMm, targetMm, volumeRadiusMm, voxelMm].
    private val onProfileInfo: (info: LongArray) -> Unit = {},
    // Camera pose of every photo handed to the keyframe track (GL thread).
    private val onCoveragePose: (corePose: DoubleArray) -> Unit = {},
) : GLSurfaceView.Renderer {

    // ARCore Session is not thread-safe: lifecycle callbacks run on the
    // main thread while onDrawFrame/onSurfaceChanged run on the GL thread.
    // Every session access below takes this lock (canonical ARCore sample
    // pattern); resume() racing update() crashes natively otherwise.
    private val sessionLock = Any()
    private var session: Session? = null

    // CameraNotAvailable from resume() is documented as "camera isn't
    // available yet" - transient. A half-built session that failed resume()
    // never recovers by calling resume() again: discard the whole native
    // session and build a fresh one after a short backoff.
    @Volatile private var retryAttempts: Int = 0
    private val retryRunnable = Runnable { startSession() }

    // Dedupe error posts: the GL thread would otherwise re-post the same
    // code every frame until the retry lands.
    @Volatile private var lastPostedError: String? = null

    // Compose state must only be written on the main thread; the GL thread
    // posts through this handler.
    private val mainHandler = Handler(Looper.getMainLooper())

    // Capture gate: the fusion stage only receives frames in CAPTURING.
    // Written from the main thread (UI buttons); read on the GL thread, so
    // it is volatile. Set before CamlidarCapture.scanStart so a frame
    // raced through captureFrame never lands in a session the user
    // already stopped.
    @Volatile private var captureState: CaptureState = CaptureState.IDLE

    // Frame gate against unbounded cloud growth (see captureFrame): a frame
    // is fused only when the camera pose moved enough since the last fused
    // one, or after this many captured-but-skipped frames as a fallback.
    // Written on the GL thread; reset from the main thread (stop/reset), so
    // both are volatile.
    @Volatile private var lastFusedPose = DoubleArray(0)
    @Volatile private var framesSinceFused = 0

    // Capture-side reusable buffers (GL thread only).
    private var depthMeters: FloatArray = FloatArray(0)
    private var frameBytes: ByteArray = ByteArray(0)
    private var confidenceBytes: ByteArray = ByteArray(0)
    private var lastDepthMm: IntArray = IntArray(0)

    // P1 keyframe-RGB track state. The gate mirrors the fusion keyframe
    // gate (1 deg / 1 cm, same KEYFRAME_* constants) but tracks the last
    // KEYFRAME (not fused frame) independently: the track and the TSDF
    // gate must admit the same events for the spec's "same keyframes"
    // rule, while turntable mode skips the track (the camera pose is
    // frozen, RGB frames would be duplicates).
    // GL thread writes the decision; the writer thread consumes the
    // encoded payload through the queue.
    // On by default: the photos feed the on-phone photo mesh and .cmlscan.
    @Volatile private var keyframeTrackEnabled = true
    private var lastKeyframePose = DoubleArray(0)
    // The depth mesh is a debugging aid since photos make the model: hidden
    // it is not extracted either, which keeps the phone cooler.
    @Volatile private var draftVisible = false
    private var keyframeStreamIndex = 0
    private var keyframeDroppedByQueue = 0
    // Frames the CPU camera image was unavailable for (device-dependent);
    // surfaced once + every 100th so an empty track is diagnosable.
    @Volatile private var keyframeImageDrops = 0L
    // Budget (docs §4a): default 2560 px long side; "max quality" = 0 (no
    // downscale). JPEG quality 0.85 both ways; the 200-record cap lives in
    // the core track (uniform pose thinning there).
    @Volatile private var keyframeMaxLongSidePx = 2560
    private val keyframeJpegQuality = 85
    private val keyframeQueue: java.util.concurrent.BlockingQueue<KeyframeJob> =
        java.util.concurrent.LinkedBlockingQueue(2)
    private var keyframeWriter: Thread? = null
    // Writer-side reusable buffers (keyframe writer thread only).
    private var kfArgb: IntArray = IntArray(0)
    private var kfOutBuffer: java.io.ByteArrayOutputStream =
        java.io.ByteArrayOutputStream(1 shl 20)

    // Timestamp of the last accepted raw depth image. The reprojection
    // guard compares against THIS, not the camera frame timestamp: on many
    // devices raw depth is produced by a separate sensor at its own sample
    // times, so image.timestamp never equals frame.timestamp and a naive
    // equality check silently drops 100% of depth frames ("nothing
    // scans"). Only an exact repeat of the already-accepted timestamp is
    // a true reprojection duplicate and is skipped.
    private var lastRawDepthTimestamp = Long.MIN_VALUE

    // Depth mode of the live session (GL thread only): true = RAW_DEPTH
    // with a confidence plane (Google raw-depth recipe); false = AUTOMATIC
    // fallback without confidence - the F2.8 confidence gate passes all.
    private var rawDepthMode = false
    // GL-thread diagnostics: how many depth images the reprojection guard
    // skipped as exact duplicates. Surfaced in the stats line so a "no
    // points grow" report can be triaged without adb.
    @Volatile private var rawDepthDupSkips = 0L
    // Stale-reprojection skips (depth timestamp differs from the camera
    // frame's): ARCore re-renders the last depth image under a new pose -
    // fusing that data smears the shape. Counted for the stats triage.
    @Volatile private var rawDepthReprojSkips = 0L
    // Consecutive depth-vs-frame timestamp mismatches (GL thread): 5 in a
    // row flips rawDepthNeverMatchesFrameTs on.
    private var rawDepthMismatchStreak = 0
    // Devices where image.timestamp NEVER equals frame.timestamp (separate
    // depth sensor clock): detected after the first N frames; those fall
    // back to accept-new-ts (the v0.1.11 recipe).
    @Volatile private var rawDepthNeverMatchesFrameTs = false
    private var lastDepthW = 0
    private var lastDepthH = 0
    private var lastIntrinsics = DoubleArray(4)
    private var lastCorePose = DoubleArray(0)
    private var lastViewW = 1
    private var lastViewH = 1

    @Volatile private var volume = VolumeState()
    @Volatile private var pendingAutoCenter = false
    @Volatile private var pendingTap: Pair<Float, Float>? = null

    // Object scan mode (v0.1.19): taps place a 3D object seed instead of
    // moving the volume clip sphere; the core integrates only the
    // depth-continuity region around the seed. Written from the UI thread,
    // read on the GL thread.
    @Volatile private var objectMode = false
    @Volatile private var objectSeeded = false

    // Turntable mode: the phone stays put, the object rotates (v0.1.13).
    // The core turntable stage rewrites frame poses into an orbiting
    // virtual camera; the Kotlin keyframe gate is bypassed because the
    // emission gate lives in the stage (measured object rotation). Written
    // from the UI thread, read on the GL thread.
    @Volatile private var turntableMode = false

    // Scan profile (v0.1.29): the user's object class + lighting choice and
    // the guidance data the core resolved for it. Auto is re-resolved once
    // from the first measured distance when a scan starts from scratch.
    @Volatile private var profileSize = CamlidarCapture.PROFILE_AUTO
    @Volatile private var lowLight = false
    @Volatile private var profileVolumeRadius = ArCoreMath.VOLUME_DEFAULT_RADIUS
    @Volatile private var lastMedianM = 0.0
    @Volatile private var lastValidRatio = 0.0
    @Volatile private var autoProfileResolved = false
    private var framesSinceDistance = 0
    // Frames skipped after Start while Auto waits for a usable distance.
    private var autoWaitFrames = 0
    // The user tapped a scan centre: Start must not move it.
    @Volatile private var volumePinned = false

    private val viewMatrix = FloatArray(16)
    private val projMatrix = FloatArray(16)
    private var haveArMvp = false

    // Live camera picture behind the mesh: without it the user aims and taps
    // blind. The OES texture is the one ARCore already renders into.
    private var backgroundProgram = 0
    private var backgroundPosHandle = 0
    private var backgroundUvHandle = 0
    private var backgroundTexHandle = 0
    private val backgroundNdc = floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f)
    private val backgroundUv = FloatArray(8)
    private val backgroundPosBuffer: FloatBuffer = directFloats(8).apply {
        put(backgroundNdc)
        position(0)
    }
    private val backgroundUvBuffer: FloatBuffer = directFloats(8)

    private var gizmoProgram = 0
    private var gizmoPosHandle = 0
    private var gizmoMvpHandle = 0
    private var gizmoColorHandle = 0
    private var gizmoBuffer: FloatBuffer? = null
    private var gizmoVertexCount = 0
    private var lastGizmoKey = ""

    // Preview geometry, rebuilt after each fusion update (GL thread only);
    // lastFrames is also cleared from the main thread (resetScan), so it is
    // volatile.
    private var vertexBuffer: FloatBuffer? = null
    private var indexBuffer: ByteBuffer? = null
    private var indexCount: Int = 0
    // Vertex count actually held by the preview buffers: the points
    // fallback draws exactly this many vertices instead of the whole
    // buffer capacity (a reused larger buffer would otherwise paint a
    // garbage zero-vertex tail at the origin).
    private var previewVertCount: Int = 0
    @Volatile private var lastFrames: Long = -1
    // Stats/preview polling cadence. Extraction of the full TSDF is the
    // expensive part; 4 Hz is plenty for a preview and leaves the CPU to the
    // fusion/ARCore loop (the previous code re-extracted on every fused
    // frame because scanStats() itself triggered extraction).
    private var lastPreviewMs = 0L
    private var lastStatsMs = 0L

    // Shaders/program handles.
    private var program = 0
    private var positionHandle = 0
    private var normalHandle = 0
    private var mvpHandle = 0

    // Camera OES texture: ARCore requires setCameraTextureName before the
    // first update(); without it update() throws TextureNotSetException.
    private var cameraTextureId = 0
    private var cameraTextureSession: Session? = null

    private val mvpMatrix = FloatArray(16)

    /** Creates/resumes the ARCore session and starts the fusion session. */
    fun resumeSession() {
        // Main thread. An existing paused session just resumes; a session
        // whose resume fails is discarded and rebuilt by the retry path.
        synchronized(sessionLock) {
            if (session == null) {
                retryAttempts = 0
                lastPostedError = null
                startSession()
                return
            }
            try {
                session?.resume()
            } catch (e: Exception) {
                discardSessionLocked()
                scheduleRetry()
                postErrorOnce(failureCode(e, "resume"))
            }
        }
        // The ARCore session survives ON_PAUSE; the fusion session must
        // too. If it is gone (first launch, after Reset), recreate it so
        // resume into an armed capture keeps accumulating.
        ensureFusionSession()
    }

    // Creates the fusion session when absent. Never deletes an existing
    // one: scanStart is only called after scanStats() returned null, i.e.
    // after an explicit Reset or the very first launch.
    private fun ensureFusionSession() {
        if (CamlidarCapture.scanStats() == null) {
            CamlidarCapture.scanStart(RamInfo.totalBytes(context))
        }
    }

    // Builds a fresh ARCore session; on failure tears the broken native
    // session down and retries with backoff instead of sticking forever.
    private fun startSession() {
        // A retry may fire after resumeSession already succeeded: never
        // create a second native session on top of a live one.
        synchronized(sessionLock) {
            if (session != null) {
                return
            }
        }
        val s: Session = try {
            val fresh = Session(context)
            selectCameraConfig(fresh)
            // Google raw-depth recipe (3D reconstruction): raw depth carries
            // higher per-pixel accuracy plus a confidence map; AUTOMATIC
            // smooths and interpolates, which mushed the laptop scan.
            rawDepthMode = fresh.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY)
            val config = fresh.config
            config.depthMode =
                if (rawDepthMode) Config.DepthMode.RAW_DEPTH_ONLY else Config.DepthMode.AUTOMATIC
            // The ARCore default is fixed focus, which blurs objects at
            // 0.3-0.5 m: worse depth-from-motion and worse keyframe photos.
            config.focusMode = Config.FocusMode.AUTO
            fresh.configure(config)
            fresh
        } catch (e: Exception) {
            scheduleRetry()
            postErrorOnce(failureCode(e, "create"))
            return
        }
        // New session -> new depth sensor clock: drop the stale timestamp
        // so the reprojection guard does not eat the first frames.
        lastRawDepthTimestamp = Long.MIN_VALUE
        rawDepthDupSkips = 0L
        rawDepthReprojSkips = 0L
        rawDepthMismatchStreak = 0
        rawDepthNeverMatchesFrameTs = false
        synchronized(sessionLock) {
            session = s
            attachCameraTextureLocked()
        }
        try {
            synchronized(sessionLock) {
                s.resume()
            }
        } catch (e: Exception) {
            synchronized(sessionLock) {
                discardSessionLocked()
            }
            scheduleRetry()
            postErrorOnce(failureCode(e, "resume"))
            return
        }
        retryAttempts = 0
        lastPostedError = null
        // A rebuilt session starts closed: the user presses Start again
        // instead of capture silently resuming mid-failure.
        captureState = CaptureState.IDLE
        postCaptureState()
        ensureFusionSession()
    }

    // The default CPU image is 640x480, too small for photogrammetry from the
    // keyframe track. Take the largest one up to 1920 px, but only among
    // configs that keep depth sensor, frame rate and GPU texture unchanged.
    private fun selectCameraConfig(s: Session) {
        try {
            val current = s.cameraConfig
            val best = s.getSupportedCameraConfigs(CameraConfigFilter(s))
                .filter {
                    it.cameraId == current.cameraId &&
                        it.depthSensorUsage == current.depthSensorUsage &&
                        it.fpsRange == current.fpsRange &&
                        it.textureSize == current.textureSize &&
                        maxOf(it.imageSize.width, it.imageSize.height) <= 1920
                }
                .maxByOrNull { it.imageSize.width * it.imageSize.height }
            if (best != null) {
                s.cameraConfig = best
            }
        } catch (_: Exception) {
            // Optional improvement: the default config still scans.
        }
    }

    // Discards a broken session: null it under the lock so the GL thread
    // stops touching it immediately, then pause+close the native object on
    // a background thread (close() takes seconds; docs forbid blocking the
    // main thread with it).
    private fun discardSessionLocked() {
        val old = session
        session = null
        cameraTextureSession = null
        if (old != null) {
            Thread {
                try {
                    old.pause()
                } catch (_: Exception) {
                }
                try {
                    old.close()
                } catch (_: Exception) {
                }
            }.start()
        }
        captureState = CaptureState.IDLE
        postCaptureState()
        vertexBuffer = null
        indexBuffer = null
        indexCount = 0
        previewVertCount = 0
        lastFrames = -1
        lastPreviewMs = 0L
        lastStatsMs = 0L
        // The rebuilt session's pose has no continuity with the discarded
        // one: force the next Start to fuse immediately.
        lastFusedPose = DoubleArray(0)
        framesSinceFused = 0
    }

    // Binds the GL-thread OES texture to the current session before its
    // first update(). startSession usually runs on the main thread where
    // there is no GL context: glGenTextures then yields 0 and we bail out,
    // the next update() throws TextureNotSetException and the GL thread
    // (onDrawFrame) attaches here with a real context instead.
    private fun attachCameraTextureLocked() {
        val s = session ?: return
        if (cameraTextureId == 0) {
            val ids = IntArray(1)
            GLES20.glGenTextures(1, ids, 0)
            if (ids[0] == 0) {
                return
            }
            cameraTextureId = ids[0]
            GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
            GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR,
            )
            GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR,
            )
            GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, 0)
        }
        if (cameraTextureSession !== s) {
            s.setCameraTextureName(cameraTextureId)
            // onSurfaceChanged may have run before this session existed.
            if (viewportW > 1 && viewportH > 1) {
                s.setDisplayGeometry(rotation0, viewportW, viewportH)
            }
            cameraTextureSession = s
        }
    }

    // Fresh-session retry with backoff: CameraNotAvailable usually means
    // the previous camera owner hasn't fully released it yet; retrying
    // with a brand-new session recovers without user action.
    private fun scheduleRetry() {
        retryAttempts++
        if (retryAttempts > MAX_RETRY_ATTEMPTS) {
            return
        }
        val delayMs = 500L * (1L shl (retryAttempts - 1))
        mainHandler.postDelayed(retryRunnable, delayMs)
    }

    // Maps ARCore failures to the status-line codes; unknown exceptions
    // append the class name so a device-specific failure is identifiable
    // from the on-screen status alone.
    private fun errorCode(e: Exception): String = when (e) {
        is UnavailableArcoreNotInstalledException -> "arcore_not_installed"
        is UnavailableApkTooOldException -> "arcore_apk_too_old"
        is UnavailableSdkTooOldException -> "arcore_sdk_too_old"
        is UnavailableDeviceNotCompatibleException -> "device_not_compatible"
        is CameraNotAvailableException -> "camera_unavailable"
        is SecurityException -> "camera_permission_rejected"
        else -> "arcore_session_failed:" + e.javaClass.simpleName
    }

    // Status-line code annotated with the failing lifecycle stage and the
    // retry attempt counter, e.g. "camera_unavailable@resume retry=6/6" or
    // "camera_unavailable@resume retry=7 stopped" once the budget is gone.
    // The stage separates "ARCore cannot even build the session" (@create)
    // from "the camera is held elsewhere or the HAL refuses us" (@resume,
    // @update); "stopped" marks the exhausted retry budget. Callers run
    // scheduleRetry() BEFORE posting so the counter includes this attempt.
    private fun failureCode(e: Exception, stage: String): String {
        val attempt = retryAttempts
        val suffix = if (attempt > MAX_RETRY_ATTEMPTS) {
            "retry=$attempt stopped"
        } else {
            "retry=$attempt/$MAX_RETRY_ATTEMPTS"
        }
        return errorCode(e) + "@" + stage + " " + suffix
    }

    /**
     * Final teardown when the capture screen goes away: every screen entry
     * creates its own session, and a merely paused one keeps its memory.
     */
    fun close() {
        pauseSession()
        stopKeyframeWriter()
        synchronized(sessionLock) {
            discardSessionLocked()
        }
    }

    fun pauseSession() {
        mainHandler.removeCallbacks(retryRunnable)
        synchronized(sessionLock) {
            try {
                session?.pause()
            } catch (_: Exception) {
            }
        }
        // Deliberately no scanStop(): ON_PAUSE fires for every background
        // trip and for the SAF export dialog; deleting the fusion session
        // here silently killed the accumulated scan. Pausing capture keeps
        // the cloud; resumeSession recreates the fusion session if it was
        // never created (or was Reset).
    }

    // ---- capture control (main thread, UI buttons) ----

    /**
     * Start capturing on the next tracked frame; if tracking is already
     * active the GL thread flips to CAPTURING on its very next update().
     * Fuses into the existing cloud after resume, brand new after Start.
     */
    fun startCapture() {
        // After Reset (or first launch) there is no fusion session yet:
        // create it here so ARMED frames land somewhere. An existing
        // session is never replaced - Start continues the current cloud.
        ensureFusionSession()
        val frames = CamlidarCapture.scanStats()?.getOrNull(0) ?: 0L
        autoWaitFrames = 0
        if (profileSize == CamlidarCapture.PROFILE_AUTO && !autoProfileResolved) {
            if (frames > 0L) {
                // Continuing an existing cloud: keep its lattice.
                autoProfileResolved = true
            } else if (lastMedianM > 0.0) {
                // Auto from the distance measured while aiming. With no
                // distance yet the first tracked frame resolves it below.
                val info = applyProfile(
                    CamlidarCapture.PROFILE_AUTO,
                    lowLight,
                    lastMedianM,
                    rebuild = true,
                )
                if (info != null) {
                    postProfileInfo(info)
                }
                autoProfileResolved = true
            }
        }
        if (!objectMode && !volume.enabled) {
            volume = volume.copy(radius = profileVolumeRadius)
        }
        // Object mode integrates the tap-seeded continuity mask; letting the
        // clip sphere re-enable itself on Start would slice the object.
        // Continuing a cloud or a tapped centre keeps the sphere: moving it
        // would clip the rest of the object away.
        pendingAutoCenter =
            !objectMode && !(volume.enabled && (frames > 0L || volumePinned))
        // P1: arm the keyframe track with the session (JNI creates the track
        // instance in scanStart); the writer thread picks jobs from here on.
        if (keyframeTrackEnabled) {
            CamlidarCapture.scanSetKeyframeTrack(true, keyframeMaxLongSidePx == 0)
            ensureKeyframeWriter()
        }
        captureState = CaptureState.ARMED
    }

    fun requestAutoCenter() {
        pendingAutoCenter = true
    }

    /** Measured median working distance, meters (0 = no valid depth yet). */
    fun currentDistanceM(): Double = lastMedianM

    /**
     * Applies a scan profile through the JNI. [rebuild] forces a replay (the
     * TSDF lattice changes with the object class); lighting-only changes can
     * skip it. Returns the core info array and updates the auto-centre
     * radius. Safe from any thread: the fusion mutex serializes it with the
     * capture loop.
     */
    fun applyProfile(
        size: Int,
        lightingLow: Boolean,
        distanceM: Double,
        rebuild: Boolean,
    ): LongArray? {
        val info = CamlidarCapture.scanSetProfile(
            size,
            if (lightingLow) CamlidarCapture.LIGHTING_LOW else CamlidarCapture.LIGHTING_NORMAL,
            distanceM.toFloat(),
            rebuild,
        )
        if (info == null) {
            postErrorOnce("scan_set_profile_failed")
            return null
        }
        profileSize = size
        lowLight = lightingLow
        if (info.size >= 5 && info[4] > 0) {
            profileVolumeRadius = info[4] / 1000.0
            if (volume.enabled) {
                applyVolume(volume.copy(radius = profileVolumeRadius))
            } else {
                volume = volume.copy(radius = profileVolumeRadius)
            }
        }
        return info
    }

    fun currentProfileSize(): Int = profileSize

    /**
     * Profile info of the live core session (survives screen re-entry). Also
     * re-syncs this renderer's fields: the native session outlives the
     * Compose screen, and a fresh renderer must not start an Auto resolution
     * that would wipe the profile the previous screen already applied.
     */
    fun refreshProfileInfo(): LongArray? {
        val info = CamlidarCapture.scanProfileInfo() ?: return null
        if (info.size >= 8) {
            profileSize = info[6].toInt()
            lowLight = info[7].toInt() == CamlidarCapture.LIGHTING_LOW
        }
        if (info.size >= 5 && info[4] > 0) {
            profileVolumeRadius = info[4] / 1000.0
        }
        return info
    }

    private fun postProfileInfo(info: LongArray) {
        val copy = info.copyOf()
        mainHandler.post { onProfileInfo(copy) }
    }

    /**
     * Switches turntable mode (phone fixed, object rotates). Pushes the
     * flag into the native session from the next frame; the Kotlin keyframe
     * gate is bypassed in this mode (the stage owns the emission gate).
     */
    fun setTurntableMode(enabled: Boolean) {
        turntableMode = enabled
        val rc = CamlidarCapture.scanSetTurntable(enabled)
        if (rc != CamlidarJni.ERR_OK) {
            postErrorOnce("scan_set_turntable_failed:$rc")
        }
    }

    fun adjustRadius(factor: Double) {
        val next = ArCoreMath.radiusStep(volume.radius, factor)
        applyVolume(volume.copy(radius = next))
    }

    /**
     * Switches object scan mode (v0.1.19): in this mode a tap plants a 3D
     * object seed (the core integrates only the tapped object's
     * depth-continuity region) instead of re-centering the volume clip
     * sphere. Turning the mode off clears the seed; the volume clip keeps
     * its previous center either way.
     */
    fun setObjectMode(enabled: Boolean) {
        objectMode = enabled
        // The mask, not the clip sphere, bounds an object-mode scan. Drop the
        // sphere as soon as the mode turns on so it cannot slice the object
        // between the toggle and the first tap.
        if (enabled && volume.enabled) {
            applyVolume(volume.copy(enabled = false))
        }
        if (!enabled && objectSeeded) {
            objectSeeded = false
            val rc = CamlidarCapture.scanClearObjectSeed()
            if (rc != CamlidarJni.ERR_OK) {
                postErrorOnce("scan_clear_object_seed_failed:$rc")
            }
            mainHandler.post { onObjectSeed(false) }
        }
    }

    fun invalidatePreview() {
        lastFrames = -1
        lastPreviewMs = 0L
    }

    fun attachGestures(view: GLSurfaceView) {
        val scale = ScaleGestureDetector(
            view.context,
            object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
                override fun onScale(detector: ScaleGestureDetector): Boolean {
                    adjustRadius(detector.scaleFactor.toDouble())
                    return true
                }
            },
        )
        val taps = GestureDetector(
            view.context,
            object : GestureDetector.SimpleOnGestureListener() {
                override fun onSingleTapUp(e: MotionEvent): Boolean {
                    pendingTap = Pair(e.x, e.y)
                    lastViewW = view.width.coerceAtLeast(1)
                    lastViewH = view.height.coerceAtLeast(1)
                    return true
                }
            },
        )
        view.setOnTouchListener { _, event ->
            scale.onTouchEvent(event)
            taps.onTouchEvent(event)
            true
        }
    }

    /** Stops feeding frames; the accumulated cloud is kept for export. */
    fun pauseCapture() {
        captureState = CaptureState.PAUSED
        postCaptureState()
    }

    /** Same as startCapture but labelled as a resume in the UI. */
    fun resumeCapture() {
        captureState = CaptureState.ARMED
    }

    /** Returns to the pre-start state; the fused cloud stays for export. */
    fun stopCapture() {
        captureState = CaptureState.IDLE
        postCaptureState()
        lastFusedPose = DoubleArray(0)
        framesSinceFused = 0
    }

    /** Current gate state for UI sync after lifecycle changes. */
    fun currentCaptureState(): CaptureState = captureState

    /** Drops the fusion state and the preview immediately. */
    fun resetScan() {
        CamlidarCapture.scanReset()
        stopKeyframeWriter()
        lastKeyframePose = DoubleArray(0)
        keyframeStreamIndex = 0
        keyframeDroppedByQueue = 0
        keyframeImageDrops = 0L
        // Re-arm the native track so the next scan collects from zero
        // (scanReset deletes it along with the session).
        if (keyframeTrackEnabled) {
            CamlidarCapture.scanSetKeyframeTrack(true, keyframeMaxLongSidePx == 0)
            ensureKeyframeWriter()
        }
        // updatePreview() bails out on scanStats() == null, so the old
        // buffers must be dropped here - otherwise the stale cloud keeps
        // drawing after Reset.
        vertexBuffer = null
        indexBuffer = null
        indexCount = 0
        previewVertCount = 0
        lastFrames = -1
        lastPreviewMs = 0L
        lastStatsMs = 0L
        lastFusedPose = DoubleArray(0)
        framesSinceFused = 0
        lastMedianM = 0.0
        lastValidRatio = 0.0
        framesSinceDistance = 0
        autoProfileResolved = false
        volumePinned = false
        // The fresh native session has no seed; sync the Kotlin flag so the
        // next tap in object mode plants a new one.
        objectSeeded = false
        mainHandler.post { onObjectSeed(false) }
    }

    // ---- P1 keyframe track public API (ScanScreen) ----

    /** Enables the v1 keyframe track for the NEXT scan (before scanStart). */
    fun setKeyframeTrackEnabled(enabled: Boolean, maxQuality: Boolean) {
        keyframeTrackEnabled = enabled
        keyframeMaxLongSidePx = if (maxQuality) 0 else 2560
        if (enabled) {
            ensureKeyframeWriter()
        } else {
            stopKeyframeWriter()
        }
    }

    fun keyframeTrackEnabled(): Boolean = keyframeTrackEnabled

    /** [keyframesStored, droppedByOverflow] or null (no track this scan). */
    fun keyframeTrackStats(): LongArray? = CamlidarCapture.scanKeyframeTrackStats()

    /** Queue drops (writer pressure) for the stats line. */
    fun keyframeQueueDrops(): Int = keyframeDroppedByQueue

    /**
     * Writes the keyframe track into [pathBytes] (.cmlscan). Call off the
     * main thread; the track must have ≥ 2 records.
     */
    fun exportKeyframeTrack(pathBytes: ByteArray): Int =
        CamlidarCapture.scanKeyframeExport(pathBytes)

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.09f, 0.11f, 1.0f)
        program = buildProgram()
        positionHandle = GLES20.glGetAttribLocation(program, "a_position")
        normalHandle = GLES20.glGetAttribLocation(program, "a_normal")
        mvpHandle = GLES20.glGetUniformLocation(program, "u_mvp")
        backgroundProgram = buildBackgroundProgram()
        backgroundPosHandle = GLES20.glGetAttribLocation(backgroundProgram, "a_position")
        backgroundUvHandle = GLES20.glGetAttribLocation(backgroundProgram, "a_uv")
        backgroundTexHandle = GLES20.glGetUniformLocation(backgroundProgram, "u_texture")
        gizmoProgram = buildGizmoProgram()
        gizmoPosHandle = GLES20.glGetAttribLocation(gizmoProgram, "a_position")
        gizmoMvpHandle = GLES20.glGetUniformLocation(gizmoProgram, "u_mvp")
        gizmoColorHandle = GLES20.glGetUniformLocation(gizmoProgram, "u_color")
        // A recreated GL context invalidates the old texture id: force the
        // next attachCameraTextureLocked() to regenerate and re-bind it.
        cameraTextureId = 0
        cameraTextureSession = null
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        Companion.storeViewport(width, height)
        synchronized(sessionLock) {
            session?.setDisplayGeometry(rotation0, width, height)
        }
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val frame: Frame = try {
            synchronized(sessionLock) {
                val s = session ?: run {
                    publishStats(tracking = false, capturing = false)
                    return
                }
                attachCameraTextureLocked()
                s.update()
            }
        } catch (e: Exception) {
            // TextureNotSetException means update() ran before the camera
            // texture was attached; the session itself is healthy - attach
            // on the GL thread and keep the session (the next update()
            // succeeds without touching the retry budget).
            if (e is TextureNotSetException) {
                synchronized(sessionLock) {
                    attachCameraTextureLocked()
                }
                return
            }
            // Any ARCore failure becomes a status line, never a crash. The
            // broken session is discarded and rebuilt with backoff; until
            // then keep drawing the preview state without it.
            synchronized(sessionLock) {
                discardSessionLocked()
            }
            scheduleRetry()
            postErrorOnce(failureCode(e, "update"))
            return
        }

        drawBackground(frame)

        val camera = frame.camera
        val tracking = camera.trackingState == TrackingState.TRACKING
        haveArMvp = false
        if (tracking) {
            camera.getViewMatrix(viewMatrix, 0)
            camera.getProjectionMatrix(projMatrix, 0, 0.05f, 20.0f)
            android.opengl.Matrix.multiplyMM(mvpMatrix, 0, projMatrix, 0, viewMatrix, 0)
            haveArMvp = true
        }

        // Start-on-aim: ARMED flips to CAPTURING on the first tracked
        // frame; the flip is posted so the UI button row follows.
        if (tracking && captureState == CaptureState.ARMED) {
            captureState = CaptureState.CAPTURING
            postCaptureState()
        }

        // Sampled in IDLE too: distance hint, taps and the Auto profile need
        // depth before Start. Fusion itself is gated on CAPTURING inside.
        if (tracking) {
            try {
                sampleAndMaybeFuse(frame)
            } catch (e: NotTrackingException) {
                // Tracking dropped mid-frame: skip this frame.
            }
        }
        handlePendingTap(frame)
        updatePreview()
        publishStats(tracking = tracking, capturing = captureState == CaptureState.CAPTURING)
        if (!haveArMvp) {
            computeMvp()
        }
        drawCloud()
        drawVolumeGizmo()
    }

    // ---- capture ----

    private fun sampleAndMaybeFuse(frame: Frame) {
        // Raw depth carries holes (confidence 0): keep them as 0 mm, the
        // fusion stage skips them and the temporal median handles the
        // remainder. AUTOMATIC never leaves holes, so this path is shared.
        val depth: Image = try {
            if (rawDepthMode) frame.acquireRawDepthImage16Bits() else frame.acquireDepthImage16Bits()
        } catch (e: NotYetAvailableException) {
            return
        }
        depth.use { image ->
            // Reprojection guard, device-agnostic variant: raw depth comes
            // from its own sensor with timestamps that on many devices
            // NEVER match the camera frame timestamp; comparing to
            // frame.timestamp there drops every frame (v0.1.11 "nothing
            // scans"). Accept a frame whose depth timestamp is new
            // relative to the last accepted one; skip only an exact
            // duplicate, and fall through when the timestamp is missing
            // (0) so such devices still scan.
            val ts = image.timestamp
            if (rawDepthMode && ts != 0L) {
                if (ts == lastRawDepthTimestamp) {
                    rawDepthDupSkips++
                    return
                }
                lastRawDepthTimestamp = ts
                // Reprojection guard, Google-recipe variant (raw-depth
                // codelab DepthData.create): ARCore re-renders the LAST
                // depth image with the CURRENT pose when the sensor has no
                // new data ("the depth image is a reprojection of previous
                // depth data"). That stale geometry fused under a new pose
                // smears the shape - the classic double-wall artifact. A
                // frame is NEW only when its own timestamp matches the
                // camera frame's timestamp; on devices where the two never
                // match (the v0.1.11 fallback) we keep the old
                // accept-new-ts behavior so such devices still scan.
                if (frame.timestamp != ts && !rawDepthNeverMatchesFrameTs) {
                    rawDepthReprojSkips++
                    rawDepthMismatchStreak++
                    // 5 consecutive mismatches = a separate depth sensor
                    // clock (image.ts never matches frame.ts); from then on
                    // accept by new-ts only. A single mismatch in a healthy
                    // stream stays skipped (true reprojection).
                    if (rawDepthMismatchStreak >= 5) {
                        rawDepthNeverMatchesFrameTs = true
                    }
                    return
                }
                rawDepthMismatchStreak = 0
            }
            val width = image.width
            val height = image.height
            val plane = image.planes[0]
            val shortBuffer = plane.buffer.order(ByteOrder.nativeOrder()).asShortBuffer()
            // Rows are padded to the row stride: copying width pixels per
            // row (not width*height blindly) keeps skewed strides honest.
            val rowStridePixels = plane.rowStride / 2

            // ARCore raw/full depth images use the SAME camera intrinsics
            // as the color image texture (official raw-depth codelab: "The
            // depth and confidence images use the same camera intrinsics as
            // the color image"; DepthData.create there scales
            // getTextureIntrinsics() by depthWidth/intrinsicsDimensions).
            // getImageIntrinsics() describes the CPU camera image in its own
            // pixel grid - a different FOV - and using it tilts and skews
            // every surface (the "wrong shape" report).
            val intrinsics = frame.camera.textureIntrinsics
            val texDims = intrinsics.imageDimensions
            val k = ArCoreMath.depthIntrinsics(
                intrinsics.focalLength[0], intrinsics.focalLength[1],
                intrinsics.principalPoint[0], intrinsics.principalPoint[1],
                texDims[0], texDims[1], width, height,
            )
            val pose = frame.camera.pose
            val q = pose.rotationQuaternion
            val t = pose.translation
            val corePose = ArCoreMath.corePose(q[0], q[1], q[2], q[3], t[0], t[1], t[2])

            val pixels = width * height
            if (depthMeters.size < pixels) {
                depthMeters = FloatArray(pixels)
            }
            if (lastDepthMm.size < pixels) {
                lastDepthMm = IntArray(pixels)
            }
            var o = 0
            var valid = 0
            for (y in 0 until height) {
                shortBuffer.position(y * rowStridePixels)
                for (x in 0 until width) {
                    // u16 LE millimeters: Short sign-extends on toInt(), so
                    // mask to the unsigned 16-bit range; 0 stays 0 (missing).
                    val mm = shortBuffer.get().toInt() and 0xFFFF
                    lastDepthMm[o] = mm
                    depthMeters[o] = ArCoreMath.millimetersToMeters(mm).toFloat()
                    if (mm > 0) {
                        valid++
                    }
                    o++
                }
            }
            shortBuffer.position(0)
            lastDepthW = width
            lastDepthH = height
            lastIntrinsics = k
            lastCorePose = corePose.copyOf()

            // Raw Depth confidence plane (Y8): feeds the F2.8 confidence
            // gate in DepthFilterStage; AUTOMATIC has none, the gate then
            // passes every pixel.
            var confidence: ByteArray? = null
            if (rawDepthMode) {
                try {
                    frame.acquireRawDepthConfidenceImage().use { confImage ->
                        val pixels2 = confImage.width * confImage.height
                        if (pixels2 == pixels) {
                            if (confidenceBytes.size < pixels) {
                                confidenceBytes = ByteArray(pixels)
                            }
                            // Rows may be padded, same as the depth plane.
                            val cb = confImage.planes[0].buffer
                            val stride = confImage.planes[0].rowStride
                            for (y in 0 until height) {
                                cb.position(y * stride)
                                cb.get(confidenceBytes, y * width, width)
                            }
                            confidence = confidenceBytes
                        }
                    }
                } catch (e: NotYetAvailableException) {
                    // No confidence this frame: gate passes all pixels.
                }
            }

            // Working-distance guidance (v0.1.29): median of the central
            // third every N frames. Feeds the closer/farther line and the
            // one-shot Auto resolution; the sort is cheap at 2 Hz.
            framesSinceDistance++
            // Auto must be resolved BEFORE the first frame is fused: later the
            // voxel size is locked in, and Auto silently stayed on Medium.
            val autoPending = captureState == CaptureState.CAPTURING &&
                profileSize == CamlidarCapture.PROFILE_AUTO && !autoProfileResolved
            if ((autoPending || framesSinceDistance >= DISTANCE_INTERVAL_FRAMES) &&
                valid >= 1000
            ) {
                framesSinceDistance = 0
                val medianMm = ArCoreMath.medianCentralThird(lastDepthMm, width, height)
                if (medianMm > 0.0) {
                    lastMedianM = medianMm / ArCoreMath.MM_PER_METER
                    lastValidRatio = valid.toDouble() / pixels.toDouble()
                    val distance = lastMedianM
                    val ratio = lastValidRatio
                    mainHandler.post { onDistance(distance, ratio) }
                }
            }

            // Auto profile: the first real distance measurement after Start
            // refines the Medium fallback while the volume is still empty.
            // Once frames exist, the profile stays put (a voxel change would
            // require a replay) and the user can switch it explicitly.
            if (captureState == CaptureState.CAPTURING &&
                profileSize == CamlidarCapture.PROFILE_AUTO &&
                !autoProfileResolved && lastMedianM > 0.0
            ) {
                autoProfileResolved = true
                val frames = CamlidarCapture.scanStats()?.getOrNull(0) ?: 0L
                if (frames == 0L) {
                    val info = applyProfile(
                        CamlidarCapture.PROFILE_AUTO,
                        lowLight,
                        lastMedianM,
                        rebuild = true,
                    )
                    if (info != null) {
                        postProfileInfo(info)
                    }
                }
            }

            if (autoPending && !autoProfileResolved && autoWaitFrames < AUTO_MAX_WAIT_FRAMES) {
                // Too little depth to measure the distance: wait, bounded.
                autoWaitFrames++
                return@use
            }

            if (pendingAutoCenter) {
                applyAutoCenter(valid)
            }

            if (captureState != CaptureState.CAPTURING) {
                return@use
            }

            // Keyframe gate (unbounded-growth mitigation): fuse only when
            // the camera moved far enough since the last fused frame, or
            // once every N skipped frames as a fallback so a stationary
            // camera still refines the mesh slowly. Turntable mode bypasses
            // this gate: the camera pose is frozen, the emission gate lives
            // in the core turntable stage (measured object rotation).
            if (!turntableMode && !poseMovedEnough(corePose) &&
                framesSinceFused < KEYFRAME_MAX_SKIP
            ) {
                framesSinceFused++
                return@use
            }
            lastFusedPose = corePose.copyOf()
            framesSinceFused = 0

            // P1: the keyframe track admits the SAME events (1 deg / 1 cm
            // against its own last-keyframe pose); the RGB handoff is
            // fire-and-forget, the depth path below never waits on it.
            keyframeStreamIndex++
            maybeEnqueueKeyframe(frame, corePose, keyframeStreamIndex)

            val header = buildHeader(width, height, k, corePose, image.timestamp)
            val withConfidence = rawDepthMode && confidence != null
            val total = Cdf2Codec.frameSizeCdf3(width, height, withConfidence)
            if (frameBytes.size < total) {
                frameBytes = ByteArray(total)
            }
            val trackingCode = when (frame.camera.trackingState) {
                TrackingState.TRACKING -> Cdf2Codec.TRACKING_NORMAL
                TrackingState.PAUSED -> Cdf2Codec.TRACKING_PAUSED
                else -> Cdf2Codec.TRACKING_LIMITED
            }
            Cdf2Codec.encodeCdf3(header, depthMeters, pixels, trackingCode, confidence, frameBytes)

            // Surface fusion failures (OOM, cancelled session, bad frame)
            // instead of silently counting "captured" frames forever.
            val rc = CamlidarCapture.scanAddFrame(frameBytes, total)
            if (rc != CamlidarJni.ERR_OK) {
                postErrorOnce("scan_add_frame_failed:$rc")
                captureState = CaptureState.IDLE
                postCaptureState()
            }
        }
    }

    private fun applyAutoCenter(validPixels: Int) {
        pendingAutoCenter = false
        if (lastCorePose.size != 7) {
            applyVolume(volume.copy(enabled = false))
            postErrorOnce("volume_disabled_no_pose")
            return
        }
        val medianMm = if (validPixels >= 1000) {
            ArCoreMath.medianCentralThird(lastDepthMm, lastDepthW, lastDepthH)
        } else {
            0.0
        }
        val dist = if (medianMm > 0.0) medianMm / ArCoreMath.MM_PER_METER
        else ArCoreMath.VOLUME_FALLBACK_DIST_M
        val center = ArCoreMath.sphereCenterFromPose(lastCorePose, dist)
        applyVolume(
            VolumeState(
                enabled = true,
                cx = center[0],
                cy = center[1],
                cz = center[2],
                radius = volume.radius,
            ),
        )
    }

    private fun handlePendingTap(frame: Frame) {
        val tap = pendingTap ?: return
        pendingTap = null
        if (lastDepthW <= 0 || lastDepthH <= 0 || lastCorePose.size != 7) {
            return
        }
        // The depth image is in sensor (landscape) orientation while the view
        // is portrait and cropped: ARCore owns that mapping. Scaling view
        // pixels directly put the seed on a different part of the scene.
        val uv = FloatArray(2)
        frame.transformCoordinates2d(
            Coordinates2d.VIEW, floatArrayOf(tap.first, tap.second),
            Coordinates2d.TEXTURE_NORMALIZED, uv,
        )
        if (uv[0] < 0f || uv[1] < 0f || uv[0] >= 1f || uv[1] >= 1f) {
            return
        }
        val dx = (uv[0] * lastDepthW).toInt()
        val dy = (uv[1] * lastDepthH).toInt()
        var bestX = -1
        var bestY = -1
        var bestDist = Int.MAX_VALUE
        for (oy in -3..3) {
            for (ox in -3..3) {
                val x = dx + ox
                val y = dy + oy
                if (x < 0 || y < 0 || x >= lastDepthW || y >= lastDepthH) {
                    continue
                }
                val mm = lastDepthMm[y * lastDepthW + x]
                if (mm <= 0) {
                    continue
                }
                val d = ox * ox + oy * oy
                if (d < bestDist) {
                    bestDist = d
                    bestX = x
                    bestY = y
                }
            }
        }
        if (bestX < 0) {
            return
        }
        val mm = lastDepthMm[bestY * lastDepthW + bestX]
        val depthM = ArCoreMath.millimetersToMeters(mm)
        val fx = lastIntrinsics[0]
        val fy = lastIntrinsics[1]
        val cx = lastIntrinsics[2]
        val cy = lastIntrinsics[3]
        if (fx == 0.0 || fy == 0.0) {
            return
        }
        val camX = (bestX + 0.5 - cx) * depthM / fx
        val camY = (bestY + 0.5 - cy) * depthM / fy
        val hit = ArCoreMath.worldFromCameraPoint(lastCorePose, camX, camY, depthM)
        if (objectMode) {
            // Object scan mode: the same hit point plants the object seed;
            // the core rebuilds the depth-continuity mask from it per frame.
            // The clip sphere no longer bounds the scan (the mask does), so
            // a tap near the sphere edge does not slice the object.
            val rc = CamlidarCapture.scanSetObjectSeed(hit[0], hit[1], hit[2])
            if (rc != CamlidarJni.ERR_OK) {
                postErrorOnce("scan_set_object_seed_failed:$rc")
                return
            }
            if (volume.enabled) {
                applyVolume(volume.copy(enabled = false))
            }
            objectSeeded = true
            mainHandler.post { onObjectSeed(true) }
            return
        }
        volumePinned = true
        applyVolume(
            VolumeState(
                enabled = true,
                cx = hit[0],
                cy = hit[1],
                cz = hit[2],
                radius = volume.radius,
            ),
        )
    }

    private fun applyVolume(next: VolumeState) {
        volume = next
        val rc = CamlidarCapture.scanSetVolume(next.enabled, next.cx, next.cy, next.cz, next.radius)
        if (rc != CamlidarJni.ERR_OK && next.enabled) {
            postErrorOnce("scan_set_volume_failed:$rc")
        }
        val dist = if (lastCorePose.size == 7) {
            val dx = next.cx - lastCorePose[4]
            val dy = next.cy - lastCorePose[5]
            val dz = next.cz - lastCorePose[6]
            kotlin.math.sqrt(dx * dx + dy * dy + dz * dz)
        } else {
            0.0
        }
        val enabled = next.enabled
        val radius = next.radius
        mainHandler.post { onVolumeInfo(enabled, radius, dist) }
    }

    // True when the pose (quaternion xyzw + translation xyz) moved beyond
    // the keyframe thresholds since the previous fused frame. The first
    // frame after reset always fuses.
    private fun poseMovedEnough(pose: DoubleArray): Boolean {
        val prev = lastFusedPose
        if (prev.size != pose.size) {
            return true
        }
        val dt = prev[3] * pose[3] + prev[0] * pose[0] + prev[1] * pose[1] + prev[2] * pose[2]
        val angle = 2.0 * kotlin.math.acos(kotlin.math.abs(dt).coerceAtMost(1.0))
        if (angle >= KEYFRAME_MIN_ROTATION_RAD) {
            return true
        }
        val dx = pose[4] - prev[4]
        val dy = pose[5] - prev[5]
        val dz = pose[6] - prev[6]
        return dx * dx + dy * dy + dz * dz >= KEYFRAME_MIN_TRANSLATION_SQ
    }

    // ---- P1: keyframe-RGB track (docs/cmlscan-format.md §4a) ----

    // One queued payload: everything the writer thread needs to encode and
    // hand to JNI. Byte arrays are freshly allocated per job (the GL thread
    // reuses its own buffers), so ownership is unambiguous.
    private class KeyframeJob(
        val yBytes: ByteArray,
        val uBytes: ByteArray,
        val vBytes: ByteArray,
        val width: Int,
        val height: Int,
        val yRowStride: Int,
        val uvRowStride: Int,
        val uvPixelStride: Int,
        val poseWxyzW2c: DoubleArray,
        val intrinsics: DoubleArray,
        val timestampNs: Long,
        val streamIndex: Int,
    )

    // Starts the async writer thread. Encoding (YUV->RGB->JPEG via the
    // platform codec) and the JNI add call run OFF the GL thread; the queue
    // cap of 2 drops instead of blocking when encoding falls behind, so
    // preview latency never grows (DoD: "без роста латентности записи
    // глубины").
    private fun ensureKeyframeWriter() {
        if (keyframeWriter != null) {
            return
        }
        keyframeWriter = Thread {
            while (true) {
                val job = try {
                    keyframeQueue.take()
                } catch (e: InterruptedException) {
                    return@Thread
                }
                encodeAndAddKeyframe(job)
            }
        }.apply {
            name = "camlidar-keyframe-writer"
            isDaemon = true
            start()
        }
    }

    private fun stopKeyframeWriter() {
        keyframeWriter?.interrupt()
        keyframeWriter = null
        keyframeQueue.clear()
    }

    // Called on the GL thread after the fusion gate admits a frame: decides
    // whether this frame is also a TRACK keyframe (same 1 deg / 1 cm rule,
    // independent last-keyframe pose) and hands the raw YUV planes to the
    // writer. Turntable mode skips the track: the pose is frozen, frames
    // would be duplicates.
    private fun maybeEnqueueKeyframe(
        frame: Frame,
        corePose: DoubleArray,
        streamIndex: Int,
    ) {
        if (!keyframeTrackEnabled || turntableMode) {
            return
        }
        if (!poseMovedKeyframe(corePose)) {
            return
        }
        lastKeyframePose = corePose.copyOf()
        val image = try {
            frame.acquireCameraImage()
        } catch (e: Exception) {
            // NotYetAvailableException / IllegalStateException /
            // CameraNotAvailable: the CPU image stream is unavailable on
            // this device/session; count the drops so "0 keyframes after a
            // scan" is diagnosable without adb (surfaced in stats).
            keyframeImageDrops++
            if (keyframeImageDrops == 1L || keyframeImageDrops % 100 == 0L) {
                postErrorOnce("keyframe_camera_image_unavailable:" +
                    e.javaClass.simpleName)
            }
            return
        }
        image.use { img ->
            val y = img.planes[0]
            val u = img.planes[1]
            val v = img.planes[2]
            fun copyPlane(plane: Image.Plane): ByteArray {
                val buf = plane.buffer
                val bytes = ByteArray(buf.remaining())
                buf.get(bytes)
                return bytes
            }
            val job = KeyframeJob(
                yBytes = copyPlane(y),
                uBytes = copyPlane(u),
                vBytes = copyPlane(v),
                width = img.width,
                height = img.height,
                yRowStride = y.rowStride,
                uvRowStride = u.rowStride,
                uvPixelStride = u.pixelStride,
                poseWxyzW2c = keyframePoseW2c(corePose),
                intrinsics = keyframeIntrinsics(frame, img.width, img.height),
                timestampNs = frame.timestamp,
                streamIndex = streamIndex,
            )
            // offer() never blocks: queue full = drop with a counter
            // (visible in stats via droppedByOverflow comparison).
            if (!keyframeQueue.offer(job)) {
                keyframeDroppedByQueue++
            } else {
                onCoveragePose(corePose.copyOf())
            }
        }
    }

    // Same math as poseMovedEnough but against the last TRACK keyframe.
    private fun poseMovedKeyframe(pose: DoubleArray): Boolean {
        val prev = lastKeyframePose
        if (prev.size != pose.size) {
            return true
        }
        val dt = prev[3] * pose[3] + prev[0] * pose[0] + prev[1] * pose[1] + prev[2] * pose[2]
        val angle = 2.0 * kotlin.math.acos(kotlin.math.abs(dt).coerceAtMost(1.0))
        if (angle >= KEYFRAME_MIN_ROTATION_RAD) {
            return true
        }
        val dx = pose[4] - prev[4]
        val dy = pose[5] - prev[5]
        val dz = pose[6] - prev[6]
        return dx * dx + dy * dy + dz * dz >= KEYFRAME_MIN_TRANSLATION_SQ
    }

    // Converts the core pose (cam->world xyzw+xyz, the ARCore flip already
    // applied) into the track's world->camera record (wxyz, spec §4a):
    // q_wc = conj(q_cw), t_wc = -R_wc * t_cw.
    private fun keyframePoseW2c(corePose: DoubleArray): DoubleArray {
        // ARCore quaternions are float32; the core track rejects |q| - 1
        // above 1e-6.
        val norm = kotlin.math.sqrt(
            corePose[0] * corePose[0] + corePose[1] * corePose[1] +
                corePose[2] * corePose[2] + corePose[3] * corePose[3],
        )
        val qx = -corePose[0] / norm
        val qy = -corePose[1] / norm
        val qz = -corePose[2] / norm
        val qw = corePose[3] / norm
        // t_wc = R_wc * (-t_cw) where R_wc is the conj rotation.
        val tx = -corePose[4]
        val ty = -corePose[5]
        val tz = -corePose[6]
        val tx2 = 2.0 * (qy * tz - qz * ty)
        val ty2 = 2.0 * (qz * tx - qx * tz)
        val tz2 = 2.0 * (qx * ty - qy * tx)
        val rx = tx + qw * tx2 + (qy * tz2 - qz * ty2)
        val ry = ty + qw * ty2 + (qz * tx2 - qx * tz2)
        val rz = tz + qw * tz2 + (qx * ty2 - qy * tx2)
        return doubleArrayOf(qw, qx, qy, qz, rx, ry, rz)
    }

    // RGB intrinsics from ARCore's CPU-image intrinsics (the same sensor
    // the acquired camera image belongs to), on the image's own grid.
    private fun keyframeIntrinsics(frame: Frame, w: Int, h: Int): DoubleArray {
        val intr = frame.camera.imageIntrinsics
        val dims = intr.imageDimensions
        val fx = intr.focalLength[0] * w / dims[0].toDouble()
        val fy = intr.focalLength[1] * h / dims[1].toDouble()
        val cx = intr.principalPoint[0] * w / dims[0].toDouble()
        val cy = intr.principalPoint[1] * h / dims[1].toDouble()
        return doubleArrayOf(fx, fy, cx, cy)
    }

    // Writer thread: YUV(I420-ish, semi-planar) -> ARGB -> downscale ->
    // JPEG -> scanAddKeyframe. The platform Bitmap.compress path uses the
    // hardware-accelerated skew where available; the core never sees raw
    // YUV.
    private fun encodeAndAddKeyframe(job: KeyframeJob) {
        try {
            val longSide = maxOf(job.width, job.height)
            val targetLong = if (keyframeMaxLongSidePx in 1 until longSide) {
                keyframeMaxLongSidePx
            } else {
                longSide
            }
            val scale = targetLong.toDouble() / longSide
            val outW = (job.width * scale).toInt().coerceAtLeast(1)
            val outH = (job.height * scale).toInt().coerceAtLeast(1)

            ensureArgbCapacity(job.width, job.height)
            yuvToArgb(
                job.yBytes, job.uBytes, job.vBytes,
                job.width, job.height,
                job.yRowStride, job.uvRowStride, job.uvPixelStride,
                kfArgb,
            )
            val full = Bitmap.createBitmap(kfArgb, job.width, job.height, Bitmap.Config.ARGB_8888)
            val scaled = if (outW != job.width || outH != job.height) {
                Bitmap.createScaledBitmap(full, outW, outH, true).also { if (it !== full) full.recycle() }
            } else {
                full
            }
            kfOutBuffer.reset()
            scaled.compress(Bitmap.CompressFormat.JPEG, keyframeJpegQuality, kfOutBuffer)
            scaled.recycle()
            val jpeg = kfOutBuffer.toByteArray()
            val rc = CamlidarCapture.scanAddKeyframe(
                jpeg, job.poseWxyzW2c, job.intrinsics,
                outW, outH, job.timestampNs, job.streamIndex,
                keyframeJpegQuality / 100f,
            )
            if (rc != CamlidarJni.ERR_OK) {
                postErrorOnce("keyframe_add_failed:$rc")
            }
        } catch (e: Exception) {
            postErrorOnce("keyframe_encode_failed:${e.javaClass.simpleName}")
        }
    }

    private fun ensureArgbCapacity(w: Int, h: Int) {
        if (kfArgb.size < w * h) {
            kfArgb = IntArray(w * h)
        }
    }

    // Semi-planar YUV (Camera2 YUV_420_888 as ARCore delivers it): Y plane
    // full res, U/V interleaved or planar with pixel strides. Mirrors the
    // standard conversion used with ARCore CPU images.
    private fun yuvToArgb(
        y: ByteArray, u: ByteArray, v: ByteArray,
        width: Int, height: Int,
        yStride: Int, uvStride: Int, uvPixelStride: Int,
        out: IntArray,
    ) {
        for (j in 0 until height) {
            val uvRow = (j shr 1) * uvStride
            val yRow = j * yStride
            for (i in 0 until width) {
                val yVal = (y[yRow + i].toInt() and 0xFF) - 16
                val uVal = (u[uvRow + (i shr 1) * uvPixelStride].toInt() and 0xFF) - 128
                val vVal = (v[uvRow + (i shr 1) * uvPixelStride].toInt() and 0xFF) - 128
                var r = (1192 * yVal + 1634 * vVal) shr 10
                var g = (1192 * yVal - 833 * vVal - 400 * uVal) shr 10
                var b = (1192 * yVal + 2066 * uVal) shr 10
                if (r < 0) r = 0 else if (r > 255) r = 255
                if (g < 0) g = 0 else if (g > 255) g = 255
                if (b < 0) b = 0 else if (b > 255) b = 255
                out[j * width + i] = (0xFF shl 24) or (r shl 16) or (g shl 8) or b
            }
        }
    }


    // Fixed 128-byte CDF2 header written from Kotlin so the codec stays
    // byte-exact with capture/FrameCodec (little-endian throughout).
    private fun buildHeader(
        width: Int,
        height: Int,
        intrinsics: DoubleArray,
        pose: DoubleArray,
        timestampNs: Long,
    ): ByteArray {
        val header = ByteBuffer.allocate(128).order(ByteOrder.LITTLE_ENDIAN)
        header.put(Cdf2Codec.MAGIC)
        header.putInt(width)
        header.putInt(height)
        header.putFloat(1.0f) // depth_scale: pixels are already meters
        header.putLong(timestampNs)
        header.putInt(Cdf2Codec.SOURCE_ARCORE_DEPTH)
        header.putInt(0) // reserved
        header.putDouble(intrinsics[0])
        header.putDouble(intrinsics[1])
        header.putDouble(intrinsics[2])
        header.putDouble(intrinsics[3])
        header.putInt(width) // intrinsics width
        header.putInt(height) // intrinsics height
        header.putDouble(pose[0])
        header.putDouble(pose[1])
        header.putDouble(pose[2])
        header.putDouble(pose[3])
        header.putDouble(pose[4])
        header.putDouble(pose[5])
        header.putDouble(pose[6])
        return header.array()
    }

    // ---- preview ----

    private fun updatePreview() {
        if (!draftVisible) {
            return
        }
        // Extraction + full mesh copy through JNI at 4 Hz, not per fused
        // frame. At 20 fused frames/s a large scan copied tens of megabytes
        // per second and re-ran marching tetrahedra just to refresh a
        // preview the eye cannot resolve faster anyway.
        val now = SystemClock.uptimeMillis()
        if (now - lastPreviewMs < PREVIEW_INTERVAL_MS) {
            return
        }
        val stats = CamlidarCapture.scanStats() ?: return
        val frames = stats[0]
        if (frames == lastFrames) {
            return
        }
        lastPreviewMs = now
        lastFrames = frames
        val verts = CamlidarCapture.scanMeshVertices()
        if (verts == null || verts.isEmpty()) {
            vertexBuffer = null
            indexBuffer = null
            indexCount = 0
            previewVertCount = 0
            return
        }
        val vb = vertexBuffer
        if (vb == null || vb.capacity() < verts.size) {
            vertexBuffer =
                ByteBuffer.allocateDirect(verts.size * 4)
                    .order(ByteOrder.nativeOrder()).asFloatBuffer()
        }
        vertexBuffer!!.clear()
        vertexBuffer!!.put(verts)
        vertexBuffer!!.position(0)

        val indices = CamlidarCapture.scanMeshIndices()
        val n = indices?.size ?: 0
        // GLES30 glDrawElements supports GL_UNSIGNED_INT: no vertex-count
        // cap anymore - the preview draws the full mesh and the points
        // fallback below only fires when the mesh genuinely has no
        // triangles (e.g. a single-frame scan before extraction ran).
        previewVertCount = verts.size / 6
        if (n > 0 && indices != null) {
            val ib = indexBuffer
            if (ib == null || ib.capacity() < n * 4) {
                indexBuffer =
                    ByteBuffer.allocateDirect(n * 4).order(ByteOrder.nativeOrder())
            }
            indexBuffer!!.clear()
            for (v in indices) {
                indexBuffer!!.putInt(v)
            }
            indexBuffer!!.position(0)
            indexCount = n
        } else {
            indexBuffer = null
            indexCount = 0
        }
    }

    private fun publishStats(tracking: Boolean, capturing: Boolean) {
        // Compose only needs a few updates per second; posting at 60 Hz
        // caused a main-thread recomposition every GL frame.
        val now = SystemClock.uptimeMillis()
        if (now - lastStatsMs < STATS_INTERVAL_MS) {
            return
        }
        lastStatsMs = now
        val stats = CamlidarCapture.scanStats()
        if (stats != null) {
            postStats(stats[0], stats[1], stats[2], stats[3], tracking, capturing, rawDepthMode)
        } else {
            postStats(0, 0, 0, 0, tracking, capturing, rawDepthMode)
        }
    }

    /** GL-thread -> main-thread marshalling for Compose state writes. */
    private fun postStats(
        frames: Long,
        points: Long,
        triangles: Long,
        gatePermille: Long,
        tracking: Boolean,
        capturing: Boolean,
        rawDepth: Boolean,
    ) {
        mainHandler.post {
            onStats(frames, points, triangles, gatePermille, tracking, capturing, rawDepth)
        }
    }

    private fun postCaptureState() {
        val state = captureState
        mainHandler.post { onCaptureState(state) }
    }

    // GL-thread -> main-thread, deduped: the render loop would otherwise
    // re-post the same code every frame until a retry succeeds.
    private fun postErrorOnce(message: String) {
        if (lastPostedError == message) {
            return
        }
        lastPostedError = message
        mainHandler.post { onError(message) }
    }

    private fun directFloats(count: Int): FloatBuffer =
        ByteBuffer.allocateDirect(count * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()

    private fun drawBackground(frame: Frame) {
        if (backgroundProgram == 0 || cameraTextureId == 0 || frame.timestamp == 0L) {
            return
        }
        frame.transformCoordinates2d(
            Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, backgroundNdc,
            Coordinates2d.TEXTURE_NORMALIZED, backgroundUv,
        )
        backgroundUvBuffer.position(0)
        backgroundUvBuffer.put(backgroundUv)
        backgroundUvBuffer.position(0)
        GLES20.glDisable(GLES20.GL_DEPTH_TEST)
        GLES20.glDepthMask(false)
        GLES20.glUseProgram(backgroundProgram)
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0)
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
        GLES20.glUniform1i(backgroundTexHandle, 0)
        GLES20.glVertexAttribPointer(
            backgroundPosHandle, 2, GLES20.GL_FLOAT, false, 0, backgroundPosBuffer,
        )
        GLES20.glVertexAttribPointer(
            backgroundUvHandle, 2, GLES20.GL_FLOAT, false, 0, backgroundUvBuffer,
        )
        GLES20.glEnableVertexAttribArray(backgroundPosHandle)
        GLES20.glEnableVertexAttribArray(backgroundUvHandle)
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4)
        GLES20.glDisableVertexAttribArray(backgroundPosHandle)
        GLES20.glDisableVertexAttribArray(backgroundUvHandle)
        GLES20.glDepthMask(true)
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
    }

    private fun buildBackgroundProgram(): Int {
        val vertex = """
            attribute vec2 a_position;
            attribute vec2 a_uv;
            varying vec2 v_uv;
            void main() {
                gl_Position = vec4(a_position, 0.0, 1.0);
                v_uv = a_uv;
            }
        """.trimIndent()
        val fragment = """
            #extension GL_OES_EGL_image_external : require
            precision mediump float;
            uniform samplerExternalOES u_texture;
            varying vec2 v_uv;
            void main() {
                gl_FragColor = texture2D(u_texture, v_uv);
            }
        """.trimIndent()
        val p = GLES20.glCreateProgram()
        GLES20.glAttachShader(p, compileShader(GLES20.GL_VERTEX_SHADER, vertex))
        GLES20.glAttachShader(p, compileShader(GLES20.GL_FRAGMENT_SHADER, fragment))
        GLES20.glLinkProgram(p)
        return p
    }

    fun setDraftVisible(visible: Boolean) {
        if (visible && !draftVisible) {
            invalidatePreview()
        }
        draftVisible = visible
    }

    private fun drawCloud() {
        val vb = vertexBuffer ?: return
        if (!draftVisible) {
            return
        }
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
        GLES20.glUseProgram(program)

        GLES20.glVertexAttribPointer(positionHandle, 3, GLES20.GL_FLOAT, false, 24, vb)
        GLES20.glEnableVertexAttribArray(positionHandle)
        vb.position(3)
        GLES20.glVertexAttribPointer(normalHandle, 3, GLES20.GL_FLOAT, false, 24, vb)
        GLES20.glEnableVertexAttribArray(normalHandle)
        vb.position(0)

        GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvpMatrix, 0)
        val ib = indexBuffer
        if (ib != null && indexCount > 0) {
            GLES30.glDrawElements(GLES30.GL_TRIANGLES, indexCount, GLES30.GL_UNSIGNED_INT, ib)
        } else {
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, previewVertCount)
        }
        GLES20.glDisableVertexAttribArray(normalHandle)
        GLES20.glDisableVertexAttribArray(positionHandle)
    }

    private fun drawVolumeGizmo() {
        if (!draftVisible) {
            return
        }
        val vol = volume
        if (!vol.enabled || gizmoProgram == 0) {
            return
        }
        ensureGizmoGeometry(vol)
        val gb = gizmoBuffer ?: return
        GLES20.glEnable(GLES20.GL_BLEND)
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA)
        GLES20.glUseProgram(gizmoProgram)
        GLES20.glVertexAttribPointer(gizmoPosHandle, 3, GLES20.GL_FLOAT, false, 12, gb)
        GLES20.glEnableVertexAttribArray(gizmoPosHandle)
        GLES20.glUniformMatrix4fv(gizmoMvpHandle, 1, false, mvpMatrix, 0)
        GLES20.glUniform4f(gizmoColorHandle, 0.2f, 0.85f, 0.55f, 0.45f)
        GLES20.glLineWidth(2f)
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, gizmoVertexCount)
        GLES20.glDisableVertexAttribArray(gizmoPosHandle)
        GLES20.glDisable(GLES20.GL_BLEND)
    }

    private fun ensureGizmoGeometry(vol: VolumeState) {
        val key = "${vol.cx},${vol.cy},${vol.cz},${vol.radius}"
        if (key == lastGizmoKey && gizmoBuffer != null) {
            return
        }
        lastGizmoKey = key
        val longs = 12
        val lats = 8
        val verts = ArrayList<Float>((longs * lats * 2 + longs * (lats - 1) * 2) * 3)
        fun point(lat: Int, lon: Int): FloatArray {
            val theta = Math.PI * lat / lats
            val phi = 2.0 * Math.PI * lon / longs
            val x = vol.cx + vol.radius * Math.sin(theta) * Math.cos(phi)
            val y = vol.cy + vol.radius * Math.sin(theta) * Math.sin(phi)
            val z = vol.cz + vol.radius * Math.cos(theta)
            return floatArrayOf(x.toFloat(), y.toFloat(), z.toFloat())
        }
        fun add(a: FloatArray, b: FloatArray) {
            verts.add(a[0]); verts.add(a[1]); verts.add(a[2])
            verts.add(b[0]); verts.add(b[1]); verts.add(b[2])
        }
        for (lat in 0 until lats) {
            for (lon in 0 until longs) {
                add(point(lat, lon), point(lat, (lon + 1) % longs))
                if (lat + 1 <= lats) {
                    add(point(lat, lon), point(lat + 1, lon))
                }
            }
        }
        val arr = verts.toFloatArray()
        gizmoVertexCount = arr.size / 3
        val buf = ByteBuffer.allocateDirect(arr.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()
        buf.put(arr)
        buf.position(0)
        gizmoBuffer = buf
    }

    private fun buildGizmoProgram(): Int {
        val vertex = """
            attribute vec3 a_position;
            uniform mat4 u_mvp;
            void main() {
                gl_Position = u_mvp * vec4(a_position, 1.0);
            }
        """.trimIndent()
        val fragment = """
            precision mediump float;
            uniform vec4 u_color;
            void main() {
                gl_FragColor = u_color;
            }
        """.trimIndent()
        val vs = compileShader(GLES20.GL_VERTEX_SHADER, vertex)
        val fs = compileShader(GLES20.GL_FRAGMENT_SHADER, fragment)
        val p = GLES20.glCreateProgram()
        GLES20.glAttachShader(p, vs)
        GLES20.glAttachShader(p, fs)
        GLES20.glLinkProgram(p)
        return p
    }

    /**
     * Ortho view over the cloud's bounding box: camera placed back along
     * +Z looking at the cloud center (core space: +Z is camera-forward, so
     * the accumulated cloud sits in front of the first camera). Recomputed
     * from scanStats' point bounds every frame - cheap (16 floats).
     */
    private fun computeMvp() {
        val stats = CamlidarCapture.scanStats() ?: return
        // Bounding box in core world space, computed from the packed buffer.
        val vb = vertexBuffer ?: return
        var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
        var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
        var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
        var i = 0
        val n = previewVertCount
        while (i < n) {
            val x = vb.get(i * 6 + 0)
            val y = vb.get(i * 6 + 1)
            val z = vb.get(i * 6 + 2)
            if (x < minX) minX = x
            if (x > maxX) maxX = x
            if (y < minY) minY = y
            if (y > maxY) maxY = y
            if (z < minZ) minZ = z
            if (z > maxZ) maxZ = z
            ++i
        }
        if (minX > maxX || minY > maxY || minZ > maxZ) {
            return
        }
        val cx = (minX + maxX) / 2f
        val cy = (minY + maxY) / 2f
        val cz = (minZ + maxZ) / 2f
        val radius = maxOf(maxX - minX, maxY - minY, maxZ - minZ) / 2f
        val safeRadius = if (radius > 0.01f) radius else 0.5f
        val dist = safeRadius * 2.5f

        // Simple view: eye at (cx, cy, cz + dist), looking down -Z at center.
        val view = FloatArray(16)
        android.opengl.Matrix.setLookAtM(view, 0, cx, cy, cz + dist, cx, cy, cz, 0f, 1f, 0f)
        val aspect = viewportWH.first.toFloat() / viewportWH.second.toFloat()
        val proj = FloatArray(16)
        android.opengl.Matrix.perspectiveM(
            proj, 0, 50f, aspect, dist - safeRadius * 1.2f, dist + safeRadius * 1.2f,
        )
        val mvp = FloatArray(16)
        android.opengl.Matrix.multiplyMM(mvp, 0, proj, 0, view, 0)
        System.arraycopy(mvp, 0, mvpMatrix, 0, 16)
    }

    private fun buildProgram(): Int {
        val vertex = """
            attribute vec3 a_position;
            attribute vec3 a_normal;
            uniform mat4 u_mvp;
            varying vec3 v_normal;
            void main() {
                gl_Position = u_mvp * vec4(a_position, 1.0);
                v_normal = a_normal;
            }
        """.trimIndent()
        val fragment = """
            precision mediump float;
            varying vec3 v_normal;
            void main() {
                vec3 n = normalize(v_normal);
                float shade = 0.45 + 0.55 * abs(n.z);
                gl_FragColor = vec4(0.35 * shade, 0.75 * shade, 0.95 * shade, 1.0);
            }
        """.trimIndent()
        val vs = compileShader(GLES20.GL_VERTEX_SHADER, vertex)
        val fs = compileShader(GLES20.GL_FRAGMENT_SHADER, fragment)
        val p = GLES20.glCreateProgram()
        GLES20.glAttachShader(p, vs)
        GLES20.glAttachShader(p, fs)
        GLES20.glLinkProgram(p)
        return p
    }

    private fun compileShader(type: Int, source: String): Int {
        val shader = GLES20.glCreateShader(type)
        GLES20.glShaderSource(shader, source)
        GLES20.glCompileShader(shader)
        return shader
    }

    companion object {
        // Portrait-locked activity; camera-to-display rotation is fixed.
        private const val rotation0 = 0

        // Keyframe gate: a frame is fused when the camera rotated >= 1 deg
        // or translated >= 1 cm since the last fused frame; otherwise at
        // most 12 consecutive frames are skipped before one fuses anyway.
        // Denser than v0.1.17 (2 deg / 2 cm / 30): the TSDF averages noise
        // across overlapping frames, so more frames = cleaner surface, and
        // voxel averaging bounds the growth that the old keyframe gate
        // existed to prevent.
        private const val KEYFRAME_MIN_ROTATION_RAD = 1.0 * Math.PI / 180.0
        private const val KEYFRAME_MIN_TRANSLATION_SQ = 0.01 * 0.01
        private const val KEYFRAME_MAX_SKIP = 12

        // UI polling cadence: stats and the preview mesh refresh at 4 Hz,
        // the working-distance guidance every 15 depth frames (~2 Hz).
        private const val STATS_INTERVAL_MS = 250L
        private const val PREVIEW_INTERVAL_MS = 250L
        private const val DISTANCE_INTERVAL_FRAMES = 15
        private const val AUTO_MAX_WAIT_FRAMES = 60

        // Status budget: after this many fresh-session attempts the error
        // stays on screen (with "stopped") and retries stop until a
        // lifecycle change.
        const val MAX_RETRY_ATTEMPTS = 6

        // Cached viewport size: setDisplayGeometry + preview aspect.
        private var viewportW = 1
        private var viewportH = 1
        private val viewportWH: Pair<Int, Int>
            get() = Pair(viewportW, viewportH)

        fun storeViewport(width: Int, height: Int) {
            viewportW = width
            viewportH = height
        }
    }
}

/** CDF2/CDF3 constants mirrored from core capture/FrameCodec.h and
 * capture/DepthFilterStage.h (F2.8). */
object Cdf2Codec {
    val MAGIC = byteArrayOf('C'.code.toByte(), 'D'.code.toByte(), 'F'.code.toByte(), '2'.code.toByte())
    val MAGIC_CDF3 = byteArrayOf('D'.code.toByte(), 'F'.code.toByte(), 'C'.code.toByte(), '1'.code.toByte())
    const val SOURCE_ARCORE_DEPTH = 2 // geometry::DepthSource::AresCoreDepth

    // CDF3 header flags (offset 28): bit0 = confidence plane present,
    // bits 8..15 = TrackingState code (0 = Normal).
    const val FLAG_HAS_CONFIDENCE = 1
    const val FLAG_TRACKING_SHIFT = 8

    // TrackingState codes mirrored from capture/DepthFilterStage.h.
    const val TRACKING_NORMAL = 0
    const val TRACKING_LIMITED = 1
    const val TRACKING_PAUSED = 2
    const val TRACKING_NOT_AVAILABLE = 3

    /** Full CDF2 frame size in bytes: 128-byte header + width*height f32. */
    fun frameSize(width: Int, height: Int): Int = 128 + width * height * 4

    /** Full CDF3 frame size: CDF2 plus the optional u8 confidence plane. */
    fun frameSizeCdf3(width: Int, height: Int, withConfidence: Boolean): Int =
        frameSize(width, height) + if (withConfidence) width * height else 0

    /** Writes pixels into out at offset 128 (float32 LE, meters). */
    fun encode(header: ByteArray, depthMeters: FloatArray, pixels: Int, out: ByteArray) {
        System.arraycopy(header, 0, out, 0, 128)
        val pixelBuf = ByteBuffer.wrap(out, 128, pixels * 4).order(ByteOrder.LITTLE_ENDIAN)
        val asFloat = pixelBuf.asFloatBuffer()
        asFloat.put(depthMeters, 0, pixels)
    }

    /**
     * Builds the CDF3 byte frame: patched header (magic + flags), depth
     * plane, optional confidence plane. confidence may be null.
     */
    fun encodeCdf3(
        header: ByteArray,
        depthMeters: FloatArray,
        pixels: Int,
        trackingCode: Int,
        confidence: ByteArray?,
        out: ByteArray,
    ) {
        System.arraycopy(header, 0, out, 0, 128)
        // Patch magic and flags in place (header[0..3] magic, [28..31] flags).
        out[0] = MAGIC_CDF3[0]; out[1] = MAGIC_CDF3[1]
        out[2] = MAGIC_CDF3[2]; out[3] = MAGIC_CDF3[3]
        var flags = 0
        if (confidence != null) {
            flags = flags or FLAG_HAS_CONFIDENCE
        }
        flags = flags or ((trackingCode and 0xFF) shl FLAG_TRACKING_SHIFT)
        val flagBuf = ByteBuffer.wrap(out, 28, 4).order(ByteOrder.LITTLE_ENDIAN)
        flagBuf.putInt(flags)
        val pixelBuf = ByteBuffer.wrap(out, 128, pixels * 4).order(ByteOrder.LITTLE_ENDIAN)
        val asFloat = pixelBuf.asFloatBuffer()
        asFloat.put(depthMeters, 0, pixels)
        if (confidence != null) {
            System.arraycopy(confidence, 0, out, 128 + pixels * 4, pixels)
        }
    }
}
