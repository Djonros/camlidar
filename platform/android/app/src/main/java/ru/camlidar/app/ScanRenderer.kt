package ru.camlidar.app

import android.content.Context
import android.media.Image
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.os.Handler
import android.os.Looper
import com.google.ar.core.Config
import com.google.ar.core.Frame
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.google.ar.core.exceptions.NotTrackingException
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
        tracking: Boolean,
        capturing: Boolean,
    ) -> Unit,
    private val onCaptureState: (state: CaptureState) -> Unit,
    private val onError: (message: String) -> Unit,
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

    // Preview geometry, rebuilt after each fusion update (GL thread only);
    // lastFrames is also cleared from the main thread (resetScan), so it is
    // volatile.
    private var vertexBuffer: FloatBuffer? = null
    private var indexBuffer: ByteBuffer? = null
    private var indexCount: Int = 0
    @Volatile private var lastFrames: Long = -1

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
            if (fresh.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) {
                val config = fresh.config
                config.depthMode = Config.DepthMode.AUTOMATIC
                fresh.configure(config)
            } else {
                postErrorOnce("depth_mode_unsupported")
                return
            }
            fresh
        } catch (e: Exception) {
            scheduleRetry()
            postErrorOnce(failureCode(e, "create"))
            return
        }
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
        lastFrames = -1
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
        captureState = CaptureState.ARMED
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
        // updatePreview() bails out on scanStats() == null, so the old
        // buffers must be dropped here - otherwise the stale cloud keeps
        // drawing after Reset.
        vertexBuffer = null
        indexBuffer = null
        indexCount = 0
        lastFrames = -1
        lastFusedPose = DoubleArray(0)
        framesSinceFused = 0
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.09f, 0.11f, 1.0f)
        program = buildProgram()
        positionHandle = GLES20.glGetAttribLocation(program, "a_position")
        normalHandle = GLES20.glGetAttribLocation(program, "a_normal")
        mvpHandle = GLES20.glGetUniformLocation(program, "u_mvp")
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

        val camera = frame.camera
        val tracking = camera.trackingState == TrackingState.TRACKING

        // Start-on-aim: ARMED flips to CAPTURING on the first tracked
        // frame; the flip is posted so the UI button row follows.
        if (tracking && captureState == CaptureState.ARMED) {
            captureState = CaptureState.CAPTURING
            postCaptureState()
        }

        if (tracking && captureState == CaptureState.CAPTURING) {
            try {
                captureFrame(frame)
            } catch (e: NotTrackingException) {
                // Tracking dropped mid-frame: skip this frame.
            }
        }
        updatePreview()
        publishStats(tracking = tracking, capturing = captureState == CaptureState.CAPTURING)
        drawCloud()
    }

    // ---- capture ----

    private fun captureFrame(frame: Frame) {
        val depth: Image = frame.acquireDepthImage16Bits()
        depth.use { image ->
            val width = image.width
            val height = image.height
            val plane = image.planes[0]
            val shortBuffer = plane.buffer.order(ByteOrder.nativeOrder()).asShortBuffer()
            // Rows are padded to the row stride: copying width pixels per
            // row (not width*height blindly) keeps skewed strides honest.
            val rowStridePixels = plane.rowStride / 2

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
            var o = 0
            for (y in 0 until height) {
                shortBuffer.position(y * rowStridePixels)
                for (x in 0 until width) {
                    // u16 LE millimeters: Short sign-extends on toInt(), so
                    // mask to the unsigned 16-bit range; 0 stays 0 (missing).
                    val mm = shortBuffer.get().toInt() and 0xFFFF
                    depthMeters[o++] = ArCoreMath.millimetersToMeters(mm).toFloat()
                }
            }
            shortBuffer.position(0)

            // Keyframe gate (unbounded-growth mitigation): fuse only when
            // the camera moved far enough since the last fused frame, or
            // once every N skipped frames as a fallback so a stationary
            // camera still refines the mesh slowly.
            if (!poseMovedEnough(corePose) && framesSinceFused < KEYFRAME_MAX_SKIP) {
                framesSinceFused++
                return@use
            }
            lastFusedPose = corePose.copyOf()
            framesSinceFused = 0

            val header = buildHeader(width, height, k, corePose, image.timestamp)
            val total = Cdf2Codec.frameSize(width, height)
            if (frameBytes.size < total) {
                frameBytes = ByteArray(total)
            }
            Cdf2Codec.encode(header, depthMeters, pixels, frameBytes)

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
        val stats = CamlidarCapture.scanStats() ?: return
        val frames = stats[0]
        if (frames == lastFrames) {
            return
        }
        lastFrames = frames
        val verts = CamlidarCapture.scanMeshVertices()
        if (verts == null || verts.isEmpty()) {
            vertexBuffer = null
            indexBuffer = null
            indexCount = 0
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
        // GLES20 glDrawElements uses GL_UNSIGNED_SHORT: vertex indices must
        // fit in u16, otherwise the draw corrupts memory on some drivers.
        // Cap the drawn mesh; the exported mesh keeps everything.
        val maxIndices = if (verts.size / 6 <= 65535) n else 0
        if (maxIndices > 0 && indices != null) {
            val ib = indexBuffer
            if (ib == null || ib.capacity() < n * 2) {
                indexBuffer =
                    ByteBuffer.allocateDirect(n * 2).order(ByteOrder.nativeOrder())
            }
            indexBuffer!!.clear()
            for (v in indices) {
                indexBuffer!!.putShort(v.toShort())
            }
            indexBuffer!!.position(0)
        } else {
            indexBuffer = null
        }
        indexCount = maxIndices
    }

    private fun publishStats(tracking: Boolean, capturing: Boolean) {
        val stats = CamlidarCapture.scanStats()
        if (stats != null) {
            postStats(stats[0], stats[1], stats[2], tracking, capturing)
        } else {
            postStats(0, 0, 0, tracking, capturing)
        }
    }

    /** GL-thread -> main-thread marshalling for Compose state writes. */
    private fun postStats(
        frames: Long,
        points: Long,
        triangles: Long,
        tracking: Boolean,
        capturing: Boolean,
    ) {
        mainHandler.post { onStats(frames, points, triangles, tracking, capturing) }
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

    private fun drawCloud() {
        val vb = vertexBuffer ?: return
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
        GLES20.glUseProgram(program)

        GLES20.glVertexAttribPointer(positionHandle, 3, GLES20.GL_FLOAT, false, 24, vb)
        GLES20.glEnableVertexAttribArray(positionHandle)
        vb.position(3)
        GLES20.glVertexAttribPointer(normalHandle, 3, GLES20.GL_FLOAT, false, 24, vb)
        GLES20.glEnableVertexAttribArray(normalHandle)
        vb.position(0)

        computeMvp()
        GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvpMatrix, 0)
        val ib = indexBuffer
        if (ib != null && indexCount > 0) {
            GLES20.glDrawElements(GLES20.GL_TRIANGLES, indexCount, GLES20.GL_UNSIGNED_SHORT, ib)
        } else {
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, vb.remaining() / 6)
        }
        GLES20.glDisableVertexAttribArray(normalHandle)
        GLES20.glDisableVertexAttribArray(positionHandle)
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
        val n = vb.remaining() / 6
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

        // Keyframe gate: a frame is fused when the camera rotated >= 2 deg
        // or translated >= 2 cm since the last fused frame; otherwise at
        // most 30 consecutive frames are skipped before one fuses anyway.
        private const val KEYFRAME_MIN_ROTATION_RAD = 2.0 * Math.PI / 180.0
        private const val KEYFRAME_MIN_TRANSLATION_SQ = 0.02 * 0.02
        private const val KEYFRAME_MAX_SKIP = 30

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

/** CDF2 constants mirrored from core capture/FrameCodec.h. */
object Cdf2Codec {
    val MAGIC = byteArrayOf('C'.code.toByte(), 'D'.code.toByte(), 'F'.code.toByte(), '2'.code.toByte())
    const val SOURCE_ARCORE_DEPTH = 2 // geometry::DepthSource::AresCoreDepth

    /** Full CDF2 frame size in bytes: 128-byte header + width*height f32. */
    fun frameSize(width: Int, height: Int): Int = 128 + width * height * 4

    /** Writes pixels into out at offset 128 (float32 LE, meters). */
    fun encode(header: ByteArray, depthMeters: FloatArray, pixels: Int, out: ByteArray) {
        System.arraycopy(header, 0, out, 0, 128)
        val pixelBuf = ByteBuffer.wrap(out, 128, pixels * 4).order(ByteOrder.LITTLE_ENDIAN)
        val asFloat = pixelBuf.asFloatBuffer()
        asFloat.put(depthMeters, 0, pixels)
    }
}
