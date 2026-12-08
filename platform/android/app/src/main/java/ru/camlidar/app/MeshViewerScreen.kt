package ru.camlidar.app

import android.annotation.SuppressLint
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.os.Bundle
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.activity.ComponentActivity
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.nio.ShortBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Full-screen viewer over the fused cloud - the same native data the PLY/
 * OBJ/STL exporters write. Orbit with a drag, zoom with a pinch; the
 * shaded-mesh draw switches to a point cloud when the vertex count exceeds
 * the GLES2 u16 index limit (same cap as the scan preview).
 */
@Composable
fun MeshViewerScreen(
    lang: L10n.Lang,
    onBack: () -> Unit,
) {
    val context = LocalContext.current
    val s = L10n.strings(lang)
    var points by remember { mutableStateOf(0L) }
    var triangles by remember { mutableStateOf(0L) }
    var showPoints by remember { mutableStateOf(false) }

    val renderer = remember {
        MeshViewerRenderer(
            onStats = { p, t ->
                points = p
                triangles = t
            },
        )
    }
    val glView = remember {
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(2)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
            renderer.attachGestures(this)
        }
    }

    val activity = context as? ComponentActivity
    DisposableEffect(activity, glView) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> glView.onResume()
                Lifecycle.Event.ON_PAUSE -> glView.onPause()
                else -> Unit
            }
        }
        activity?.lifecycle?.addObserver(observer)
        if (activity?.lifecycle?.currentState?.isAtLeast(Lifecycle.State.RESUMED) == true) {
            glView.onResume()
        }
        onDispose { activity?.lifecycle?.removeObserver(observer); glView.onPause() }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            OutlinedButton(onClick = onBack) {
                Text(text = s.scanBack)
            }
            Text(
                text = s.viewerTitle,
                style = MaterialTheme.typography.headlineSmall,
                modifier = Modifier.padding(top = 8.dp),
            )
        }
        if (points <= 0L) {
            Text(text = s.viewerEmpty, style = MaterialTheme.typography.bodyMedium)
        } else {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
            ) {
                AndroidView(
                    modifier = Modifier.fillMaxSize(),
                    factory = { glView },
                )
            }
            Text(
                text = L10n.sub3(s.scanStatsLine, "$points", "$points", "$triangles"),
                style = MaterialTheme.typography.bodySmall,
            )
            Button(onClick = {
                showPoints = !showPoints
                renderer.setPointMode(showPoints)
            }) {
                Text(text = if (showPoints) s.viewerMesh else s.viewerPoints)
            }
            Text(text = s.viewerHint, style = MaterialTheme.typography.bodySmall)
        }
    }
}

/**
 * GLES2 renderer for the viewer: shaded triangles (or points) around an
 * orbit camera. Data refresh follows the fusion frame counter, so the draw
 * cost stays flat while the cloud grows.
 */
private class MeshViewerRenderer(
    private val onStats: (points: Long, triangles: Long) -> Unit,
) : GLSurfaceView.Renderer {

    private val mainHandler = android.os.Handler(android.os.Looper.getMainLooper())

    // Orbit state (GL thread only; gestures arrive on the UI thread and are
    // forwarded through requestRender + pending deltas).
    private var azimuthDeg = 0f
    private var elevationDeg = 25f
    private var distFactor = 1f
    @Volatile private var pointMode = false

    private var lastFrames: Long = -1
    private var vertexBuffer: FloatBuffer? = null
    private var indexBuffer: ShortBuffer? = null
    private var indexCount = 0

    private var program = 0
    private var positionHandle = 0
    private var normalHandle = 0
    private var mvpHandle = 0
    private val mvpMatrix = FloatArray(16)
    private var viewportW = 1
    private var viewportH = 1

    // UI-thread gesture accumulators (single writer; renderer drains them).
    private val pendingDrag = FloatArray(2)
    private var pendingScale = 1f

    @SuppressLint("ClickableViewAccessibility")
    fun attachGestures(view: GLSurfaceView) {
        val scale = ScaleGestureDetector(
            view.context,
            object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
                override fun onScale(detector: ScaleGestureDetector): Boolean {
                    pendingScale *= detector.scaleFactor
                    view.requestRender()
                    return true
                }
            },
        )
        val drag = GestureDetector(
            view.context,
            object : GestureDetector.SimpleOnGestureListener() {
                override fun onScroll(
                    e1: MotionEvent?,
                    e2: MotionEvent,
                    distanceX: Float,
                    distanceY: Float,
                ): Boolean {
                    pendingDrag[0] -= distanceX
                    pendingDrag[1] -= distanceY
                    view.requestRender()
                    return true
                }
            },
        )
        view.setOnTouchListener { _, event ->
            scale.onTouchEvent(event)
            drag.onTouchEvent(event)
            true
        }
    }

    fun setPointMode(enabled: Boolean) {
        pointMode = enabled
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.09f, 0.11f, 1f)
        program = buildProgram()
        positionHandle = GLES20.glGetAttribLocation(program, "a_position")
        normalHandle = GLES20.glGetAttribLocation(program, "a_normal")
        mvpHandle = GLES20.glGetUniformLocation(program, "u_mvp")
        lastFrames = -1
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewportW = width.coerceAtLeast(1)
        viewportH = height.coerceAtLeast(1)
        lastFrames = -1
    }

    override fun onDrawFrame(gl: GL10?) {
        drainGestures()
        val stats = CamlidarCapture.scanStats()
        if (stats == null) {
            mainHandler.post { onStats(0, 0) }
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
            return
        }
        mainHandler.post { onStats(stats[1], stats[2]) }
        if (stats[0] != lastFrames) {
            lastFrames = stats[0]
            loadData()
        }
        computeMvp()

        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val vb = vertexBuffer ?: return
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
        if (ib != null && indexCount > 0 && !pointMode) {
            GLES20.glDrawElements(GLES20.GL_TRIANGLES, indexCount, GLES20.GL_UNSIGNED_SHORT, ib)
        } else {
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, vb.remaining() / 6)
        }
        GLES20.glDisableVertexAttribArray(normalHandle)
        GLES20.glDisableVertexAttribArray(positionHandle)
    }

    private fun drainGestures() {
        azimuthDeg += pendingDrag[0] * 0.3f
        elevationDeg = (elevationDeg + pendingDrag[1] * 0.3f).coerceIn(-89f, 89f)
        pendingDrag[0] = 0f
        pendingDrag[1] = 0f
        distFactor = (distFactor / pendingScale).coerceIn(0.2f, 5f)
        pendingScale = 1f
    }

    private fun loadData() {
        val verts = CamlidarCapture.scanMeshVertices() ?: return
        if (verts.isEmpty()) {
            vertexBuffer = null
            indexBuffer = null
            indexCount = 0
            return
        }
        val vb = vertexBuffer
        if (vb == null || vb.capacity() < verts.size) {
            vertexBuffer = ByteBuffer.allocateDirect(verts.size * 4)
                .order(ByteOrder.nativeOrder()).asFloatBuffer()
        }
        vertexBuffer!!.clear()
        vertexBuffer!!.put(verts)
        vertexBuffer!!.position(0)

        // GLES2 glDrawElements takes u16 indices; beyond the cap the viewer
        // falls back to the point cloud (the exported mesh keeps everything).
        val indices = CamlidarCapture.scanMeshIndices()
        val n = indices?.size ?: 0
        if (!pointMode && verts.size / 6 <= 65535 && indices != null && n > 0) {
            val ib = indexBuffer
            if (ib == null || ib.capacity() < n) {
                indexBuffer = ByteBuffer.allocateDirect(n * 2)
                    .order(ByteOrder.nativeOrder()).asShortBuffer()
            }
            indexBuffer!!.clear()
            for (v in indices) {
                indexBuffer!!.put(v.toShort())
            }
            indexBuffer!!.position(0)
            indexCount = n
        } else {
            indexBuffer = null
            indexCount = 0
        }
    }

    private fun computeMvp() {
        val vb = vertexBuffer ?: return
        var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
        var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
        var minZ = Float.MAX_VALUE; var maxZ = -Float.MAX_VALUE
        var i = 0
        val count = vb.remaining() / 6
        while (i < count) {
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
        val dist = safeRadius * 2.5f * distFactor
        val azimRad = Math.toRadians(azimuthDeg.toDouble())
        val elevRad = Math.toRadians(elevationDeg.toDouble())
        val ex = cx + dist * Math.cos(elevRad).toFloat() * Math.sin(azimRad).toFloat()
        val ey = cy + dist * Math.sin(elevRad).toFloat()
        val ez = cz + dist * Math.cos(elevRad).toFloat() * Math.cos(azimRad).toFloat()

        val view = FloatArray(16)
        android.opengl.Matrix.setLookAtM(view, 0, ex, ey, ez, cx, cy, cz, 0f, 1f, 0f)
        val aspect = viewportW.toFloat() / viewportH.toFloat()
        val proj = FloatArray(16)
        android.opengl.Matrix.perspectiveM(
            proj, 0, 50f, aspect,
            (dist - safeRadius * 1.2f).coerceAtLeast(dist * 0.01f),
            dist + safeRadius * 1.2f,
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
}
