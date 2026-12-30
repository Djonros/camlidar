package ru.camlidar.app

import android.annotation.SuppressLint
import android.opengl.GLES20
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.os.Bundle
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.nio.IntBuffer
import java.util.Locale
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * Full-screen viewer over the fused cloud with an edit overlay: sphere
 * crop (tap the model to place the center), recenter and scale - the
 * exact mesh scanExport writes. Orbit with a drag, zoom with a pinch; the
 * shaded-mesh draw switches to a point cloud when the mesh genuinely has
 * no triangles or the user picks the points toggle.
 */
@Composable
fun MeshViewerScreen(
    lang: L10n.Lang,
    onBack: () -> Unit,
) {
    val context = LocalContext.current
    val s = L10n.strings(lang)
    // Raw cloud counts (what scanStats reports) gate the controls below the
    // GL view: the edited counts can legitimately hit zero when a crop
    // removes everything, and the edit panel with "Reset edits" must stay
    // reachable. The GL view itself is always composed - the stats callback
    // is posted by the renderer's draw loop, so hiding the view whenever
    // rawPoints is still zero would deadlock the screen on "empty".
    var rawPoints by remember { mutableStateOf(0L) }
    var points by remember { mutableStateOf(0L) }
    var triangles by remember { mutableStateOf(0L) }
    var cropped by remember { mutableStateOf(0L) }
    var showPoints by remember { mutableStateOf(false) }
    var editing by remember { mutableStateOf(false) }
    var cropOn by remember { mutableStateOf(false) }
    var cropArmed by remember { mutableStateOf(false) }
    var cropCenter by remember { mutableStateOf(FloatArray(3)) }
    var radius by remember { mutableStateOf(0.15f) }
    var recenter by remember { mutableStateOf(false) }
    var scale by remember { mutableStateOf(1.0f) }
    var status by remember { mutableStateOf<String?>(null) }
    var hasColor by remember { mutableStateOf(false) }
    var showColor by remember { mutableStateOf(true) }
    // See CamlidarCapture.scanMeshSource.
    var source by remember { mutableStateOf(CamlidarCapture.scanMeshSource()) }

    fun pushEdit() {
        CamlidarCapture.scanSetMeshEdit(
            cropOn,
            cropCenter[0].toDouble(),
            cropCenter[1].toDouble(),
            cropCenter[2].toDouble(),
            radius.toDouble(),
            recenter,
            scale != 1.0f,
            scale.toDouble(),
        )
    }

    val renderer = remember {
        MeshViewerRenderer(
            onStats = { raw, p, t, c ->
                rawPoints = raw
                points = p
                triangles = t
                cropped = c
            },
            onCropPicked = { hit ->
                cropCenter = hit
                cropOn = true
                cropArmed = false
                pushEdit()
            },
            onHasColor = { hasColor = it },
        )
    }
    val glView = remember {
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(3)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
            renderer.attachGestures(this)
        }
    }

    // Export flow mirrors ScanScreen: write to cache through the same JNI
    // gate, then copy to the user-chosen SAF destination. Off the main
    // thread: the mesh build serializes the whole cloud under the fusion
    // mutex.
    val scope = rememberCoroutineScope()
    var exporting by remember { mutableStateOf(false) }
    var pendingExportFile by remember { mutableStateOf<File?>(null) }
    val saveLauncher =
        rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/octet-stream")) { uri ->
            val src = pendingExportFile
            pendingExportFile = null
            if (uri == null || src == null) {
                return@rememberLauncherForActivityResult
            }
            val ok = runCatching {
                context.contentResolver.openOutputStream(uri)?.use { out ->
                    src.inputStream().use { it.copyTo(out) }
                } != null
            }.getOrDefault(false)
            status = if (ok) s.scanExportSaved else s.scanExportCopyFailed
            src.delete()
        }

    fun exportAsync(format: Int, fileName: String) {
        if (exporting) {
            return
        }
        exporting = true
        status = s.scanExportPreparing
        scope.launch(Dispatchers.IO) {
            val tmp = File(context.cacheDir, fileName)
            val rc = CamlidarCapture.scanExport(tmp.absolutePath.toByteArray(Charsets.UTF_8), format)
            withContext(Dispatchers.Main) {
                exporting = false
                when (rc) {
                    CamlidarJni.ERR_OK -> {
                        pendingExportFile = tmp
                        saveLauncher.launch(fileName)
                    }
                    CamlidarJni.ERR_LICENSE_REQUIRED -> status = s.scanExportNeedsLicense
                    else -> status = s.scanExportFailed
                }
            }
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
        if (rawPoints > 0L) {
            Text(
                text = when (source?.getOrNull(0) ?: 0L) {
                    1L -> L10n.sub(s.viewerFromPhotosScene, "${source?.getOrNull(1)}")
                    2L, 3L -> L10n.sub(s.viewerFromPhotos, "${source?.getOrNull(1)}")
                    else -> s.viewerFromDepth
                },
                style = MaterialTheme.typography.titleSmall,
            )
            val completed = source?.getOrNull(3) ?: 0L
            if (source?.getOrNull(0) == 2L && completed >= 5L) {
                Text(
                    text = L10n.sub(s.viewerCompleted, "$completed"),
                    style = MaterialTheme.typography.bodySmall,
                )
            }
        }
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f),
        ) {
            AndroidView(
                modifier = Modifier.fillMaxSize(),
                factory = { glView },
            )
            if (rawPoints <= 0L) {
                Text(
                    text = s.viewerEmpty,
                    style = MaterialTheme.typography.bodyMedium,
                    modifier = Modifier
                        .align(androidx.compose.ui.Alignment.Center)
                        .padding(8.dp),
                )
            }
            if (cropArmed) {
                Text(
                    text = s.editCropArmed,
                    style = MaterialTheme.typography.bodyMedium,
                    modifier = Modifier
                        .align(androidx.compose.ui.Alignment.Center)
                        .padding(8.dp),
                )
            }
        }
        if (rawPoints > 0L) {
            Text(
                text = L10n.sub2(s.viewerStatsLine, "$points", "$triangles"),
                style = MaterialTheme.typography.bodySmall,
            )
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .horizontalScroll(rememberScrollState()),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                if (hasColor) {
                    OutlinedButton(onClick = {
                        showColor = !showColor
                        renderer.setColorMode(showColor)
                    }) {
                        Text(text = if (showColor) s.viewerPlain else s.viewerColor)
                    }
                }
                Button(onClick = {
                    showPoints = !showPoints
                    renderer.setPointMode(showPoints)
                }) {
                    Text(text = if (showPoints) s.viewerMesh else s.viewerPoints)
                }
                OutlinedButton(onClick = {
                    editing = !editing
                    if (!editing) {
                        cropArmed = false
                    }
                    renderer.setCropArmed(editing && cropArmed)
                }) {
                    Text(text = s.editMode)
                }
                val kind = source?.getOrNull(0) ?: 0L
                if (kind >= 2L) {
                    OutlinedButton(onClick = {
                        CamlidarCapture.scanSetPhotoFloor(kind == 2L)
                        source = CamlidarCapture.scanMeshSource()
                    }) {
                        Text(text = if (kind == 2L) s.viewerShowFloor else s.viewerHideFloor)
                    }
                }
            }
            if (editing) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    OutlinedButton(onClick = {
                        cropArmed = !cropArmed
                        renderer.setCropArmed(cropArmed)
                    }) {
                        Text(
                            text = if (cropOn || cropArmed) {
                                L10n.sub(s.editRadius, String.format(Locale.US, "%.2f", radius))
                            } else {
                                s.editCrop
                            },
                        )
                    }
                    OutlinedButton(onClick = {
                        recenter = !recenter
                        pushEdit()
                    }) {
                        Text(
                            text = if (recenter) "[x] ${s.editRecenter}" else s.editRecenter,
                        )
                    }
                }
                if (cropOn || cropArmed) {
                    Text(
                        text = s.editCropHint,
                        style = MaterialTheme.typography.bodySmall,
                    )
                    Slider(
                        value = radius,
                        onValueChange = { value ->
                            radius = value
                            pushEdit()
                        },
                        valueRange = 0.02f..1.0f,
                    )
                }
                Text(
                    text = L10n.sub(s.editScale, String.format(Locale.US, "%.1f", scale)),
                    style = MaterialTheme.typography.bodySmall,
                )
                Slider(
                    value = scale,
                    onValueChange = { value ->
                        scale = value
                        pushEdit()
                    },
                    valueRange = 0.1f..5.0f,
                )
                OutlinedButton(onClick = {
                    cropOn = false
                    cropArmed = false
                    recenter = false
                    scale = 1.0f
                    radius = 0.15f
                    renderer.setCropArmed(false)
                    pushEdit()
                }) {
                    Text(text = s.editReset)
                }
                if (cropped > 0L) {
                    Text(
                        text = L10n.sub2(s.editInfo, "$cropped", "$points"),
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
            }
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                OutlinedButton(onClick = { exportAsync(0, "camlidar-scan.ply") }) {
                    Text(text = s.viewerExportPly)
                }
                OutlinedButton(onClick = { exportAsync(1, "camlidar-scan.obj") }) {
                    Text(text = s.viewerExportObj)
                }
                OutlinedButton(onClick = { exportAsync(2, "camlidar-scan.stl") }) {
                    Text(text = s.viewerExportStl)
                }
            }
            if (status != null) {
                Text(text = status!!, style = MaterialTheme.typography.bodySmall)
            }
            Text(text = s.viewerHint, style = MaterialTheme.typography.bodySmall)
        }
    }
}

/**
 * GLES3 renderer for the viewer: shaded triangles (or points) around an
 * orbit camera over the EDITED mesh. Data refresh follows the fusion frame
 * counter plus the edit version, so the draw cost stays flat while nothing
 * changes.
 */
private class MeshViewerRenderer(
    private val onStats: (rawPoints: Long, points: Long, triangles: Long, cropped: Long) -> Unit,
    private val onCropPicked: (center: FloatArray) -> Unit,
    private val onHasColor: (Boolean) -> Unit,
) : GLSurfaceView.Renderer {

    private val mainHandler = android.os.Handler(android.os.Looper.getMainLooper())

    // Orbit state (GL thread only; gestures arrive on the UI thread and are
    // forwarded through requestRender + pending deltas).
    private var azimuthDeg = 0f
    private var elevationDeg = 25f
    private var distFactor = 1f
    @Volatile private var pointMode = false
    @Volatile private var cropArmed = false

    private var lastKey: Long = -1
    private var vertexBuffer: FloatBuffer? = null
    private var indexBuffer: IntBuffer? = null
    private var colorBuffer: ByteBuffer? = null
    @Volatile private var colorMode = true
    private var indexCount = 0
    // Vertex count actually held by the buffers: the points fallback draws
    // exactly this many vertices, not the whole buffer capacity (a reused
    // larger buffer would paint a garbage zero-vertex tail at the origin).
    private var vertCount = 0

    private var program = 0
    private var positionHandle = 0
    private var normalHandle = 0
    private var colorHandle = 0
    private var useColorHandle = 0
    private var mvpHandle = 0
    private val mvpMatrix = FloatArray(16)
    private val invMvp = FloatArray(16)
    private val eye = FloatArray(3)
    private var pickRadius = 0.5f
    private var viewportW = 1
    private var viewportH = 1

    // UI-thread gesture accumulators (single writer; renderer drains them).
    private val pendingDrag = FloatArray(2)
    private var pendingScale = 1f
    private val pendingTap = FloatArray(2)
    @Volatile private var hasPendingTap = false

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

                override fun onSingleTapUp(e: MotionEvent): Boolean {
                    if (cropArmed) {
                        pendingTap[0] = e.x
                        pendingTap[1] = e.y
                        hasPendingTap = true
                        view.requestRender()
                        return true
                    }
                    return false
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

    fun setColorMode(enabled: Boolean) {
        colorMode = enabled
    }

    fun setCropArmed(enabled: Boolean) {
        cropArmed = enabled
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.09f, 0.11f, 1f)
        program = buildProgram()
        positionHandle = GLES20.glGetAttribLocation(program, "a_position")
        normalHandle = GLES20.glGetAttribLocation(program, "a_normal")
        mvpHandle = GLES20.glGetUniformLocation(program, "u_mvp")
        colorHandle = GLES20.glGetAttribLocation(program, "a_color")
        useColorHandle = GLES20.glGetUniformLocation(program, "u_use_color")
        lastKey = -1
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewportW = width.coerceAtLeast(1)
        viewportH = height.coerceAtLeast(1)
        lastKey = -1
    }

    override fun onDrawFrame(gl: GL10?) {
        drainGestures()
        if (hasPendingTap) {
            hasPendingTap = false
            val hit = pickCropCenter(pendingTap[0], pendingTap[1])
            if (hit != null) {
                cropArmed = false
                mainHandler.post { onCropPicked(hit) }
            }
        }
        val stats = CamlidarCapture.scanStats()
        if (stats == null) {
            mainHandler.post { onStats(0, 0, 0, 0) }
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
            return
        }
        // Post the raw counts before the edit-info read: scanMeshEditInfo
        // holds the fusion mutex while the mesh build runs (cleanup steps
        // included), and that build can take a while on a fresh scan -
        // posting first keeps the screen off the "empty" gate meanwhile.
        mainHandler.post { onStats(stats[1], 0, 0, 0) }
        val editInfo = CamlidarCapture.scanMeshEditInfo()
        if (editInfo == null) {
            // The fusion session died between the two reads (Reset): the
            // empty gate must win over the counts posted above.
            mainHandler.post { onStats(0, 0, 0, 0) }
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
            return
        }
        mainHandler.post { onStats(stats[1], editInfo[4], editInfo[5], editInfo[1]) }
        val key = stats[0] * 1000003L + editInfo[0]
        if (key != lastKey) {
            lastKey = key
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
        val cb = colorBuffer
        val colored = colorMode && cb != null
        GLES20.glUniform1f(useColorHandle, if (colored) 1f else 0f)
        if (colored) {
            GLES20.glVertexAttribPointer(colorHandle, 3, GLES20.GL_UNSIGNED_BYTE, true, 0, cb)
            GLES20.glEnableVertexAttribArray(colorHandle)
        }

        val ib = indexBuffer
        if (ib != null && indexCount > 0 && !pointMode) {
            GLES30.glDrawElements(GLES30.GL_TRIANGLES, indexCount, GLES30.GL_UNSIGNED_INT, ib)
        } else {
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, vertCount)
        }
        if (colored) {
            GLES20.glDisableVertexAttribArray(colorHandle)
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
        val verts = CamlidarCapture.scanMeshEditedVertices() ?: return
        if (verts.isEmpty()) {
            vertexBuffer = null
            indexBuffer = null
            colorBuffer = null
            indexCount = 0
            vertCount = 0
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
        vertCount = verts.size / 6
        val colors = CamlidarCapture.scanMeshEditedColors()
        colorBuffer = if (colors != null && colors.size == vertCount * 3) {
            ByteBuffer.allocateDirect(colors.size).order(ByteOrder.nativeOrder()).apply {
                put(colors)
                position(0)
            }
        } else {
            null
        }
        val colored = colorBuffer != null
        mainHandler.post { onHasColor(colored) }

        // GLES30 glDrawElements takes u32 indices: no vertex-count cap -
        // the viewer draws the full mesh even past 65k vertices.
        val indices = CamlidarCapture.scanMeshEditedIndices()
        val n = indices?.size ?: 0
        if (!pointMode && n > 0 && indices != null) {
            val ib = indexBuffer
            if (ib == null || ib.capacity() < n) {
                indexBuffer = ByteBuffer.allocateDirect(n * 4)
                    .order(ByteOrder.nativeOrder()).asIntBuffer()
            }
            indexBuffer!!.clear()
            for (v in indices) {
                indexBuffer!!.put(v)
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
        val count = vertCount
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
        pickRadius = safeRadius
        val dist = safeRadius * 2.5f * distFactor
        val azimRad = Math.toRadians(azimuthDeg.toDouble())
        val elevRad = Math.toRadians(elevationDeg.toDouble())
        eye[0] = cx + dist * Math.cos(elevRad).toFloat() * Math.sin(azimRad).toFloat()
        eye[1] = cy + dist * Math.sin(elevRad).toFloat()
        eye[2] = cz + dist * Math.cos(elevRad).toFloat() * Math.cos(azimRad).toFloat()

        val view = FloatArray(16)
        android.opengl.Matrix.setLookAtM(view, 0, eye[0], eye[1], eye[2], cx, cy, cz, 0f, 1f, 0f)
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
        android.opengl.Matrix.invertM(invMvp, 0, mvp, 0)
    }

    // Screen-point to world ray through the current camera; returns the
    // vertex closest to the ray within 15% of the model radius, or null.
    private fun pickCropCenter(px: Float, py: Float): FloatArray? {
        val vb = vertexBuffer ?: return null
        val count = vertCount
        if (count <= 0) {
            return null
        }
        val nx = 2f * px / viewportW - 1f
        val ny = 1f - 2f * py / viewportH
        val near = unprojectNdc(nx, ny, 0.1f) ?: return null
        val far = unprojectNdc(nx, ny, 0.9f) ?: return null
        var dx = far[0] - near[0]
        var dy = far[1] - near[1]
        var dz = far[2] - near[2]
        val len = kotlin.math.sqrt(dx * dx + dy * dy + dz * dz)
        if (len <= 1e-9f) {
            return null
        }
        dx /= len; dy /= len; dz /= len

        var bestIndex = -1
        var bestDist = Float.MAX_VALUE
        var bestX = 0f; var bestY = 0f; var bestZ = 0f
        for (i in 0 until count) {
            val x = vb.get(i * 6 + 0)
            val y = vb.get(i * 6 + 1)
            val z = vb.get(i * 6 + 2)
            val wx = x - near[0]
            val wy = y - near[1]
            val wz = z - near[2]
            // Perpendicular distance from the vertex to the ray.
            val cx = wy * dz - wz * dy
            val cy = wz * dx - wx * dz
            val cz = wx * dy - wy * dx
            val dist = kotlin.math.sqrt(cx * cx + cy * cy + cz * cz)
            if (dist < bestDist) {
                bestDist = dist
                bestIndex = i
                bestX = x; bestY = y; bestZ = z
            }
        }
        if (bestIndex < 0 || bestDist > pickRadius * 0.15f) {
            return null
        }
        return floatArrayOf(bestX, bestY, bestZ)
    }

    private fun unprojectNdc(nx: Float, ny: Float, nz: Float): FloatArray? {
        val vec = floatArrayOf(nx, ny, nz, 1f)
        android.opengl.Matrix.multiplyMV(vec, 0, invMvp, 0, vec, 0)
        if (kotlin.math.abs(vec[3]) <= 1e-9f) {
            return null
        }
        return floatArrayOf(vec[0] / vec[3], vec[1] / vec[3], vec[2] / vec[3])
    }

    private fun buildProgram(): Int {
        val vertex = """
            attribute vec3 a_position;
            attribute vec3 a_normal;
            attribute vec3 a_color;
            uniform mat4 u_mvp;
            varying vec3 v_normal;
            varying vec3 v_color;
            void main() {
                gl_Position = u_mvp * vec4(a_position, 1.0);
                v_color = a_color;
                v_normal = a_normal;
            }
        """.trimIndent()
        val fragment = """
            precision mediump float;
            uniform float u_use_color;
            varying vec3 v_normal;
            varying vec3 v_color;
            void main() {
                vec3 n = normalize(v_normal);
                float shade = 0.45 + 0.55 * abs(n.z);
                // Photos already carry the light: shade colours only slightly.
                vec3 photo = v_color * (0.85 + 0.15 * abs(n.z));
                vec3 plain = vec3(0.35, 0.75, 0.95) * shade;
                gl_FragColor = vec4(mix(plain, photo, u_use_color), 1.0);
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
