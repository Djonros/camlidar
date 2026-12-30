package ru.camlidar.app

import android.annotation.SuppressLint
import android.content.Context
import android.content.Intent
import android.graphics.Bitmap
import android.opengl.GLES20
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.os.Handler
import android.os.Looper
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.PixelCopy
import android.view.ScaleGestureDetector
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.ArrowBack
import androidx.compose.material.icons.filled.MoreVert
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.FileProvider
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
import kotlin.coroutines.resume
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.suspendCancellableCoroutine
import kotlinx.coroutines.withContext

/**
 * One saved model: large viewer, a few switches and one way out, "save or
 * send". [fresh] = just scanned, its source photos are still in memory.
 */
@Composable
fun ModelScreen(
    lang: L10n.Lang,
    modelId: String,
    fresh: Boolean,
    onBack: () -> Unit,
) {
    val context = LocalContext.current
    val t = UiText.of(lang)
    val s = L10n.strings(lang)
    val scope = rememberCoroutineScope()

    var loading by remember { mutableStateOf(true) }
    // False until this very model is in the core: it may still hold another.
    var ready by remember { mutableStateOf(false) }
    var title by remember { mutableStateOf("") }
    var menu by remember { mutableStateOf(false) }
    var renaming by remember { mutableStateOf<String?>(null) }
    var deleting by remember { mutableStateOf(false) }
    var saveFormats by remember { mutableStateOf<List<ModelFormat>?>(null) }
    var rawPoints by remember { mutableStateOf(0L) }
    var points by remember { mutableStateOf(0L) }
    var cropped by remember { mutableStateOf(0L) }
    var showPoints by remember { mutableStateOf(false) }
    var showColor by remember { mutableStateOf(true) }
    var hasColor by remember { mutableStateOf(false) }
    var showFloor by remember { mutableStateOf(false) }
    // [source, photos used, voxel 0.1 mm, completed percent]
    var source by remember { mutableStateOf(null as LongArray?) }
    var sizeMm by remember { mutableStateOf(null as LongArray?) }
    var editing by remember { mutableStateOf(false) }
    var sizing by remember { mutableStateOf(false) }
    var cropOn by remember { mutableStateOf(false) }
    var cropArmed by remember { mutableStateOf(false) }
    var cropCenter by remember { mutableStateOf(FloatArray(3)) }
    var radius by remember { mutableStateOf(0.15f) }
    var scale by remember { mutableStateOf(1.0f) }
    var status by remember { mutableStateOf<String?>(null) }

    // The size needs the edited mesh: off the main thread, and only once a
    // slider rests.
    LaunchedEffect(ready, showFloor, cropOn, cropCenter, radius, scale) {
        if (ready) {
            delay(150)
            withContext(Dispatchers.IO) {
                CamlidarCapture.scanMeshSource() to CamlidarCapture.scanMeshSize()
            }.let { (from, size) ->
                source = from
                sizeMm = size
            }
        }
    }

    fun pushEdit() {
        CamlidarCapture.scanSetMeshEdit(
            cropOn, cropCenter[0].toDouble(), cropCenter[1].toDouble(), cropCenter[2].toDouble(),
            radius.toDouble(), false, scale != 1.0f, scale.toDouble(),
        )
    }

    val renderer = remember {
        MeshViewerRenderer(
            onStats = { raw, p, _, c ->
                rawPoints = raw
                points = p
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

    LaunchedEffect(modelId) {
        val name = withContext(Dispatchers.IO) {
            if (ModelStore.open(context, modelId)) {
                ModelStore.find(context, modelId)?.name ?: ""
            } else {
                null
            }
        }
        loading = false
        if (name == null) {
            status = t.openFailed
            return@LaunchedEffect
        }
        title = name
        ready = true
        // Picture for the list, once the viewer has surely drawn the model.
        if (!ModelStore.hasThumbnail(context, modelId)) {
            delay(1500)
            captureSquare(glView)?.let {
                withContext(Dispatchers.IO) { ModelStore.saveThumbnail(context, modelId, it) }
            }
        }
    }

    val activity = context as? androidx.activity.ComponentActivity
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
        onDispose {
            activity?.lifecycle?.removeObserver(observer)
            glView.onPause()
        }
    }

    val kind = source?.getOrNull(0) ?: 0L
    val completed = source?.getOrNull(3) ?: 0L
    val sizeText = sizeMm?.let { ModelStore.sizeText(it.toList(), t) }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(MaterialTheme.colorScheme.background)
            .safeDrawingPadding(),
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            IconButton(onClick = onBack) {
                Icon(Icons.Filled.ArrowBack, contentDescription = t.back)
            }
            Text(
                text = title,
                style = MaterialTheme.typography.titleLarge,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
                modifier = Modifier.weight(1f),
            )
            Box {
                IconButton(onClick = { menu = true }) {
                    Icon(Icons.Filled.MoreVert, contentDescription = t.more)
                }
                DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                    DropdownMenuItem(
                        text = { Text(text = t.rename) },
                        onClick = {
                            menu = false
                            renaming = title
                        },
                    )
                    DropdownMenuItem(
                        text = { Text(text = t.delete) },
                        onClick = {
                            menu = false
                            deleting = true
                        },
                    )
                }
            }
        }
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f)
                .background(Color(0xFF14171C)),
        ) {
            AndroidView(modifier = Modifier.fillMaxSize(), factory = { glView })
            if (!ready) {
                Box(modifier = Modifier.fillMaxSize().background(Color(0xFF14171C)))
            }
            if (loading) {
                Text(
                    text = t.loading,
                    color = Color.White,
                    modifier = Modifier.align(Alignment.Center),
                )
            } else if (!ready || rawPoints <= 0L) {
                Text(
                    text = status ?: t.nothingYet,
                    color = Color.White,
                    textAlign = TextAlign.Center,
                    modifier = Modifier
                        .align(Alignment.Center)
                        .padding(16.dp),
                )
            }
            if (cropArmed) {
                Text(
                    text = t.cropPick,
                    color = Color.White,
                    textAlign = TextAlign.Center,
                    modifier = Modifier
                        .align(Alignment.TopCenter)
                        .padding(10.dp)
                        .background(Color(0x99000000), RoundedCornerShape(10.dp))
                        .padding(horizontal = 12.dp, vertical = 6.dp),
                )
            }
        }
        if (ready && rawPoints > 0L) {
            Column(
                modifier = Modifier.padding(horizontal = 16.dp, vertical = 8.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    if (hasColor) {
                        Choice(t.colour, showColor) {
                            showColor = !showColor
                            renderer.setColorMode(showColor)
                        }
                    }
                    if (kind >= 2L) {
                        Choice(t.floor, showFloor) {
                            showFloor = !showFloor
                            CamlidarCapture.scanSetPhotoFloor(showFloor)
                        }
                    }
                    Choice(t.crop, editing) {
                        editing = !editing
                        if (!editing) cropArmed = false
                        renderer.setCropArmed(editing && cropArmed)
                    }
                    Choice(t.size, sizing) { sizing = !sizing }
                    Choice(t.points, showPoints) {
                        showPoints = !showPoints
                        renderer.setPointMode(showPoints)
                    }
                }
                val note = when {
                    sizeText == null -> ""
                    kind == 1L -> UiText.fill(t.sceneNote, sizeText)
                    kind == 0L -> UiText.fill(t.draftNote, sizeText)
                    else -> UiText.fill(t.completed, sizeText, completed)
                }
                Text(text = note, style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant)
            }
            if (editing) {
                Column(
                    modifier = Modifier.padding(horizontal = 16.dp),
                    verticalArrangement = Arrangement.spacedBy(4.dp),
                ) {
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        OutlinedButton(onClick = {
                            cropArmed = !cropArmed
                            renderer.setCropArmed(cropArmed)
                        }) {
                            Text(text = if (cropOn || cropArmed) {
                                UiText.fill(t.cropRadius,
                                    String.format(Locale.US, "%.0f", radius * 100.0))
                            } else t.crop)
                        }
                        if (cropOn || cropArmed) {
                            Slider(
                                value = radius,
                                onValueChange = { radius = it; pushEdit() },
                                valueRange = 0.02f..1.0f,
                                modifier = Modifier.weight(1f),
                            )
                        }
                    }
                    if (cropped > 0L) {
                        Text(
                            text = L10n.sub2(s.editInfo, "$cropped", "$points"),
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    TextButton(onClick = {
                        cropOn = false; cropArmed = false; radius = 0.15f
                        renderer.setCropArmed(false); pushEdit()
                    }) { Text(text = t.reset) }
                }
            }
            if (sizing) {
                Row(
                    modifier = Modifier.padding(horizontal = 16.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Text(
                        text = "×" + String.format(Locale.US, "%.1f", scale),
                        style = MaterialTheme.typography.bodyMedium,
                    )
                    Slider(
                        value = scale,
                        onValueChange = { scale = it; pushEdit() },
                        valueRange = 0.1f..5.0f,
                        modifier = Modifier.weight(1f),
                    )
                    TextButton(onClick = { scale = 1.0f; pushEdit() }) { Text(text = t.reset) }
                }
            }
        }
        if (ready && rawPoints > 0L) {
            Column(
                modifier = Modifier.padding(horizontal = 16.dp, vertical = 8.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                status?.let {
                    Text(text = it, style = MaterialTheme.typography.bodyMedium)
                }
                Button(
                    onClick = { saveFormats = ModelFormat.values().toList() },
                    shape = RoundedCornerShape(16.dp),
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(56.dp),
                ) {
                    Text(text = t.saveOrSend, style = MaterialTheme.typography.titleMedium)
                }
                OutlinedButton(
                    onClick = { saveFormats = listOf(ModelFormat.STL) },
                    shape = RoundedCornerShape(16.dp),
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(48.dp),
                ) {
                    Text(text = t.forPrint)
                }
            }
        }
    }

    saveFormats?.let { formats ->
        SavePanel(
            t = t,
            baseName = fileName(title),
            formats = formats,
            withPhotos = fresh && formats.size > 1,
            onDismiss = { saveFormats = null },
            onMessage = {
                status = it
                saveFormats = null
            },
        )
    }
    renaming?.let { value ->
        AlertDialog(
            onDismissRequest = { renaming = null },
            title = { Text(text = t.rename) },
            text = {
                OutlinedTextField(
                    value = value,
                    onValueChange = { renaming = it.take(60) },
                    label = { Text(text = t.name) },
                    singleLine = true,
                )
            },
            confirmButton = {
                TextButton(onClick = {
                    val name = value.trim()
                    renaming = null
                    if (name.isNotEmpty()) {
                        scope.launch {
                            val ok = withContext(Dispatchers.IO) {
                                ModelStore.rename(context, modelId, name)
                            }
                            if (ok) title = name else status = t.saveFailed
                        }
                    }
                }) { Text(text = t.ok) }
            },
            dismissButton = {
                TextButton(onClick = { renaming = null }) { Text(text = t.cancel) }
            },
        )
    }
    if (deleting) {
        AlertDialog(
            onDismissRequest = { deleting = false },
            text = { Text(text = UiText.fill(t.deleteAsk, title)) },
            confirmButton = {
                TextButton(onClick = {
                    deleting = false
                    scope.launch {
                        withContext(Dispatchers.IO) { ModelStore.delete(context, modelId) }
                        onBack()
                    }
                }) { Text(text = t.delete, color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = {
                TextButton(onClick = { deleting = false }) { Text(text = t.cancel) }
            },
        )
    }
}

/** Centre square of the GL view, 256 px; null when the copy fails. */
private suspend fun captureSquare(view: GLSurfaceView): Bitmap? {
    if (view.width <= 0 || view.height <= 0) {
        return null
    }
    val full = Bitmap.createBitmap(view.width, view.height, Bitmap.Config.ARGB_8888)
    val ok = suspendCancellableCoroutine { done ->
        try {
            PixelCopy.request(
                view, full, { rc -> done.resume(rc == PixelCopy.SUCCESS) },
                Handler(Looper.getMainLooper()),
            )
        } catch (_: IllegalArgumentException) {
            done.resume(false) // the surface is already gone
        }
    }
    if (!ok) {
        return null
    }
    val side = minOf(full.width, full.height)
    val square =
        Bitmap.createBitmap(full, (full.width - side) / 2, (full.height - side) / 2, side, side)
    return Bitmap.createScaledBitmap(square, 256, 256, true)
}

/** Model name as a file name every system accepts. */
internal fun fileName(title: String): String =
    title.map { if (it.isLetterOrDigit() || it == '-') it else '_' }
        .joinToString("").trim('_').ifEmpty { "camlidar-model" }

@Composable
private fun Choice(label: String, selected: Boolean, onClick: () -> Unit) {
    FilterChip(selected = selected, onClick = onClick, label = { Text(text = label) })
}

enum class ModelFormat(val id: Int, val ext: String, val mime: String) {
    PLY(0, "ply", "application/octet-stream"),
    OBJ(1, "obj", "model/obj"),
    STL(2, "stl", "model/stl"),
}

/** "Save or send": format list, then the system save dialog or share sheet. */
@Composable
private fun SavePanel(
    t: UiText,
    baseName: String,
    formats: List<ModelFormat>,
    withPhotos: Boolean,
    onDismiss: () -> Unit,
    onMessage: (String) -> Unit,
) {
    val context = LocalContext.current
    val scope = rememberCoroutineScope()
    var busy by remember { mutableStateOf(false) }
    var pending by remember { mutableStateOf<File?>(null) }
    val saveLauncher = rememberLauncherForActivityResult(
        ActivityResultContracts.CreateDocument("application/octet-stream"),
    ) { uri ->
        val file = pending
        pending = null
        if (uri == null || file == null) {
            return@rememberLauncherForActivityResult
        }
        scope.launch {
            val ok = withContext(Dispatchers.IO) {
                runCatching {
                    context.contentResolver.openOutputStream(uri)?.use { out ->
                        file.inputStream().use { it.copyTo(out) }
                    } != null
                }.getOrDefault(false)
            }
            onMessage(if (ok) t.saved else t.saveFailed)
        }
    }

    // Writes the file off the main thread, then hands it over.
    fun produce(ext: String, write: (ByteArray) -> Int, then: (File) -> Unit) {
        if (busy) {
            return
        }
        busy = true
        scope.launch {
            val dir = File(context.cacheDir, "exports")
            val file = File(dir, "$baseName.$ext")
            val rc = withContext(Dispatchers.IO) {
                // Earlier exports are only copies; keep the cache small.
                dir.deleteRecursively()
                dir.mkdirs()
                write(file.absolutePath.toByteArray(Charsets.UTF_8))
            }
            busy = false
            when (rc) {
                CamlidarJni.ERR_OK -> then(file)
                CamlidarJni.ERR_LICENSE_REQUIRED -> onMessage(t.needLicense)
                else -> onMessage(t.saveFailed)
            }
        }
    }

    @Composable
    fun FileRow(label: String, ext: String, mime: String, write: (ByteArray) -> Int) {
        Text(text = label, style = MaterialTheme.typography.titleSmall)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedButton(
                enabled = !busy,
                onClick = {
                    produce(ext, write) {
                        pending = it
                        saveLauncher.launch(it.name)
                    }
                },
            ) { Text(text = t.save) }
            OutlinedButton(
                enabled = !busy,
                onClick = { produce(ext, write) { shareFile(context, it, mime) } },
            ) { Text(text = t.send) }
        }
    }

    AlertDialog(
        onDismissRequest = { if (!busy) onDismiss() },
        title = { Text(text = t.saveOrSend) },
        text = {
            Column(
                modifier = Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                for (format in formats) {
                    val label = when (format) {
                        ModelFormat.PLY -> t.fmtPly
                        ModelFormat.OBJ -> t.fmtObj
                        ModelFormat.STL -> t.fmtStl
                    }
                    FileRow(label, format.ext, format.mime) {
                        CamlidarCapture.scanExport(it, format.id)
                    }
                }
                if (withPhotos) {
                    FileRow(t.sourcePhotos, "cmlscan", "application/octet-stream") {
                        CamlidarCapture.scanKeyframeExport(it)
                    }
                }
                if (busy) {
                    Text(text = t.preparing)
                }
            }
        },
        confirmButton = {
            TextButton(onClick = onDismiss, enabled = !busy) { Text(text = t.close) }
        },
    )
}

private fun shareFile(context: Context, file: File, mime: String) {
    val uri = FileProvider.getUriForFile(context, context.packageName + ".fileprovider", file)
    val intent = Intent(Intent.ACTION_SEND).apply {
        type = mime
        putExtra(Intent.EXTRA_STREAM, uri)
        addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
    }
    runCatching { context.startActivity(Intent.createChooser(intent, null)) }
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
        val editInfo = CamlidarCapture.scanMeshEditInfo()
        if (editInfo == null) {
            // The fusion session died between the two reads (Reset): the
            // empty gate must win over the counts posted above.
            mainHandler.post { onStats(0, 0, 0, 0) }
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
            return
        }
        // A crop can hide everything: the dropped triangles still count as a
        // model, otherwise the reset button would vanish with it.
        mainHandler.post {
            onStats(editInfo[4] + editInfo[1], editInfo[4], editInfo[5], editInfo[1])
        }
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
