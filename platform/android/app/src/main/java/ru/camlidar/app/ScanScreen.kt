package ru.camlidar.app

import android.Manifest
import android.content.pm.PackageManager
import android.opengl.GLSurfaceView
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import java.io.File

/**
 * Scan screen (docs/architecture.md, capture increment): ARCore Depth API
 * capture into the fused cloud, live 3D preview (free), and mesh export
 * (PLY/OBJ behind the license gate). Captured on the GL thread; UI state
 * flows back through renderer callbacks.
 */
@Composable
fun ScanScreen(
    lang: L10n.Lang,
    onBack: () -> Unit,
) {
    val context = LocalContext.current
    val s = L10n.strings(lang)

    var cameraGranted by remember {
        mutableStateOf(
            ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                PackageManager.PERMISSION_GRANTED,
        )
    }
    var permissionRequested by remember { mutableStateOf(false) }
    var status by remember { mutableStateOf<String?>(null) }
    var frames by remember { mutableStateOf(0L) }
    var points by remember { mutableStateOf(0L) }
    var triangles by remember { mutableStateOf(0L) }
    var gatePermille by remember { mutableStateOf(0L) }
    var tracking by remember { mutableStateOf(false) }
    var rawDepthMode by remember { mutableStateOf(false) }
    var captureState by remember { mutableStateOf(CaptureState.IDLE) }
    var storedFrames by remember { mutableStateOf(0L) }
    var volumeEnabled by remember { mutableStateOf(false) }
    var volumeRadius by remember { mutableStateOf(ArCoreMath.VOLUME_DEFAULT_RADIUS) }
    var volumeDist by remember { mutableStateOf(0.0) }
    var reprocessing by remember { mutableStateOf(false) }
    var turntable by remember { mutableStateOf(false) }
    var objectMode by remember { mutableStateOf(false) }
    var objectSeeded by remember { mutableStateOf(false) }

    val permissionLauncher =
        rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            cameraGranted = granted
            permissionRequested = true
        }

    LaunchedEffect(cameraGranted) {
        if (!cameraGranted && !permissionRequested) {
            permissionLauncher.launch(Manifest.permission.CAMERA)
        }
    }

    // Export flow: write to app cache via JNI (license gate runs natively),
    // then copy to the user-chosen SAF destination. The mesh build + write
    // runs on Dispatchers.IO: it serializes the whole cloud while holding
    // the fusion mutex (blocking the GL thread), so it must never run on
    // the main thread - on a big cloud that is an ANR.
    var pendingExportFile by remember { mutableStateOf<File?>(null) }
    var exporting by remember { mutableStateOf(false) }
    val scope = rememberCoroutineScope()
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

    // Runs scanExport off the main thread; on success launches the SAF
    // save dialog (which must be created on the main thread anyway).
    fun exportAsync(format: Int, fileName: String) {
        if (exporting) {
            return
        }
        exporting = true
        status = s.scanExportPreparing
        scope.launch(Dispatchers.IO) {
            val tmp = File(context.cacheDir, fileName)
            val rc = CamlidarCapture.scanExport(tmp.absolutePath.toByteArray(Charsets.UTF_8), format)
            scope.launch(Dispatchers.Main) {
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

    val renderer = remember {
        ScanRenderer(
            context = context,
            onStats = { f, p, t, gate, tr, _, rawDepth ->
                frames = f
                points = p
                triangles = t
                gatePermille = gate
                tracking = tr
                rawDepthMode = rawDepth
                storedFrames = CamlidarCapture.scanFramesStored()
            },
            onCaptureState = { state ->
                captureState = state
                if (state == CaptureState.CAPTURING) status = null
            },
            onError = { code -> status = code },
            onVolumeInfo = { enabled, radius, distM ->
                volumeEnabled = enabled
                volumeRadius = radius
                volumeDist = distM
            },
            onObjectSeed = { seeded -> objectSeeded = seeded },
        )
    }

    fun reprocessAsync() {
        if (reprocessing || exporting) {
            return
        }
        reprocessing = true
        status = s.scanReprocessRunning
        scope.launch(Dispatchers.IO) {
            val rc = CamlidarCapture.scanReprocess()
            scope.launch(Dispatchers.Main) {
                reprocessing = false
                renderer.invalidatePreview()
                status = if (rc == CamlidarJni.ERR_OK) s.scanReprocessDone else s.scanExportFailed
            }
        }
    }

    // GLSurfaceView requires onPause/onResume from the Activity lifecycle:
    // without them the GL thread keeps calling session.update() against a
    // paused ARCore session (and the camera stays open in background).
    val glView = remember {
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(3)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
            renderer.attachGestures(this)
        }
    }
    DisposableEffect(cameraGranted, glView) {
        val activity = context as? ComponentActivity
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    activity?.let { glView.onResume() }
                    if (cameraGranted) renderer.resumeSession()
                }
                Lifecycle.Event.ON_PAUSE -> {
                    // GL first: the render thread must be idle (no update()
                    // in flight) before session.pause() runs on the main
                    // thread; ARCore forbids concurrent calls.
                    activity?.let { glView.onPause() }
                    if (cameraGranted) renderer.pauseSession()
                }
                else -> Unit
            }
        }
        activity?.lifecycle?.addObserver(observer)
        // Entering mid-resume (permission granted, recomposition): the
        // lifecycle already emitted ON_RESUME, so drive the start here.
        if (activity?.lifecycle?.currentState?.isAtLeast(Lifecycle.State.RESUMED) == true) {
            glView.onResume()
            if (cameraGranted) renderer.resumeSession()
        }
        onDispose {
            activity?.lifecycle?.removeObserver(observer)
            glView.onPause()
            renderer.pauseSession()
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(text = s.scanTitle, style = MaterialTheme.typography.headlineSmall)
        if (!cameraGranted) {
            Text(text = s.scanCameraNeeded, style = MaterialTheme.typography.bodyMedium)
            Button(onClick = { permissionLauncher.launch(Manifest.permission.CAMERA) }) {
                Text(text = s.scanGrantCamera)
            }
        } else {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(320.dp),
            ) {
                AndroidView(
                    modifier = Modifier.fillMaxSize(),
                    factory = { glView },
                )
            }
            when (captureState) {
                CaptureState.IDLE -> Text(
                    text = s.scanHintIdle,
                    style = MaterialTheme.typography.bodySmall,
                )
                CaptureState.ARMED -> Text(
                    text = s.scanHintArmed,
                    style = MaterialTheme.typography.bodySmall,
                )
                CaptureState.CAPTURING -> Text(
                    text = if (tracking) s.scanTrackingOk else s.scanTrackingLost,
                    style = MaterialTheme.typography.bodySmall,
                )
                CaptureState.PAUSED -> Text(
                    text = s.scanHintPaused,
                    style = MaterialTheme.typography.bodySmall,
                )
            }
            Text(
                text = L10n.sub4(
                    s.scanStatsLine, "$frames", "$points", "$triangles",
                    if (rawDepthMode) s.scanDepthRaw else s.scanDepthAuto,
                ),
                style = MaterialTheme.typography.bodySmall,
            )
            if (gatePermille > 0) {
                Text(
                    text = L10n.sub2(
                        s.scanGateLine, "$gatePermille",
                        String.format(java.util.Locale.US, "%.1f", gatePermille / 10.0),
                    ),
                    style = MaterialTheme.typography.bodySmall,
                )
            }
            if (captureState != CaptureState.IDLE) {
                val radiusLabel = String.format(java.util.Locale.US, "%.2f", volumeRadius)
                val distLabel = String.format(java.util.Locale.US, "%.2f", volumeDist)
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = androidx.compose.ui.Alignment.CenterVertically,
                ) {
                    OutlinedButton(
                        onClick = { renderer.requestAutoCenter() },
                        modifier = Modifier.weight(1f),
                    ) {
                        Text(text = s.scanVolumeRecenter)
                    }
                    OutlinedButton(onClick = { renderer.adjustRadius(0.9) }) {
                        Text(text = s.scanVolumeSmaller)
                    }
                    OutlinedButton(onClick = { renderer.adjustRadius(1.1) }) {
                        Text(text = s.scanVolumeLarger)
                    }
                }
                Text(
                    text = L10n.sub2(s.scanVolumeInfo, radiusLabel, distLabel),
                    style = MaterialTheme.typography.bodySmall,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = androidx.compose.ui.Alignment.CenterVertically,
                ) {
                    androidx.compose.material3.Switch(
                        checked = turntable,
                        onCheckedChange = { checked ->
                            turntable = checked
                            renderer.setTurntableMode(checked)
                        },
                    )
                    Column {
                        Text(text = s.scanTurntable, style = MaterialTheme.typography.bodyMedium)
                        Text(
                            text = s.scanTurntableHint,
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                }
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = androidx.compose.ui.Alignment.CenterVertically,
                ) {
                    androidx.compose.material3.Switch(
                        checked = objectMode,
                        onCheckedChange = { checked ->
                            objectMode = checked
                            renderer.setObjectMode(checked)
                        },
                    )
                    Column {
                        Text(text = s.scanObjectMode, style = MaterialTheme.typography.bodyMedium)
                        Text(
                            text = if (objectMode && objectSeeded) s.scanObjectSeeded
                            else s.scanObjectModeHint,
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                }
                val canReprocess = frames > 0 && storedFrames == frames && !reprocessing && !exporting
                Button(
                    onClick = { reprocessAsync() },
                    enabled = canReprocess,
                ) {
                    Text(text = if (reprocessing) s.scanReprocessRunning else s.scanReprocess)
                }
                if (frames > 0 && storedFrames < frames) {
                    Text(
                        text = s.scanReprocessPartial,
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                when (captureState) {
                    CaptureState.IDLE -> {
                        Button(
                            onClick = { renderer.startCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanStart)
                        }
                    }
                    CaptureState.ARMED -> {
                        OutlinedButton(
                            onClick = { renderer.stopCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanCancel)
                        }
                    }
                    CaptureState.CAPTURING -> {
                        Button(
                            onClick = { renderer.pauseCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanPause)
                        }
                        OutlinedButton(
                            onClick = { renderer.stopCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanStop)
                        }
                    }
                    CaptureState.PAUSED -> {
                        Button(
                            onClick = { renderer.resumeCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanResume)
                        }
                        OutlinedButton(
                            onClick = { renderer.stopCapture() },
                            modifier = Modifier.weight(1f),
                        ) {
                            Text(text = s.scanStop)
                        }
                    }
                }
            }
        }

        // Export/reset act on the fused cloud in every capture state.
        OutlinedButton(onClick = {
            renderer.stopCapture()
            renderer.resetScan()
            status = null
        }) {
            Text(text = s.scanReset)
        }
        OutlinedButton(
            onClick = { exportAsync(format = 0, fileName = "camlidar-scan.ply") },
            enabled = !exporting,
        ) {
            Text(text = s.scanExportPly)
        }
        OutlinedButton(
            onClick = { exportAsync(format = 1, fileName = "camlidar-scan.obj") },
            enabled = !exporting,
        ) {
            Text(text = s.scanExportObj)
        }
        OutlinedButton(
            onClick = { exportAsync(format = 2, fileName = "camlidar-scan.stl") },
            enabled = !exporting,
        ) {
            Text(text = s.scanExportStl)
        }
        OutlinedButton(onClick = onBack) {
            Text(text = s.scanBack)
        }
        status?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
    }
}
