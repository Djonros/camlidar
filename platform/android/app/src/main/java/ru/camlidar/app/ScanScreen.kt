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
import androidx.compose.foundation.layout.weight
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
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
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
    var tracking by remember { mutableStateOf(false) }
    var captureState by remember { mutableStateOf(CaptureState.IDLE) }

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
    // then copy to the user-chosen SAF destination.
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

    val renderer = remember {
        ScanRenderer(
            context = context,
            onStats = { f, p, t, tr, _ ->
                frames = f
                points = p
                triangles = t
                tracking = tr
            },
            onCaptureState = { state ->
                captureState = state
                if (state == CaptureState.CAPTURING) status = null
            },
            onError = { code -> status = code },
        )
    }

    // GLSurfaceView requires onPause/onResume from the Activity lifecycle:
    // without them the GL thread keeps calling session.update() against a
    // paused ARCore session (and the camera stays open in background).
    val glView = remember {
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(2)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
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
                text = L10n.sub3(s.scanStatsLine, "$frames", "$points", "$triangles"),
                style = MaterialTheme.typography.bodySmall,
            )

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
        OutlinedButton(onClick = {
            val tmp = File(context.cacheDir, "camlidar-scan.ply")
            val rc = CamlidarCapture.scanExport(tmp.absolutePath.toByteArray(Charsets.UTF_8), 0)
            when (rc) {
                CamlidarJni.ERR_OK -> {
                    pendingExportFile = tmp
                    saveLauncher.launch("camlidar-scan.ply")
                }
                CamlidarJni.ERR_LICENSE_REQUIRED -> status = s.scanExportNeedsLicense
                else -> status = s.scanExportFailed
            }
        }) {
            Text(text = s.scanExportPly)
        }
        OutlinedButton(onClick = {
            val tmp = File(context.cacheDir, "camlidar-scan.obj")
            val rc = CamlidarCapture.scanExport(tmp.absolutePath.toByteArray(Charsets.UTF_8), 1)
            when (rc) {
                CamlidarJni.ERR_OK -> {
                    pendingExportFile = tmp
                    saveLauncher.launch("camlidar-scan.obj")
                }
                CamlidarJni.ERR_LICENSE_REQUIRED -> status = s.scanExportNeedsLicense
                else -> status = s.scanExportFailed
            }
        }) {
            Text(text = s.scanExportObj)
        }
        OutlinedButton(onClick = onBack) {
            Text(text = s.scanBack)
        }
        status?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
    }
}
