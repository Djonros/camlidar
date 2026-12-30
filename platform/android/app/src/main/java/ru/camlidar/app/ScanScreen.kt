package ru.camlidar.app

import android.Manifest
import android.content.pm.PackageManager
import android.opengl.GLSurfaceView
import android.os.Handler
import android.os.Looper
import androidx.activity.ComponentActivity
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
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
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import java.io.File
import java.util.Locale

/**
 * Capture screen: the camera fills the screen, a ring shows which sides of
 * the object have been photographed. Stop builds the model from the photos
 * and opens it; everything else lives behind "Options".
 */
@Composable
fun ScanScreen(
    lang: L10n.Lang,
    onBack: () -> Unit,
    onModelSaved: (String) -> Unit,
) {
    val context = LocalContext.current
    val s = L10n.strings(lang)
    val t = UiText.of(lang)
    val main = remember { Handler(Looper.getMainLooper()) }
    val scope = rememberCoroutineScope()
    val profileChoices = listOf(
        CamlidarCapture.PROFILE_AUTO,
        CamlidarCapture.PROFILE_SMALL,
        CamlidarCapture.PROFILE_MEDIUM,
        CamlidarCapture.PROFILE_LARGE,
    )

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
    var keyframes by remember { mutableStateOf(0L) }
    var tracking by remember { mutableStateOf(false) }
    var rawDepthMode by remember { mutableStateOf(false) }
    var captureState by remember { mutableStateOf(CaptureState.IDLE) }
    var storedFrames by remember { mutableStateOf(0L) }
    var droppedFrames by remember { mutableStateOf(0L) }
    var volumeRadius by remember { mutableStateOf(ArCoreMath.VOLUME_DEFAULT_RADIUS) }
    var volumeDist by remember { mutableStateOf(0.0) }
    var turntable by remember { mutableStateOf(false) }
    var objectMode by remember { mutableStateOf(false) }
    var objectSeeded by remember { mutableStateOf(false) }
    var profileSize by remember { mutableStateOf(CamlidarCapture.PROFILE_AUTO) }
    var lowLight by remember { mutableStateOf(false) }
    var applyingProfile by remember { mutableStateOf(false) }
    var reprocessing by remember { mutableStateOf(false) }
    var profileResolved by remember { mutableStateOf(CamlidarCapture.PROFILE_MEDIUM) }
    var profileMinM by remember { mutableStateOf(0.30) }
    var profileMaxM by remember { mutableStateOf(1.50) }
    var distanceM by remember { mutableStateOf(0.0) }
    var distanceValid by remember { mutableStateOf(false) }
    var photoPercent by remember { mutableStateOf(-1) }
    var showOptions by remember { mutableStateOf(false) }
    var showDraft by remember { mutableStateOf(false) }
    var photoTrack by remember { mutableStateOf(true) }
    var askPartial by remember { mutableStateOf(false) }
    // What to do once the loss of the taken photos is confirmed.
    var askDiscard by remember { mutableStateOf<(() -> Unit)?>(null) }
    var exporting by remember { mutableStateOf(false) }
    var pendingExportFile by remember { mutableStateOf<File?>(null) }
    // Renderer code such as "camera_unavailable@resume retry=2/6".
    var errorCode by remember { mutableStateOf<String?>(null) }

    val coverage = remember { Coverage() }
    var ring by remember { mutableStateOf(CoverageState()) }

    fun applyProfileInfo(info: LongArray?) {
        if (info == null || info.size < 6) {
            return
        }
        profileResolved = info[0].toInt()
        profileMinM = info[1] / 1000.0
        profileMaxM = info[2] / 1000.0
        if (info.size >= 8) {
            profileSize = info[6].toInt()
            lowLight = info[7].toInt() == CamlidarCapture.LIGHTING_LOW
        }
    }

    fun profileLabel(size: Int): String = when (size) {
        CamlidarCapture.PROFILE_SMALL -> s.scanProfileSmall
        CamlidarCapture.PROFILE_LARGE -> s.scanProfileLarge
        CamlidarCapture.PROFILE_MEDIUM -> s.scanProfileMedium
        else -> s.scanProfileAuto
    }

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

    fun exportCmlscanAsync() {
        if (exporting) {
            return
        }
        exporting = true
        status = s.scanExportPreparing
        scope.launch(Dispatchers.IO) {
            val tmp = File(context.cacheDir, "camlidar-scan.cmlscan")
            val rc = CamlidarCapture.scanKeyframeExport(tmp.absolutePath.toByteArray(Charsets.UTF_8))
            scope.launch(Dispatchers.Main) {
                exporting = false
                when (rc) {
                    CamlidarJni.ERR_OK -> {
                        pendingExportFile = tmp
                        saveLauncher.launch("camlidar-scan.cmlscan")
                    }
                    CamlidarJni.ERR_CANCELLED -> status = s.scanKeyframeEmpty
                    else -> status = s.scanExportFailed
                }
            }
        }
    }

    fun leave() {
        CamlidarCapture.scanPhotoCancel()
        onBack()
    }

    val renderer = remember {
        ScanRenderer(
            context = context,
            onStats = { f, p, tr, gate, track, _, rawDepth ->
                frames = f
                points = p
                triangles = tr
                gatePermille = gate
                tracking = track
                if (track && errorCode?.contains('@') == true) {
                    errorCode = null // the camera is back
                }
                rawDepthMode = rawDepth
                keyframes = CamlidarCapture.scanKeyframeTrackStats()?.getOrNull(0) ?: 0L
                storedFrames = CamlidarCapture.scanFramesStored()
                droppedFrames = CamlidarCapture.scanFramesDropped()
            },
            onCaptureState = { state ->
                captureState = state
                if (state == CaptureState.CAPTURING) {
                    status = null
                    errorCode = null
                }
            },
            onError = { code -> errorCode = code },
            onVolumeInfo = { _, radius, distM ->
                volumeRadius = radius
                volumeDist = distM
            },
            onObjectSeed = { seeded -> objectSeeded = seeded },
            onDistance = { measured, _ ->
                distanceM = measured
                distanceValid = measured > 0.0
            },
            onProfileInfo = { info -> applyProfileInfo(info) },
            onCoveragePose = { pose ->
                main.post {
                    coverage.add(pose, distanceM)
                    ring = coverage.state(pose)
                }
            },
        ).also {
            // Always a fresh scan: the core may still hold a saved model or
            // the photos of the previous object.
            it.resetScan()
        }
    }
    fun discardThen(action: () -> Unit) {
        if (keyframes >= PhotoMesher.MIN_KEYFRAMES) askDiscard = action else action()
    }
    BackHandler {
        if (photoPercent < 0) {
            discardThen { leave() }
        }
    }

    LaunchedEffect(renderer) {
        applyProfileInfo(renderer.refreshProfileInfo())
    }
    LaunchedEffect(showDraft) { renderer.setDraftVisible(showDraft) }

    fun applyProfileAsync(size: Int, lightingLow: Boolean) {
        if (applyingProfile || reprocessing || exporting) {
            return
        }
        val effectiveCurrent =
            if (profileSize == CamlidarCapture.PROFILE_AUTO) profileResolved else profileSize
        val rebuild =
            size != CamlidarCapture.PROFILE_AUTO && size != effectiveCurrent
        if (rebuild && frames > 0 && droppedFrames > 0) {
            status = s.scanReprocessPartial
            return
        }
        val previousSize = profileSize
        val previousLowLight = lowLight
        profileSize = size
        lowLight = lightingLow
        applyingProfile = true
        status = s.scanProfileApplying
        scope.launch(Dispatchers.IO) {
            val info = renderer.applyProfile(size, lightingLow, renderer.currentDistanceM(), rebuild)
            scope.launch(Dispatchers.Main) {
                applyingProfile = false
                if (info != null) {
                    applyProfileInfo(info)
                    renderer.invalidatePreview()
                    status = s.scanProfileApplied
                } else {
                    profileSize = previousSize
                    lowLight = previousLowLight
                    status = s.scanProfileFailed
                }
            }
        }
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

    fun restart() {
        renderer.stopCapture()
        renderer.resetScan()
        coverage.reset()
        ring = CoverageState()
        keyframes = 0
        status = null
    }

    val glView = remember {
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(3)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
            renderer.attachGestures(this)
            // Nobody touches the screen while walking around the object.
            keepScreenOn = true
        }
    }

    fun resumeCamera() {
        val state = (context as? ComponentActivity)?.lifecycle?.currentState
        if (state?.isAtLeast(Lifecycle.State.RESUMED) == true) {
            glView.onResume()
            renderer.resumeSession()
        }
    }

    // Stop -> build from photos -> save to the model list -> open the model.
    fun startBuild() {
        if (photoPercent >= 0) {
            return
        }
        renderer.stopCapture()
        glView.onPause()
        renderer.pauseSession()
        photoPercent = 0
        status = null
        scope.launch(Dispatchers.IO) {
            val rc = PhotoMesher.run { percent ->
                scope.launch(Dispatchers.Main) {
                    if (photoPercent >= 0) photoPercent = percent
                }
            }
            val saved = if (rc == CamlidarJni.ERR_OK) {
                ModelStore.saveCurrent(context, lang)
            } else {
                null
            }
            scope.launch(Dispatchers.Main) {
                photoPercent = -1
                if (saved != null) {
                    onModelSaved(saved.id)
                    return@launch
                }
                status = when {
                    rc == CamlidarJni.ERR_OK -> t.saveModelFailed
                    rc == CamlidarJni.ERR_CANCELLED -> s.scanPhotoCancelled
                    rc == PhotoMesher.ERR_NO_MATCH -> s.scanPhotoNoMatch
                    else -> L10n.sub(s.scanPhotoFailed, "$rc")
                }
                resumeCamera()
            }
        }
    }

    fun onStopPressed() {
        renderer.stopCapture()
        when {
            keyframes < PhotoMesher.MIN_KEYFRAMES ->
                status = UiText.fill(t.fewPhotos, keyframes, PhotoMesher.MIN_KEYFRAMES.toInt())
            ring.share < 0.5f -> askPartial = true
            else -> startBuild()
        }
    }

    DisposableEffect(cameraGranted, glView) {
        val activity = context as? ComponentActivity
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    if (photoPercent < 0) {
                        glView.onResume()
                        if (cameraGranted) renderer.resumeSession()
                    }
                }
                Lifecycle.Event.ON_PAUSE -> {
                    glView.onPause()
                    if (cameraGranted) renderer.pauseSession()
                }
                else -> Unit
            }
        }
        activity?.lifecycle?.addObserver(observer)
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
    DisposableEffect(renderer) {
        onDispose {
            glView.onPause() // GL first: no update() on a closed session
            renderer.close()
        }
    }

    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(Color(0xFF14171C)),
    ) {
        if (!cameraGranted) {
            Column(
                modifier = Modifier
                    .align(Alignment.Center)
                    .padding(24.dp),
                horizontalAlignment = Alignment.CenterHorizontally,
                verticalArrangement = Arrangement.spacedBy(12.dp),
            ) {
                Text(text = s.scanCameraNeeded, color = Color.White)
                Button(onClick = { permissionLauncher.launch(Manifest.permission.CAMERA) }) {
                    Text(text = s.scanGrantCamera)
                }
                TextButton(onClick = onBack) { Text(text = t.back, color = Color.White) }
            }
        } else {
            AndroidView(modifier = Modifier.fillMaxSize(), factory = { glView })
        }
        if (photoPercent >= 0) {
            BuildingOverlay(
                t = t,
                cancel = s.scanCancel,
                percent = photoPercent,
                onCancel = { CamlidarCapture.scanPhotoCancel() },
            )
        } else if (cameraGranted) {
            CaptureOverlay(
                t = t,
                ring = ring,
                state = captureState,
                tracking = tracking,
                distanceM = distanceM,
                distanceValid = distanceValid,
                minM = profileMinM,
                maxM = profileMaxM,
                keyframes = keyframes,
                message = errorCode?.let { errorText(it, s, t) } ?: status,
                onBack = { discardThen { leave() } },
                onBuild = { onStopPressed() },
                onStart = { renderer.startCapture() },
                onStop = { onStopPressed() },
                onCancel = { discardThen { restart() } },
                onOptions = { showOptions = true },
            )
        }
        if (showOptions && photoPercent < 0) {
            OptionsPanel(
                s = s,
                t = t,
                onClose = { showOptions = false },
                profileChoices = profileChoices,
                profileLabel = { profileLabel(it) },
                profileSize = profileSize,
                profileResolved = profileResolved,
                lowLight = lowLight,
                applyingProfile = applyingProfile,
                onProfile = { size, low -> applyProfileAsync(size, low) },
                distanceText = distanceLine(s, distanceM, distanceValid, profileMinM, profileMaxM),
                captureState = captureState,
                frames = frames,
                points = points,
                triangles = triangles,
                gatePermille = gatePermille,
                rawDepthMode = rawDepthMode,
                keyframes = keyframes,
                storedFrames = storedFrames,
                droppedFrames = droppedFrames,
                volumeRadius = volumeRadius,
                volumeDist = volumeDist,
                onRecenter = { renderer.requestAutoCenter() },
                onSmaller = { renderer.adjustRadius(0.9) },
                onLarger = { renderer.adjustRadius(1.1) },
                turntable = turntable,
                onTurntable = {
                    turntable = it
                    renderer.setTurntableMode(it)
                },
                objectMode = objectMode,
                objectSeeded = objectSeeded,
                onObjectMode = {
                    objectMode = it
                    renderer.setObjectMode(it)
                },
                reprocessing = reprocessing,
                onReprocess = { reprocessAsync() },
                showDraft = showDraft,
                onShowDraft = { showDraft = it },
                photoTrack = photoTrack,
                onPhotoTrack = {
                    photoTrack = it
                    renderer.setKeyframeTrackEnabled(it, maxQuality = false)
                },
                exporting = exporting,
                onExport = { format, name -> exportAsync(format, name) },
                onExportTrack = { exportCmlscanAsync() },
                onReset = { discardThen { restart() } },
                status = errorCode?.let { errorText(it, s, t) } ?: status,
            )
        }
    }

    askDiscard?.let { action ->
        AlertDialog(
            onDismissRequest = { askDiscard = null },
            text = { Text(text = UiText.fill(t.discardAsk, keyframes)) },
            confirmButton = {
                TextButton(onClick = {
                    askDiscard = null
                    action()
                }) { Text(text = t.delete, color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = {
                TextButton(onClick = { askDiscard = null }) { Text(text = t.cancel) }
            },
        )
    }
    if (askPartial) {
        AlertDialog(
            onDismissRequest = { askPartial = false },
            text = {
                Text(text = UiText.fill(t.partialAsk, (ring.share * 100).toInt()))
            },
            confirmButton = {
                TextButton(onClick = {
                    askPartial = false
                    startBuild()
                }) { Text(text = t.buildNow) }
            },
            dismissButton = {
                TextButton(onClick = { askPartial = false }) { Text(text = t.shootMore) }
            },
        )
    }
}

/** Renderer status codes in words; unknown ones stay readable as they are. */
private fun errorText(code: String, s: L10n.Strings, t: UiText): String = when {
    code == "scan_set_profile_failed" -> s.scanProfileFailed
    code.startsWith("arcore_session_failed") -> code
    code.startsWith("arcore_") -> t.arMissing
    code.startsWith("device_not_compatible") -> t.arUnsupported
    code.startsWith("camera_unavailable") -> t.cameraBusy
    code.startsWith("camera_permission") -> s.scanCameraNeeded
    else -> code
}

private fun distanceLine(
    s: L10n.Strings,
    distanceM: Double,
    valid: Boolean,
    minM: Double,
    maxM: Double,
): String = if (!valid || distanceM <= 0.0) {
    s.scanDistanceUnknown
} else {
    val status = when {
        distanceM < minM -> s.scanDistanceNear
        distanceM > maxM -> s.scanDistanceFar
        else -> s.scanDistanceOk
    }
    L10n.sub4(
        s.scanDistanceLine,
        String.format(Locale.US, "%.2f", distanceM),
        status,
        String.format(Locale.US, "%.2f", minM),
        String.format(Locale.US, "%.2f", maxM),
    )
}

@Composable
private fun CameraLabel(text: String, modifier: Modifier = Modifier, bold: Boolean = false) {
    Surface(
        color = Color(0x99000000),
        contentColor = Color.White,
        shape = RoundedCornerShape(12.dp),
        modifier = modifier,
    ) {
        Text(
            text = text,
            fontSize = 15.sp,
            fontWeight = if (bold) FontWeight.Medium else FontWeight.Normal,
            textAlign = TextAlign.Center,
            modifier = Modifier.padding(horizontal = 14.dp, vertical = 8.dp),
        )
    }
}

@Composable
private fun CaptureOverlay(
    t: UiText,
    ring: CoverageState,
    state: CaptureState,
    tracking: Boolean,
    distanceM: Double,
    distanceValid: Boolean,
    minM: Double,
    maxM: Double,
    keyframes: Long,
    message: String?,
    onBack: () -> Unit,
    onBuild: () -> Unit,
    onStart: () -> Unit,
    onStop: () -> Unit,
    onCancel: () -> Unit,
    onOptions: () -> Unit,
) {
    val capturing = state == CaptureState.CAPTURING
    Column(
        modifier = Modifier
            .fillMaxSize()
            .statusBarsPadding()
            .navigationBarsPadding()
            .padding(12.dp),
        verticalArrangement = Arrangement.SpaceBetween,
    ) {
        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            val heading = when {
                capturing && !tracking -> t.hintLost
                capturing -> t.hintWalk
                state == CaptureState.ARMED -> t.hintAim
                else -> t.hintStart
            }
            CameraLabel(heading, bold = true)
            if (capturing && distanceValid && distanceM > 0.0) {
                val template = when {
                    distanceM < minM -> t.distNear
                    distanceM > maxM -> t.distFar
                    else -> t.distOk
                }
                CameraLabel(UiText.fill(template, String.format(Locale.US, "%.2f", distanceM)))
            }
            if (message != null) {
                CameraLabel(message)
            }
        }

        Column(
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(10.dp),
            modifier = Modifier.fillMaxWidth(),
        ) {
            if (capturing) {
                CoverageRing(ring)
                val direction = ring.direction()
                Text(
                    text = when {
                        ring.share >= 0.999f -> t.circleDone
                        direction > 0 -> "→ ${t.goRight}"
                        else -> "← ${t.goLeft}"
                    },
                    color = Color.White,
                    fontSize = 16.sp,
                    fontWeight = FontWeight.Medium,
                )
                Text(
                    text = UiText.fill(t.photos, keyframes),
                    color = Color(0xFFD1D1D1),
                    fontSize = 13.sp,
                )
            }
            val busy = state != CaptureState.IDLE
            if (!busy && keyframes >= PhotoMesher.MIN_KEYFRAMES) {
                OutlinedButton(
                    onClick = onBuild,
                    colors = ButtonDefaults.outlinedButtonColors(
                        containerColor = Color(0x66000000),
                        contentColor = Color.White,
                    ),
                ) {
                    Text(text = t.buildNow)
                }
            }
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceEvenly,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                RoundIcon(Icons.Filled.Close, t.cancel, if (busy) onCancel else onBack)
                Button(
                    onClick = if (busy) onStop else onStart,
                    shape = RoundedCornerShape(32.dp),
                    colors = if (busy) {
                        ButtonDefaults.buttonColors(
                            containerColor = Color.White,
                            contentColor = Color(0xFFC2491F),
                        )
                    } else {
                        ButtonDefaults.buttonColors()
                    },
                    modifier = Modifier.height(64.dp),
                ) {
                    Text(text = if (busy) t.stop else t.start, fontSize = 17.sp)
                }
                RoundIcon(Icons.Filled.Settings, t.options, onOptions)
            }
        }
    }
}

@Composable
private fun RoundIcon(
    icon: androidx.compose.ui.graphics.vector.ImageVector,
    label: String,
    onClick: () -> Unit,
) {
    IconButton(
        onClick = onClick,
        modifier = Modifier
            .size(52.dp)
            .background(Color(0x66000000), CircleShape),
    ) {
        Icon(icon, contentDescription = label, tint = Color.White)
    }
}

/**
 * Top view of the object with the user at the bottom: walking to the right
 * turns the ring clockwise, seen sides are green.
 */
@Composable
private fun CoverageRing(ring: CoverageState) {
    val step = 360f / ring.sectors.size
    Canvas(
        modifier = Modifier
            .size(132.dp)
            .background(Color(0x66000000), CircleShape)
            .padding(8.dp),
    ) {
        val stroke = 10.dp.toPx()
        val side = size.minDimension - stroke
        val topLeft = Offset(stroke / 2f, stroke / 2f)
        val arc = Size(side, side)
        for ((i, seen) in ring.sectors.withIndex()) {
            // Sector end, counter-clockwise from the bottom of the circle.
            val from = 90f - ((i + 1) * step - ring.cameraDeg)
            drawArc(
                color = if (seen) SeenGreen else Color(0x55FFFFFF),
                startAngle = from + 1f,
                sweepAngle = step - 2f,
                useCenter = false,
                topLeft = topLeft,
                size = arc,
                style = Stroke(stroke),
            )
        }
        drawCircle(Color.White, stroke * 0.8f, Offset(center.x, size.height - stroke / 2f))
        val box = side * 0.3f
        drawRoundRect(
            color = Color(0xFFD85A30),
            topLeft = Offset(center.x - box / 2f, center.y - box / 2f),
            size = Size(box, box),
            cornerRadius = CornerRadius(4.dp.toPx()),
        )
    }
}

@Composable
private fun BuildingOverlay(t: UiText, cancel: String, percent: Int, onCancel: () -> Unit) {
    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(Color(0xFF161616)),
        contentAlignment = Alignment.Center,
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(32.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(16.dp),
        ) {
            Text(text = t.building, color = Color.White, style = MaterialTheme.typography.headlineSmall)
            LinearProgressIndicator(
                progress = { percent / 100f },
                modifier = Modifier.fillMaxWidth(),
            )
            Text(text = "$percent%", color = Color.White)
            Text(
                text = t.buildingHint,
                color = Color(0xFFB3B3B3),
                textAlign = TextAlign.Center,
            )
            TextButton(onClick = onCancel) { Text(text = cancel, color = Color.White) }
        }
    }
}

/** Everything that used to clutter the capture screen, behind one button. */
@Composable
private fun OptionsPanel(
    s: L10n.Strings,
    t: UiText,
    onClose: () -> Unit,
    profileChoices: List<Int>,
    profileLabel: (Int) -> String,
    profileSize: Int,
    profileResolved: Int,
    lowLight: Boolean,
    applyingProfile: Boolean,
    onProfile: (Int, Boolean) -> Unit,
    distanceText: String,
    captureState: CaptureState,
    frames: Long,
    points: Long,
    triangles: Long,
    gatePermille: Long,
    rawDepthMode: Boolean,
    keyframes: Long,
    storedFrames: Long,
    droppedFrames: Long,
    volumeRadius: Double,
    volumeDist: Double,
    onRecenter: () -> Unit,
    onSmaller: () -> Unit,
    onLarger: () -> Unit,
    turntable: Boolean,
    onTurntable: (Boolean) -> Unit,
    objectMode: Boolean,
    objectSeeded: Boolean,
    onObjectMode: (Boolean) -> Unit,
    reprocessing: Boolean,
    onReprocess: () -> Unit,
    showDraft: Boolean,
    onShowDraft: (Boolean) -> Unit,
    photoTrack: Boolean,
    onPhotoTrack: (Boolean) -> Unit,
    exporting: Boolean,
    onExport: (Int, String) -> Unit,
    onExportTrack: () -> Unit,
    onReset: () -> Unit,
    status: String?,
) {
    Dialog(
        onDismissRequest = onClose,
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(
            shape = RoundedCornerShape(20.dp),
            modifier = Modifier
                .fillMaxWidth()
                .padding(16.dp),
        ) {
            Column(
                modifier = Modifier
                    .verticalScroll(rememberScrollState())
                    .statusBarsPadding()
                    .padding(20.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(
                        text = t.options,
                        style = MaterialTheme.typography.titleLarge,
                        modifier = Modifier.weight(1f),
                    )
                    IconButton(onClick = onClose) {
                        Icon(Icons.Filled.Close, contentDescription = t.close)
                    }
                }
                Text(text = s.scanProfileTitle, style = MaterialTheme.typography.titleSmall)
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    for (size in profileChoices) {
                        if (profileSize == size) {
                            Button(onClick = { onProfile(size, lowLight) }, enabled = !applyingProfile) {
                                Text(text = profileLabel(size), style = MaterialTheme.typography.labelSmall)
                            }
                        } else {
                            OutlinedButton(onClick = { onProfile(size, lowLight) }, enabled = !applyingProfile) {
                                Text(text = profileLabel(size), style = MaterialTheme.typography.labelSmall)
                            }
                        }
                    }
                }
                if (profileSize == CamlidarCapture.PROFILE_AUTO) {
                    Text(
                        text = L10n.sub(s.scanProfileResolvedAuto, profileLabel(profileResolved)),
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
                SwitchRow(
                    s.scanLightingLow, s.scanLightingHint, lowLight,
                    enabled = !applyingProfile,
                ) { onProfile(profileSize, it) }
                Text(text = distanceText, style = MaterialTheme.typography.bodySmall)
                if (captureState != CaptureState.IDLE) {
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        OutlinedButton(onClick = onRecenter, modifier = Modifier.weight(1f)) {
                            Text(text = s.scanVolumeRecenter)
                        }
                        OutlinedButton(onClick = onSmaller) { Text(text = s.scanVolumeSmaller) }
                        OutlinedButton(onClick = onLarger) { Text(text = s.scanVolumeLarger) }
                    }
                    Text(
                        text = L10n.sub2(
                            s.scanVolumeInfo,
                            String.format(Locale.US, "%.2f", volumeRadius),
                            String.format(Locale.US, "%.2f", volumeDist),
                        ),
                        style = MaterialTheme.typography.bodySmall,
                    )
                    SwitchRow(s.scanTurntable, s.scanTurntableHint, turntable, onChange = onTurntable)
                    SwitchRow(
                        s.scanObjectMode,
                        if (objectMode && objectSeeded) s.scanObjectSeeded else s.scanObjectModeHint,
                        objectMode,
                        onChange = onObjectMode,
                    )
                    val canReprocess =
                        frames > 0 && storedFrames >= frames && droppedFrames == 0L && !reprocessing && !exporting
                    OutlinedButton(onClick = onReprocess, enabled = canReprocess) {
                        Text(text = if (reprocessing) s.scanReprocessRunning else s.scanReprocess)
                    }
                }
                SwitchRow(t.showMesh, null, showDraft, onChange = onShowDraft)
                SwitchRow(L10n.sub(s.scanKeyframeTrack, "$keyframes"), null, photoTrack, onChange = onPhotoTrack)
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
                            String.format(Locale.US, "%.1f", gatePermille / 10.0),
                        ),
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
                Text(text = t.draftModel, style = MaterialTheme.typography.titleSmall)
                OutlinedButton(onClick = { onExport(0, "camlidar-scan.ply") }, enabled = !exporting) {
                    Text(text = s.scanExportPly)
                }
                OutlinedButton(onClick = { onExport(1, "camlidar-scan.obj") }, enabled = !exporting) {
                    Text(text = s.scanExportObj)
                }
                OutlinedButton(onClick = { onExport(2, "camlidar-scan.stl") }, enabled = !exporting) {
                    Text(text = s.scanExportStl)
                }
                OutlinedButton(onClick = onExportTrack, enabled = !exporting && keyframes >= 2) {
                    Text(text = s.scanExportCmlscan)
                }
                OutlinedButton(onClick = onReset) { Text(text = s.scanReset) }
                status?.let { Text(text = it, style = MaterialTheme.typography.bodySmall) }
            }
        }
    }
}

@Composable
private fun SwitchRow(
    title: String,
    hint: String?,
    checked: Boolean,
    enabled: Boolean = true,
    onChange: (Boolean) -> Unit,
) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Switch(checked = checked, onCheckedChange = onChange, enabled = enabled)
        Column(modifier = Modifier.weight(1f)) {
            Text(text = title, style = MaterialTheme.typography.bodyMedium)
            if (hint != null) Text(text = hint, style = MaterialTheme.typography.bodySmall)
        }
    }
}
