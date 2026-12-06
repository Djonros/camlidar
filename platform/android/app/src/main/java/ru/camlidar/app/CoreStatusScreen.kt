package ru.camlidar.app

import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.net.Uri
import android.os.Build
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import java.io.File
import java.time.Instant
import java.time.ZoneOffset
import java.time.format.DateTimeFormatter
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * Skeleton status screen plus the license section (docs/monetization.md):
 * a guided three-step flow - copy the device code, email it to the owner
 * (mailto with prefilled subject and body), import the emailed .license via
 * the system picker (SAF) or "Open with". Capture/scan UI replaces this in
 * the capture increment.
 */

private val ISO_UTC: DateTimeFormatter =
    DateTimeFormatter.ofPattern("yyyy-MM-dd").withZone(ZoneOffset.UTC)

@Composable
fun CoreStatusScreen(
    coreVersion: String,
    backendName: String,
    memoryBudgetBytes: Long,
    licenseVersion: Int,
) {
    val context = LocalContext.current
    val deviceCode = remember { DeviceCode.displayCode(context) }
    // Keyed on licenseVersion: MainActivity bumps it after an import through
    // "Open with", so the status line re-reads the core state.
    var status by remember(licenseVersion) { mutableStateOf(licenseStatusText()) }
    var message by remember { mutableStateOf<String?>(null) }
    val scope = rememberCoroutineScope()
    var updateState by remember {
        mutableStateOf<String?>(null)
    }

    // Launches "Open with"-style picking; any mime type is accepted because
    // mail clients often store .license as application/octet-stream.
    val picker =
        rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
            if (uri == null) {
                return@rememberLauncherForActivityResult
            }
            val bytes = runCatching {
                context.contentResolver.openInputStream(uri)?.use { it.readBytes() }
            }.getOrNull()
            if (bytes == null) {
                message = "cannot read file"
                return@rememberLauncherForActivityResult
            }
            message = LicenseState.resultMessage(LicenseState.install(context, bytes))
            status = licenseStatusText()
        }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(24.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp, Alignment.CenterVertically),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text(text = "Camlidar", style = MaterialTheme.typography.headlineMedium)
        Text(text = "core $coreVersion", style = MaterialTheme.typography.bodyMedium)
        Text(text = "backend: $backendName", style = MaterialTheme.typography.bodyMedium)
        Text(
            text = "memory budget: ${memoryBudgetBytes / (1024L * 1024L)} MiB",
            style = MaterialTheme.typography.bodyMedium,
        )

        Text(
            text = "License",
            style = MaterialTheme.typography.titleMedium,
            modifier = Modifier.padding(top = 16.dp),
        )
        Text(text = status, style = MaterialTheme.typography.bodyMedium)

        Text(
            text = "How to activate:",
            style = MaterialTheme.typography.titleSmall,
            modifier = Modifier.padding(top = 8.dp),
        )
        Text(text = "1. Copy your device code.", style = MaterialTheme.typography.bodyMedium)
        Text(
            text = "2. Email it to us - the button below opens a ready email.",
            style = MaterialTheme.typography.bodyMedium,
        )
        Text(
            text = "3. Open the received .license file here.",
            style = MaterialTheme.typography.bodyMedium,
        )

        // Selectable so the buyer can also copy it manually.
        SelectionContainerBlock(deviceCode)

        Button(onClick = {
            val clipboard =
                context.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            clipboard.setPrimaryClip(ClipData.newPlainText("Camlidar device code", deviceCode))
            message = "device code copied"
        }) {
            Text(text = "Copy device code")
        }
        Button(onClick = {
            val body = LicenseInvite.body(
                deviceCode = deviceCode,
                deviceDescription = "${Build.MANUFACTURER} ${Build.MODEL}",
            )
            val intent =
                Intent(Intent.ACTION_SENDTO, Uri.parse("mailto:${LicenseInvite.OWNER_EMAIL}")).apply {
                    putExtra(Intent.EXTRA_SUBJECT, LicenseInvite.SUBJECT)
                    putExtra(Intent.EXTRA_TEXT, body)
                }
            // Package visibility for SENDTO/mailto is declared in the
            // manifest; without it resolveActivity is always null on 30+.
            val hasMailApp = intent.resolveActivity(context.packageManager) != null
            message = if (hasMailApp) {
                context.startActivity(intent)
                null
            } else {
                "no email app found - email the code to ${LicenseInvite.OWNER_EMAIL}"
            }
        }) {
            Text(text = "Email the code to us…")
        }
        Button(onClick = {
            picker.launch(arrayOf("*/*"))
        }) {
            Text(text = "Import license file…")
        }
        OutlinedButton(onClick = {
            updateState = "checking for updates…"
            scope.launch {
                updateState = checkAndOfferUpdate(context, coreVersion)
            }
        }) {
            Text(text = "Check for updates")
        }
        updateState?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
        message?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
    }
}

/**
 * One update cycle: query GitHub for the latest release, download the arm64
 * APK when it differs from this build, hand it to the system installer.
 * Returns the user-facing outcome text.
 */
private suspend fun checkAndOfferUpdate(context: Context, currentVersion: String): String =
    withContext(Dispatchers.IO) {
        val update = Updater.latestRelease()
            ?: return@withContext "update check failed (no network?)"
        if (update.latestTag.removePrefix("v") == currentVersion) {
            return@withContext "you are on the latest version ($currentVersion)"
        }
        val apk = File(File(context.cacheDir, "updates"), update.assetName)
        if (!Updater.download(update, apk)) {
            return@withContext "download failed - try again or get the APK from GitHub"
        }
        Updater.installPrompt(context, apk)
        "installing ${update.latestTag} - confirm in the installer"
    }

@Composable
private fun SelectionContainerBlock(code: String) {
    androidx.compose.foundation.text.selection.SelectionContainer {
        Text(
            text = code,
            style = MaterialTheme.typography.bodyLarge,
            fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
        )
    }
}

private fun licenseStatusText(): String {
    if (!LicenseState.hasLicense()) {
        return "no license - export locked"
    }
    val info = LicenseState.info()
    val product = when (info[1]) {
        0L -> "one-time"
        1L -> "subscription"
        else -> "unknown"
    }
    val expiry = if (info[3] == 0L) {
        "no expiry"
    } else {
        "until ${ISO_UTC.format(Instant.ofEpochSecond(info[3]))}"
    }
    return "licensed: $product, $expiry"
}
