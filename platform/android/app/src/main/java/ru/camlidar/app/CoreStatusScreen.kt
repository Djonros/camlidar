package ru.camlidar.app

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
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import java.time.Instant
import java.time.ZoneOffset
import java.time.format.DateTimeFormatter

/**
 * Skeleton status screen plus the license section (docs/monetization.md):
 * device code to email the owner, import of the emailed .license file via
 * the system picker (SAF), and the current entitlement state. Capture/scan
 * UI replaces this in the capture increment.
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
    var status by remember { mutableStateOf(licenseStatusText()) }
    var message by remember { mutableStateOf<String?>(null) }

    // Launches "Open with" on the emailed file; any mime type is accepted
    // because mail clients often store .license as application/octet-stream.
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
            message = when (LicenseState.install(context, bytes)) {
                LicenseState.ImportResult.Ok -> "license installed, export unlocked"
                LicenseState.ImportResult.Malformed -> "not a Camlidar license file"
                LicenseState.ImportResult.Rejected ->
                    "license rejected (wrong device, expired, or invalid)"
            }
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
        Text(text = "your device code:", style = MaterialTheme.typography.bodySmall)
        // Selectable so the buyer can copy it into the email.
        var code = remember { DeviceCode.displayCode(context) }
        SelectionContainerBlock(code)
        Button(onClick = {
            picker.launch(arrayOf("*/*"))
        }) {
            Text(text = "Import license file…")
        }
        message?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
    }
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
