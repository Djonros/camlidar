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
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.ArrowBack
import androidx.compose.material3.Button
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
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
import ru.camlidar.app.L10n.sub
import ru.camlidar.app.L10n.sub2

/**
 * Settings: license (docs/monetization.md; copy the device code, email it,
 * import the .license through the system picker or "Open with"), updates,
 * language and version details.
 */

private val ISO_UTC: DateTimeFormatter =
    DateTimeFormatter.ofPattern("yyyy-MM-dd").withZone(ZoneOffset.UTC)

@Composable
fun SettingsScreen(
    coreVersion: String,
    backendName: String,
    memoryBudgetBytes: Long,
    licenseVersion: Int,
    lang: L10n.Lang,
    onLangChange: (L10n.Lang) -> Unit,
    onBack: () -> Unit,
) {
    val context = LocalContext.current
    // App-wide language choice (RU/EN), persisted in app-private prefs;
    // owned by MainActivity so the choice survives screen switches.
    val s = L10n.strings(lang)
    val t = UiText.of(lang)
    val deviceCode = remember { DeviceCode.displayCode(context) }
    // Keyed on licenseVersion: MainActivity bumps it after an import through
    // "Open with", so the status line re-reads the core state.
    var status by remember(licenseVersion, lang) { mutableStateOf(licenseStatusText(lang)) }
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
                message = s.cannotReadFile
                return@rememberLauncherForActivityResult
            }
            message = LicenseState.resultMessage(context, LicenseState.install(context, bytes))
            status = licenseStatusText(lang)
        }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .safeDrawingPadding()
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 20.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            IconButton(onClick = onBack) {
                Icon(Icons.Filled.ArrowBack, contentDescription = t.back)
            }
            Text(text = t.settings, style = MaterialTheme.typography.titleLarge)
        }

        Text(
            text = s.licenseTitle,
            style = MaterialTheme.typography.titleMedium,
            modifier = Modifier.padding(top = 16.dp),
        )
        Text(text = status, style = MaterialTheme.typography.bodyMedium)

        OutlinedButton(onClick = { openPage(context, LicenseInvite.PRICES_URL) }) {
            Text(text = t.prices)
        }

        Text(
            text = s.howToActivate,
            style = MaterialTheme.typography.titleSmall,
            modifier = Modifier.padding(top = 8.dp),
        )
        Text(text = s.step1CopyCode, style = MaterialTheme.typography.bodyMedium)
        Text(
            text = s.step2Email,
            style = MaterialTheme.typography.bodyMedium,
        )
        Text(
            text = s.step3Import,
            style = MaterialTheme.typography.bodyMedium,
        )

        // Selectable so the buyer can also copy it manually.
        SelectionContainerBlock(deviceCode)

        Button(onClick = {
            val clipboard =
                context.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            clipboard.setPrimaryClip(ClipData.newPlainText("Camlidar device code", deviceCode))
            message = s.deviceCodeCopied
        }) {
            Text(text = s.copyDeviceCode)
        }
        Button(onClick = {
            val body = LicenseInvite.body(
                lang = lang,
                deviceCode = deviceCode,
                deviceDescription = "${Build.MANUFACTURER} ${Build.MODEL}",
            )
            val intent =
                Intent(Intent.ACTION_SENDTO, Uri.parse("mailto:${LicenseInvite.OWNER_EMAIL}")).apply {
                    putExtra(Intent.EXTRA_SUBJECT, LicenseInvite.subject(lang))
                    putExtra(Intent.EXTRA_TEXT, body)
                }
            // Package visibility for SENDTO/mailto is declared in the
            // manifest; without it resolveActivity is always null on 30+.
            val hasMailApp = intent.resolveActivity(context.packageManager) != null
            message = if (hasMailApp) {
                context.startActivity(intent)
                null
            } else {
                sub(s.noEmailApp, LicenseInvite.OWNER_EMAIL)
            }
        }) {
            Text(text = s.emailTheCode)
        }
        Button(onClick = {
            picker.launch(arrayOf("*/*"))
        }) {
            Text(text = s.importLicenseFile)
        }
        OutlinedButton(onClick = {
            updateState = s.checkingForUpdates
            scope.launch {
                updateState = checkAndOfferUpdate(context, coreVersion, s)
            }
        }) {
            Text(text = s.checkForUpdates)
        }
        updateState?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }
        message?.let {
            Text(text = it, style = MaterialTheme.typography.bodySmall)
        }

        // Language toggle (RU/EN): switching recomposes every L10n string
        // in place; the choice persists via L10n.save (L10n.kt).
        Text(
            text = s.languageLabel,
            style = MaterialTheme.typography.titleSmall,
            modifier = Modifier.padding(top = 16.dp),
        )
        androidx.compose.foundation.layout.Row(
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            androidx.compose.material3.FilterChip(
                selected = lang == L10n.Lang.EN,
                onClick = {
                    onLangChange(L10n.Lang.EN)
                    L10n.save(context, L10n.Lang.EN)
                    status = licenseStatusText(lang)
                },
                label = { Text("English") },
            )
            androidx.compose.material3.FilterChip(
                selected = lang == L10n.Lang.RU,
                onClick = {
                    onLangChange(L10n.Lang.RU)
                    L10n.save(context, L10n.Lang.RU)
                    status = licenseStatusText(lang)
                },
                label = { Text("Русский") },
            )
        }
        Text(
            text = t.about,
            style = MaterialTheme.typography.titleMedium,
            modifier = Modifier.padding(top = 16.dp),
        )
        Text(
            text = UiText.fill(t.version, coreVersion) + ", " +
                sub(s.backendLabel, backendName) + ", " +
                sub(s.memoryLabel, "${memoryBudgetBytes / (1024L * 1024L)}"),
            style = MaterialTheme.typography.bodySmall,
        )
        OutlinedButton(
            onClick = { openPage(context, LicenseInvite.PRIVACY_URL) },
            modifier = Modifier.padding(bottom = 24.dp),
        ) {
            Text(text = t.privacy)
        }
    }
}

/** Opens a site page; a phone without a browser simply stays here. */
private fun openPage(context: Context, url: String) {
    runCatching { context.startActivity(Intent(Intent.ACTION_VIEW, Uri.parse(url))) }
}

/**
 * One update cycle: query GitHub for the latest release, download the arm64
 * APK when it differs from this build, hand it to the system installer.
 * Returns the user-facing outcome text (L10n strings passed in).
 */
private suspend fun checkAndOfferUpdate(
    context: Context,
    currentVersion: String,
    s: L10n.Strings,
): String =
    withContext(Dispatchers.IO) {
        val update = Updater.latestRelease()
            ?: return@withContext s.updateCheckFailed
        if (update.latestTag.removePrefix("v") == currentVersion) {
            return@withContext sub(s.latestVersion, currentVersion)
        }
        val apk = File(File(context.cacheDir, "updates"), update.assetName)
        if (!Updater.download(update, apk)) {
            return@withContext s.downloadFailed
        }
        Updater.installPrompt(context, apk)
        sub(s.installingUpdate, update.latestTag)
    }

@Composable
private fun SelectionContainerBlock(code: String) {
    androidx.compose.foundation.text.selection.SelectionContainer {
        Text(
            text = code,
            // 35 monospace chars per line: bodyLarge wraps the device code
            // onto two lines on narrow screens, bodyMedium fits one line.
            style = MaterialTheme.typography.bodyMedium,
            fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
        )
    }
}

private fun licenseStatusText(lang: L10n.Lang): String {
    val s = L10n.strings(lang)
    if (!LicenseState.hasLicense()) {
        return s.noLicense
    }
    val info = LicenseState.info()
    val product = when (info[1]) {
        0L -> s.productOneTime
        1L -> s.productSubscription
        else -> s.productUnknown
    }
    val expiry = if (info[3] == 0L) {
        s.noExpiry
    } else {
        sub(s.untilExpiry, ISO_UTC.format(Instant.ofEpochSecond(info[3])))
    }
    return sub2(s.licensedLine, product, expiry)
}
