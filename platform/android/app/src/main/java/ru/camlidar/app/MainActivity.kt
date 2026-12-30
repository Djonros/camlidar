package ru.camlidar.app

import android.net.Uri
import android.os.Bundle
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue

class MainActivity : ComponentActivity() {
    // Bumped after every license change so CoreStatusScreen re-reads the
    // core state (imports through "Open with" happen outside its recompose).
    private var licenseVersion by mutableIntStateOf(1)

    // Two-screen shell: Scan (capture increment) and the status/license hub.
    private var screen by mutableStateOf("status")
    private var viewerFromScan = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        // Re-verify the cached license; a dropped/expired entitlement closes
        // the export gate again (docs/monetization.md).
        LicenseState.restoreAtStartup(this)

        // .license arrives via "Open with" from a mail client.
        intent?.let { handleOpenIntent(it.data) }

        val budgetBytes = CamlidarJni.memoryBudgetBytes(
            totalRamBytes = RamInfo.totalBytes(this),
        )
        setContent {
            MaterialTheme {
                Surface {
                    AppScreen(
                        licenseVersion = licenseVersion,
                        coreVersion = CamlidarJni.coreVersion(),
                        backendName = CamlidarJni.backendName(),
                        memoryBudgetBytes = budgetBytes,
                    )
                }
            }
        }
    }

    @Composable
    private fun AppScreen(
        licenseVersion: Int,
        coreVersion: String,
        backendName: String,
        memoryBudgetBytes: Long,
    ) {
        val activity = this
        var lang by androidx.compose.runtime.remember {
            androidx.compose.runtime.mutableStateOf(L10n.load(activity))
        }
        when (screen) {
            "scan" -> ScanScreen(
                lang = lang,
                onBack = { screen = "status" },
                onOpenViewer = {
                    viewerFromScan = true
                    screen = "viewer"
                },
            )
            "viewer" -> MeshViewerScreen(
                lang = lang,
                onBack = {
                    screen = if (viewerFromScan) "scan" else "status"
                    viewerFromScan = false
                },
            )
            else -> CoreStatusScreen(
                coreVersion = coreVersion,
                backendName = backendName,
                memoryBudgetBytes = memoryBudgetBytes,
                licenseVersion = licenseVersion,
                lang = lang,
                onLangChange = { lang = it },
                onOpenScan = { screen = "scan" },
                onOpenViewer = { screen = "viewer" },
            )
        }
    }

    override fun onNewIntent(intent: android.content.Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        handleOpenIntent(intent.data)
    }

    private fun handleOpenIntent(data: Uri?) {
        if (data == null) {
            return
        }
        val bytes = runCatching {
            contentResolver.openInputStream(data)?.use { it.readBytes() }
        }.getOrNull() ?: return
        val result = LicenseState.install(this, bytes)
        Toast.makeText(this, LicenseState.resultMessage(this, result), Toast.LENGTH_LONG).show()
        licenseVersion++
    }
}
