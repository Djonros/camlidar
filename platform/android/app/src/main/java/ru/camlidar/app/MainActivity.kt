package ru.camlidar.app

import android.net.Uri
import android.os.Bundle
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.BackHandler
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue

class MainActivity : ComponentActivity() {
    // Bumped after every license change so SettingsScreen re-reads the
    // core state (imports through "Open with" happen outside its recompose).
    private var licenseVersion by mutableIntStateOf(1)

    // "home", "scan", "model" (shows modelId) or "settings".
    private var screen by mutableStateOf("home")
    private var modelId = ""
    private var modelFresh = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        // Re-verify the cached license; a dropped/expired entitlement closes
        // the export gate again (docs/monetization.md).
        LicenseState.restoreAtStartup(this)

        // .license arrives via "Open with" from a mail client.
        intent?.let { handleOpenIntent(it.data) }

        val budgetBytes = CamlidarJni.memoryBudgetBytes(
            totalRamBytes = RamInfo.totalBytes(this),
        )
        setContent {
            CamlidarTheme {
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
        val home = { screen = "home" }
        BackHandler(enabled = screen == "model" || screen == "settings") { home() }
        when (screen) {
            "scan" -> ScanScreen(
                lang = lang,
                onBack = home,
                onModelSaved = { id ->
                    modelId = id
                    modelFresh = true
                    screen = "model"
                },
            )
            "model" -> ModelScreen(
                lang = lang,
                modelId = modelId,
                fresh = modelFresh,
                onBack = home,
            )
            "settings" -> SettingsScreen(
                coreVersion = coreVersion,
                backendName = backendName,
                memoryBudgetBytes = memoryBudgetBytes,
                licenseVersion = licenseVersion,
                lang = lang,
                onLangChange = { lang = it },
                onBack = home,
            )
            else -> HomeScreen(
                lang = lang,
                onNewScan = { screen = "scan" },
                onOpenModel = { id ->
                    modelId = id
                    modelFresh = false
                    screen = "model"
                },
                onSettings = { screen = "settings" },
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
