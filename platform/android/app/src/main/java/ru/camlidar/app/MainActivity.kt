package ru.camlidar.app

import android.net.Uri
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface

class MainActivity : ComponentActivity() {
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
                    CoreStatusScreen(
                        coreVersion = CamlidarJni.coreVersion(),
                        backendName = CamlidarJni.backendName(),
                        memoryBudgetBytes = budgetBytes,
                        licenseVersion = 1,
                    )
                }
            }
        }
    }

    override fun onNewIntent(intent: android.content.Intent?) {
        super.onNewIntent(intent)
        setIntent(intent)
        intent?.let { handleOpenIntent(it.data) }
    }

    private fun handleOpenIntent(data: Uri?) {
        if (data == null) {
            return
        }
        val bytes = runCatching {
            contentResolver.openInputStream(data)?.use { it.readBytes() }
        }.getOrNull() ?: return
        LicenseState.install(this, bytes)
    }
}
