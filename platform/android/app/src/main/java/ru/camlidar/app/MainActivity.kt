package ru.camlidar.app

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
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
                    )
                }
            }
        }
    }
}
