package ru.camlidar.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp

/**
 * Skeleton status screen: shows the core is alive on this device.
 * Capture/scan UI replaces this in the capture increment.
 */
@Composable
fun CoreStatusScreen(
    coreVersion: String,
    backendName: String,
    memoryBudgetBytes: Long,
) {
    Column(
        modifier = Modifier
            .fillMaxSize()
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
    }
}
