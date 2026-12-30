package ru.camlidar.app

import androidx.compose.foundation.isSystemInDarkTheme
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

private val Light = lightColorScheme(
    primary = Color(0xFFC2491F),
    onPrimary = Color.White,
    primaryContainer = Color(0xFFFAECE7),
    onPrimaryContainer = Color(0xFF712B13),
    secondary = Color(0xFF5E5E5E),
    onSecondary = Color.White,
    secondaryContainer = Color(0xFFEFEFEF),
    onSecondaryContainer = Color(0xFF2C2C2C),
    background = Color(0xFFFCFCFB),
    onBackground = Color(0xFF1C1C1C),
    surface = Color(0xFFFCFCFB),
    onSurface = Color(0xFF1C1C1C),
    surfaceVariant = Color(0xFFF1F1EF),
    onSurfaceVariant = Color(0xFF5E5E5E),
    surfaceContainerLowest = Color.White,
    surfaceContainerLow = Color(0xFFF8F8F6),
    surfaceContainer = Color(0xFFF4F4F2),
    surfaceContainerHigh = Color(0xFFF1F1EF),
    surfaceContainerHighest = Color(0xFFEBEBE8),
    outline = Color(0xFFB3B3B3),
    outlineVariant = Color(0xFFDDDDDA),
)

private val Dark = darkColorScheme(
    primary = Color(0xFFF0997B),
    onPrimary = Color(0xFF4A1B0C),
    primaryContainer = Color(0xFF712B13),
    onPrimaryContainer = Color(0xFFFAECE7),
    secondary = Color(0xFFB3B3B3),
    onSecondary = Color(0xFF2C2C2C),
    secondaryContainer = Color(0xFF3A3A3A),
    onSecondaryContainer = Color(0xFFEFEFEF),
    background = Color(0xFF161616),
    onBackground = Color(0xFFEFEFEF),
    surface = Color(0xFF161616),
    onSurface = Color(0xFFEFEFEF),
    surfaceVariant = Color(0xFF2C2C2C),
    onSurfaceVariant = Color(0xFFB3B3B3),
    surfaceContainerLowest = Color(0xFF101010),
    surfaceContainerLow = Color(0xFF1C1C1C),
    surfaceContainer = Color(0xFF212121),
    surfaceContainerHigh = Color(0xFF2A2A2A),
    surfaceContainerHighest = Color(0xFF333333),
    outline = Color(0xFF878787),
    outlineVariant = Color(0xFF444444),
)

/** Seen sectors of the capture ring; also "good distance". */
val SeenGreen = Color(0xFF5DCAA5)

@Composable
fun CamlidarTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = if (isSystemInDarkTheme()) Dark else Light,
        content = content,
    )
}
