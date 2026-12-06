package ru.camlidar.app

import android.content.Context
import android.content.Intent
import android.net.Uri
import androidx.core.content.FileProvider
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import org.json.JSONObject

/**
 * In-app updates for the direct-distribution APK (docs/release-android.md):
 * GitHub Releases API -> latest release -> arm64 APK asset. The downloader
 * writes to app-external cache; the install handoff goes through
 * ACTION_VIEW + FileProvider so Android's package installer UI takes over
 * (same signing key upgrades in place, no uninstall).
 */
object Updater {
    const val RELEASES_API = "https://api.github.com/repos/Djonros/camlidar/releases/latest"
    const val RELEASES_PAGE = "https://github.com/Djonros/camlidar/releases/latest"

    /** What the UI needs to offer an update. */
    data class UpdateInfo(
        val latestTag: String,
        val assetName: String,
        val downloadUrl: String,
    )

    /**
     * Latest release info, or null on any network/parse problem - update
     * checks must stay silent when offline (docs/release-android.md).
     */
    fun latestRelease(): UpdateInfo? {
        return try {
            val connection = URL(RELEASES_API).openConnection() as HttpURLConnection
            connection.connectTimeout = 8000
            connection.readTimeout = 8000
            connection.setRequestProperty("Accept", "application/vnd.github+json")
            try {
                if (connection.responseCode != 200) {
                    return null
                }
                val body =
                    connection.inputStream.bufferedReader().use { it.readText() }
                parseLatest(body)
            } finally {
                connection.disconnect()
            }
        } catch (e: Exception) {
            null
        }
    }

    /** Pulls tag + the arm64 APK asset out of a releases/latest JSON body. */
    fun parseLatest(body: String): UpdateInfo? {
        return try {
            val json = JSONObject(body)
            if (json.optBoolean("draft", false) || json.optBoolean("prerelease", false)) {
                return null
            }
            val tag = json.optString("tag_name", "")
            if (tag.isEmpty()) {
                return null
            }
            val assets = json.optJSONArray("assets") ?: return null
            for (i in 0 until assets.length()) {
                val asset = assets.optJSONObject(i) ?: continue
                val name = asset.optString("name", "")
                val url = asset.optString("browser_download_url", "")
                if (name.matches(Regex("camlidar-.*-arm64\\.apk")) && url.isNotEmpty()) {
                    return UpdateInfo(latestTag = tag, assetName = name, downloadUrl = url)
                }
            }
            null
        } catch (e: Exception) {
            null
        }
    }

    /** Blocking download to cache/updates; call from a background thread. */
    fun download(update: UpdateInfo, target: File): Boolean {
        return try {
            target.parentFile?.mkdirs()
            val connection = URL(update.downloadUrl).openConnection() as HttpURLConnection
            connection.connectTimeout = 8000
            connection.readTimeout = 30000
            try {
                if (connection.responseCode != 200) {
                    return false
                }
                connection.inputStream.use { input ->
                    target.outputStream().use { output ->
                        input.copyTo(output, bufferSize = 64 * 1024)
                    }
                }
            } finally {
                connection.disconnect()
            }
            target.length() > 0L
        } catch (e: Exception) {
            target.delete()
            false
        }
    }

    /**
     * Hands the downloaded APK to the system installer. UPDATE_PACKAGE not
     * needed: same-key install replaces the app in place.
     */
    fun installPrompt(context: Context, apk: File) {
        val uri: Uri = FileProvider.getUriForFile(
            context, context.packageName + ".fileprovider", apk,
        )
        val intent =
            Intent(Intent.ACTION_VIEW).apply {
                setDataAndType(uri, "application/vnd.android.package-archive")
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            }
        context.startActivity(intent)
    }
}
