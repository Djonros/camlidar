package ru.camlidar.app

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import org.json.JSONObject

/**
 * The app's model list. One directory per model in app-private storage:
 * model.cmodel (core ModelFile), meta.json, thumb.png. All calls do file or
 * mesh work: keep them off the main thread.
 */
object ModelStore {
    data class Entry(
        val id: String,
        val name: String,
        val createdMs: Long,
        /** Millimetres: x, height, z. */
        val sizeMm: List<Long>,
    )

    private const val MODEL = "model.cmodel"
    private const val META = "meta.json"
    private const val THUMB = "thumb.png"

    private fun root(context: Context) = File(context.filesDir, "models")

    private fun dir(context: Context, id: String) = File(root(context), id)

    /** Newest first; unreadable entries are skipped. */
    fun list(context: Context): List<Entry> =
        (root(context).listFiles() ?: emptyArray())
            .mapNotNull { read(it) }
            .sortedByDescending { it.createdMs }

    fun find(context: Context, id: String): Entry? = read(dir(context, id))

    /**
     * Saves the mesh the core shows and leaves it shown. Null when there is
     * no mesh or no space.
     */
    fun saveCurrent(context: Context, lang: L10n.Lang): Entry? {
        val now = System.currentTimeMillis()
        val target = dir(context, now.toString())
        if (!target.mkdirs()) {
            return null
        }
        val path = File(target, MODEL).absolutePath.toByteArray(Charsets.UTF_8)
        // Loading right back makes a depth scan a fixed model too: later
        // frames must not change it under the viewer.
        val ok = CamlidarCapture.scanModelSave(path) == CamlidarJni.ERR_OK &&
            CamlidarCapture.scanModelLoad(path) == CamlidarJni.ERR_OK
        val stamp = SimpleDateFormat("dd.MM HH:mm", Locale.US).format(Date(now))
        val entry = Entry(
            id = target.name,
            name = UiText.fill(UiText.of(lang).modelName, stamp),
            createdMs = now,
            sizeMm = CamlidarCapture.scanMeshSize()?.toList() ?: emptyList(),
        )
        if (!ok || !write(target, entry)) {
            target.deleteRecursively()
            return null
        }
        return entry
    }

    /** Loads a model into the core; the viewer shows it. */
    fun open(context: Context, id: String): Boolean {
        if (CamlidarCapture.scanStats() == null) {
            CamlidarCapture.scanStart(RamInfo.totalBytes(context))
        }
        val path = File(dir(context, id), MODEL).absolutePath
        return CamlidarCapture.scanModelLoad(path.toByteArray(Charsets.UTF_8)) ==
            CamlidarJni.ERR_OK
    }

    fun rename(context: Context, id: String, name: String): Boolean {
        val target = dir(context, id)
        val entry = read(target) ?: return false
        return write(target, entry.copy(name = name))
    }

    fun delete(context: Context, id: String) {
        dir(context, id).deleteRecursively()
    }

    fun hasThumbnail(context: Context, id: String): Boolean =
        File(dir(context, id), THUMB).isFile

    fun saveThumbnail(context: Context, id: String, bitmap: Bitmap) {
        val target = dir(context, id)
        if (target.isDirectory) {
            runCatching {
                File(target, THUMB).outputStream().use {
                    bitmap.compress(Bitmap.CompressFormat.PNG, 100, it)
                }
            }
        }
    }

    fun thumbnail(context: Context, id: String): Bitmap? =
        BitmapFactory.decodeFile(File(dir(context, id), THUMB).absolutePath)

    /** "36 × 24 × 24 см": width, depth, height; null when unknown. */
    fun sizeText(sizeMm: List<Long>, text: UiText): String? {
        if (sizeMm.size != 3 || sizeMm.any { it <= 0 }) {
            return null
        }
        // Whole centimetres hide small objects: 7.4 cm is not 7.
        fun cm(mm: Long) = if (mm >= 200) {
            "${(mm + 5) / 10}"
        } else {
            String.format(Locale.US, "%.1f", mm / 10.0)
        }
        return UiText.fill(text.sizeCm, cm(sizeMm[0]), cm(sizeMm[2]), cm(sizeMm[1]))
    }

    private fun read(directory: File): Entry? = runCatching {
        if (!File(directory, MODEL).isFile) {
            return null
        }
        val json = JSONObject(File(directory, META).readText())
        val size = json.getJSONArray("size_mm")
        Entry(
            id = directory.name,
            name = json.getString("name"),
            createdMs = json.getLong("created_ms"),
            sizeMm = List(size.length()) { size.getLong(it) },
        )
    }.getOrNull()

    private fun write(directory: File, entry: Entry): Boolean = runCatching {
        val json = JSONObject()
            .put("name", entry.name)
            .put("created_ms", entry.createdMs)
            .put("size_mm", org.json.JSONArray(entry.sizeMm))
        val part = File(directory, "$META.part")
        part.writeText(json.toString())
        part.renameTo(File(directory, META))
    }.getOrDefault(false)
}
