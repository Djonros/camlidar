package ru.camlidar.app

import android.graphics.Bitmap
import android.graphics.BitmapFactory

/**
 * Builds a mesh from the keyframe photos on the phone (docs/scan-quality.md
 * section 8). Kotlin decodes the JPEGs, the core does the rest; the result
 * replaces the depth mesh in the viewer and in PLY/OBJ/STL exports.
 */
object PhotoMesher {
    const val MIN_KEYFRAMES = 12L

    /** CoreError::Unsupported: the photos could not be tied together. */
    const val ERR_NO_MATCH = 2

    private const val MAX_FRAMES = 100
    private const val LONG_SIDE = 960

    /** Share of the progress bar taken by decoding, percent. */
    private const val DECODE_PERCENT = 10

    /** Blocking; call off the main thread. [onProgress] gets 0..100. */
    fun run(onProgress: (Int) -> Unit): Int {
        val stored = CamlidarCapture.scanPhotoBegin()
        if (stored < 0) {
            return CamlidarJni.ERR_CANCELLED
        }
        val count = minOf(stored, MAX_FRAMES)
        for (i in 0 until count) {
            val index = if (count > 1) i * (stored - 1) / (count - 1) else 0
            // A photo that fails to decode stays without pixels and is
            // skipped by the core.
            runCatching {
                CamlidarCapture.scanPhotoLoad(index)?.let { stage(it) }
            }
            onProgress(DECODE_PERCENT * (i + 1) / count)
        }
        val poller = Thread {
            try {
                while (true) {
                    Thread.sleep(500)
                    onProgress(
                        DECODE_PERCENT +
                            (100 - DECODE_PERCENT) * CamlidarCapture.scanPhotoProgress() / 1000,
                    )
                }
            } catch (_: InterruptedException) {
            }
        }
        poller.isDaemon = true
        poller.start()
        // Two cores stay free for the system.
        val threads = (Runtime.getRuntime().availableProcessors() - 2).coerceIn(2, 4)
        val rc = CamlidarCapture.scanPhotoRun(threads)
        poller.interrupt()
        return rc
    }

    private fun stage(jpeg: ByteArray) {
        val bounds = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size, bounds)
        val longSide = maxOf(bounds.outWidth, bounds.outHeight)
        if (longSide <= 0) {
            return
        }
        val options = BitmapFactory.Options()
        options.inSampleSize = 1
        while (longSide / (options.inSampleSize * 2) >= LONG_SIDE) {
            options.inSampleSize *= 2
        }
        val decoded = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size, options) ?: return
        val scale = LONG_SIDE.toDouble() / maxOf(decoded.width, decoded.height)
        val bitmap = if (scale < 1.0) {
            Bitmap.createScaledBitmap(
                decoded,
                Math.round(decoded.width * scale).toInt(),
                Math.round(decoded.height * scale).toInt(),
                true,
            )
        } else {
            decoded
        }
        val w = bitmap.width
        val h = bitmap.height
        val argb = IntArray(w * h)
        bitmap.getPixels(argb, 0, w, 0, 0, w, h)
        if (bitmap !== decoded) {
            bitmap.recycle()
        }
        decoded.recycle()
        CamlidarCapture.scanPhotoSetGray(toGray(argb), w, h)
    }

    /** Rec. 601 luma of packed ARGB pixels. */
    fun toGray(argb: IntArray): ByteArray = ByteArray(argb.size) { i ->
        val p = argb[i]
        val r = (p shr 16) and 0xFF
        val g = (p shr 8) and 0xFF
        val b = p and 0xFF
        ((77 * r + 150 * g + 29 * b + 128) shr 8).toByte()
    }
}
