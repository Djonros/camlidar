package ru.camlidar.app

import android.content.Context
import java.security.SecureRandom
import kotlin.io.encoding.Base64
import kotlin.io.encoding.ExperimentalEncodingApi

/**
 * Device identity for license binding (docs/monetization.md).
 *
 * The code shown to the buyer is 16 bytes in grouped form
 * "xxxxxxxx-xxxxxxxx-xxxxxxxx-xxxxxxxx" (4 groups x 8 hex chars). The raw
 * 16 bytes are what crosses the JNI boundary and what the license is bound
 * to. Generated once with SecureRandom, stored in app-private prefs; a
 * factory reinstall or data wipe creates a new identity and therefore
 * needs a new license - expected with manual issuing.
 */
object DeviceCode {
    const val PREFS = "license_prefs"
    const val KEY = "device_id"

    /** 16 random bytes; deterministic per stored installation. */
    fun rawBytes(context: Context): ByteArray {
        val prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
        val stored = prefs.getString(KEY, null)
        if (stored != null) {
            return decodeStored(stored)
        }
        val fresh = ByteArray(16).also { SecureRandom().nextBytes(it) }
        prefs.edit().putString(KEY, encodeStored(fresh)).apply()
        return fresh
    }

    fun displayCode(context: Context): String = toDisplayCode(rawBytes(context))

    /** "xxxxxxxx-xxxxxxxx-xxxxxxxx-xxxxxxxx"; accepts lowercase input. */
    fun toDisplayCode(bytes: ByteArray): String {
        require(bytes.size == 16) { "device id must be 16 bytes" }
        val hex = bytes.joinToString("") { "%02x".format(it) }
        return hex.chunked(8).joinToString("-")
    }

    /**
     * Normalizes a buyer-sent code: strips dashes/colons/spaces, verifies
     * hex, returns 16 bytes or null when the code is malformed.
     */
    fun fromUserInput(input: String): ByteArray? {
        val hex = input.trim().replace("-", "").replace(":", "").replace(" ", "")
        if (hex.length != 32 || hex.any { it.isDigit().not() && it.lowercaseChar() !in 'a'..'f' }) {
            return null
        }
        return hex.chunked(2).map { it.toInt(16).toByte() }.toByteArray()
    }

    @OptIn(ExperimentalEncodingApi::class)
    private fun encodeStored(bytes: ByteArray): String = Base64.encode(bytes)

    @OptIn(ExperimentalEncodingApi::class)
    private fun decodeStored(text: String): ByteArray = Base64.decode(text)
}
