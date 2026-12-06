package ru.camlidar.app

import android.content.Context
import android.util.Base64

/**
 * Kotlin-side license state: imports a .license file through the core and
 * remembers it so the entitlement survives process restarts without the
 * file. Persistence is app-private prefs holding the raw wire bytes; on
 * every install the core re-verifies the signature, so a tampered cache
 * simply fails to install and is ignored.
 */
object LicenseState {
    const val PREFS = "license_prefs"
    const val KEY_LICENSE = "license_wire"

    /** Import result surfaced to the UI. */
    sealed class ImportResult {
        data object Ok : ImportResult()
        data object Malformed : ImportResult() // not a license / damaged
        data object Rejected : ImportResult()  // bad signature / other device / expired
    }

    fun install(context: Context, wireBytes: ByteArray): ImportResult {
        val now = System.currentTimeMillis() / 1000L
        val rc = CamlidarJni.licenseInstall(wireBytes, now, DeviceCode.rawBytes(context))
        return when (rc) {
            CamlidarJni.ERR_OK -> {
                context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
                    .edit()
                    .putString(KEY_LICENSE, Base64.encodeToString(wireBytes, Base64.NO_WRAP))
                    .apply()
                ImportResult.Ok
            }
            CamlidarJni.ERR_INVALID_ARGUMENT -> ImportResult.Malformed
            else -> ImportResult.Rejected
        }
    }

    /**
     * User-facing import outcome, shared by the screen and the open-intent
     * toast; the language comes from the stored app choice (L10n).
     */
    fun resultMessage(context: android.content.Context, result: ImportResult): String {
        val s = L10n.strings(L10n.load(context))
        return when (result) {
            ImportResult.Ok -> s.licenseInstalled
            ImportResult.Malformed -> s.notLicenseFile
            ImportResult.Rejected -> s.licenseRejected
        }
    }

    /**
     * Re-installs the cached license at app start; the core verifies the
     * signature again, so expiry/suppression happens naturally.
     */
    fun restoreAtStartup(context: Context) {
        val stored = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
            .getString(KEY_LICENSE, null) ?: return
        val wire = Base64.decode(stored, Base64.NO_WRAP)
        val now = System.currentTimeMillis() / 1000L
        val rc = CamlidarJni.licenseInstall(wire, now, DeviceCode.rawBytes(context))
        if (rc != CamlidarJni.ERR_OK) {
            // Expired or no longer valid: drop the cache, gate closes.
            context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
                .edit().remove(KEY_LICENSE).apply()
        }
    }

    fun clear(context: Context) {
        CamlidarJni.licenseClear()
        context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
            .edit().remove(KEY_LICENSE).apply()
    }

    fun hasLicense(): Boolean = CamlidarJni.licenseHas()

    fun checkExport(): Int = CamlidarJni.licenseCheckExport()

    /** [installed, product, issued, expiry] from the core; see CamlidarJni. */
    fun info(): LongArray = CamlidarJni.licenseInfo()
}
