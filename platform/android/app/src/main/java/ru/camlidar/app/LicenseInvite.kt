package ru.camlidar.app

/**
 * The "email the owner" step of the license flow (docs/monetization.md):
 * the recipient address and the ready-made request body. Framework-free so
 * JVM unit tests can pin the exact text the buyer sends, in both app
 * languages (L10n); the English subject stays the owner's mail-filter key.
 */
object LicenseInvite {
    const val OWNER_EMAIL = "djonros@gmail.com"

    /** Terms and prices live on the site, so they change without a release. */
    const val PRICES_URL = "https://djonros.github.io/camlidar/#license"
    const val PRIVACY_URL = "https://djonros.github.io/camlidar/privacy.html"

    /** English subject kept as the owner's mail-filter key (see the test). */
    const val SUBJECT = "Camlidar license request"

    /** Russian subject for Russian-speaking buyers. */
    const val SUBJECT_RU = "Запрос лицензии Camlidar"

    fun subject(lang: L10n.Lang): String = when (lang) {
        L10n.Lang.RU -> SUBJECT_RU
        L10n.Lang.EN -> SUBJECT
    }

    /** Body for the pre-filled ACTION_SENDTO email; the buyer only sends it. */
    fun body(lang: L10n.Lang, deviceCode: String, deviceDescription: String): String =
        L10n.strings(lang).licenseRequestBody(deviceCode, deviceDescription)
}
