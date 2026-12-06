package ru.camlidar.app

/**
 * The "email the owner" step of the license flow (docs/monetization.md):
 * the recipient address and the ready-made request body. Framework-free so
 * JVM unit tests can pin the exact text the buyer sends.
 */
object LicenseInvite {
    const val OWNER_EMAIL = "djonros@gmail.com"
    const val SUBJECT = "Camlidar license request"

    /** Body for the pre-filled ACTION_SENDTO email; the buyer only sends it. */
    fun body(deviceCode: String, deviceDescription: String): String =
        "Hello,\n\n" +
            "please send me a Camlidar license.\n\n" +
            "My device code:\n$deviceCode\n\n" +
            "Device: $deviceDescription\n\n" +
            "Thank you."
}
