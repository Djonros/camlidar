package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pins the exact device-code email the buyer sends (docs/monetization.md):
 * the address, the subject and that the code itself is in the body, in
 * both app languages. The owner filters mail by the English subject; the
 * Russian subject mirrors it for Russian-speaking buyers.
 */
class LicenseInviteTest {
    @Test
    fun inviteContainsAddressSubjectAndCode() {
        val deviceDescription = "Google Pixel 8"
        val body = LicenseInvite.body(
            lang = L10n.Lang.EN,
            deviceCode = "a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6",
            deviceDescription = deviceDescription,
        )

        assertEquals("djonros@gmail.com", LicenseInvite.OWNER_EMAIL)
        assertEquals("Camlidar license request", LicenseInvite.SUBJECT)
        assertEquals(
            "Camlidar license request",
            LicenseInvite.subject(L10n.Lang.EN),
        )
        assertTrue(body.contains("a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6"))
        assertTrue(body.contains(deviceDescription))
    }

    @Test
    fun russianInvitePinsRussianSubjectAndBody() {
        assertEquals(
            "Запрос лицензии Camlidar",
            LicenseInvite.subject(L10n.Lang.RU),
        )
        val body = LicenseInvite.body(
            lang = L10n.Lang.RU,
            deviceCode = "a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6",
            deviceDescription = "Google Pixel 8",
        )
        assertTrue(body.contains("лицензию Camlidar"))
        assertTrue(body.contains("a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6"))
        assertTrue(body.contains("Google Pixel 8"))
    }
}
