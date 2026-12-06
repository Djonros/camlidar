package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pins the exact device-code email the buyer sends (docs/monetization.md):
 * the address, the subject and that the code itself is in the body. The
 * owner filters mail by this subject; the format is part of the flow.
 */
class LicenseInviteTest {
    @Test
    fun inviteContainsAddressSubjectAndCode() {
        val deviceDescription = "Google Pixel 8"
        val body = LicenseInvite.body(
            deviceCode = "a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6",
            deviceDescription = deviceDescription,
        )

        assertEquals("djonros@gmail.com", LicenseInvite.OWNER_EMAIL)
        assertEquals("Camlidar license request", LicenseInvite.SUBJECT)
        assertTrue(body.contains("a1b2c3d4-e5f6a7b8-c9d0e1f2-a3b4c5d6"))
        assertTrue(body.contains(deviceDescription))
    }
}
