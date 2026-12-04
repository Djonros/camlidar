package ru.camlidar.app

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * JVM-side checks for the device-code logic that the license flow depends
 * on. Android-framework parts (prefs, SecureRandom seeding inside the app)
 * are covered by assembleDebug and on-device smoke runs.
 */
class DeviceCodeTest {
    @Test
    fun displayCodeIsSixteenBytesInFourGroups() {
        val bytes = ByteArray(16) { it.toByte() }
        assertEquals("00010203-04050607-08090a0b-0c0d0e0f", DeviceCode.toDisplayCode(bytes))
    }

    @Test
    fun displayCodeRoundTripsThroughUserInput() {
        val bytes = byteArrayOf(
            0xDE.toByte(), 0xAD.toByte(), 0xBE.toByte(), 0xEF.toByte(),
            0x01, 0x23, 0x45, 0x67,
            (0x89).toByte(), 0xAB.toByte(), 0xCD.toByte(), 0xEF.toByte(),
            0x11, 0x22, 0x33, 0x44,
        )
        val shown = DeviceCode.toDisplayCode(bytes)
        val parsed = DeviceCode.fromUserInput(shown)
        assertArrayEquals(bytes, parsed)

        // Uppercase and spaced form from a mail client must parse too.
        val upper = shown.uppercase().replace("-", " ")
        assertArrayEquals(bytes, DeviceCode.fromUserInput(upper))
    }

    @Test
    fun malformedUserInputIsRejected() {
        assertNull(DeviceCode.fromUserInput(""))
        assertNull(DeviceCode.fromUserInput("zzzzzzzz-yyyyyyyy-zzzzzzzz-yyyyyyyy"))
        assertNull(DeviceCode.fromUserInput("deadbeef-deadbeef-deadbeef")) // 12 bytes
        assertNull(DeviceCode.fromUserInput("deadbeef-deadbeef-deadbeef-deadbeef-extra"))
    }

    @Test
    fun noneIsNotAValidDeviceInput() {
        assertNull(DeviceCode.fromUserInput("none"))
    }
}
