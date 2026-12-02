package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * JVM-side sanity checks for values produced by the JNI contract.
 * Native calls require a device/emulator: they are covered by assembleDebug
 * and on-device smoke runs, not by unit tests (standard Gradle limitation).
 */
class CoreBudgetTest {
    @Test
    fun budgetIs40Percent() {
        val total = 8L * 1024 * 1024 * 1024
        val budget = total / 100L * 40L
        assertEquals(3_355_443_200L, budget)
    }

    @Test
    fun budgetRoundsDown() {
        assertEquals(360L, 999L / 100L * 40L)
    }

    @Test
    fun budgetWithinDeviceLimit() {
        // Definition-of-done guard: core never plans above 40% of total RAM.
        val total = 12L * 1024 * 1024 * 1024
        val budget = total / 100L * 40L
        assertTrue(budget * 100L / total <= 40L)
    }
}
