package ru.camlidar.app

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** Ring geometry on simulated walks around an object. */
class CoverageTest {
    /** Camera at [deg] on a circle around (cx, cz), looking at its centre. */
    private fun pose(deg: Double, cx: Double, cz: Double, r: Double = 0.6): DoubleArray {
        val a = Math.toRadians(deg)
        val yaw = atan2(-sin(a), -cos(a)) // forward (0,0,1) turned about Y
        return doubleArrayOf(
            0.0, sin(yaw / 2), 0.0, cos(yaw / 2),
            cx + r * sin(a), 0.4, cz + r * cos(a),
        )
    }

    @Test
    fun fullCircleClosesTheRingAndFindsTheObject() {
        val coverage = Coverage()
        // The distance hint is wrong on purpose.
        for (d in 0 until 360 step 5) coverage.add(pose(d.toDouble(), 2.0, -1.0), 1.1)
        val c = coverage.center()!!
        assertTrue(hypot(c[0] - 2.0, c[1] + 1.0) < 0.03)
        val state = coverage.state(pose(10.0, 2.0, -1.0))
        assertEquals(1f, state.share, 0f)
        assertEquals(0, state.direction())
        assertEquals(10f, state.cameraDeg, 3f)
    }

    @Test
    fun halfCircleKeepsWalkingOn() {
        val right = Coverage()
        for (d in 0..180 step 5) right.add(pose(d.toDouble(), 0.0, 0.0), 0.6)
        val state = right.state(pose(180.0, 0.0, 0.0))
        assertTrue(state.share in 0.4f..0.6f)
        assertEquals(1, state.direction())

        val left = Coverage()
        for (d in 180 downTo 0 step 5) left.add(pose(d.toDouble(), 0.0, 0.0), 0.6)
        assertEquals(-1, left.state(pose(0.0, 0.0, 0.0)).direction())
    }

    @Test
    fun growingAzimuthMeansWalkingRight() {
        // Core pose at 0 deg looks along -Z with +Y up in the world, so the
        // user's right hand points to +X: that is where azimuth grows.
        val a = pose(0.0, 0.0, 0.0)
        val b = pose(20.0, 0.0, 0.0)
        assertTrue(b[4] > a[4])
    }

    @Test
    fun emptyAndResetHaveNoCentre() {
        val coverage = Coverage()
        assertNull(coverage.center())
        assertEquals(0f, coverage.state(pose(0.0, 0.0, 0.0)).share, 0f)
        coverage.add(pose(0.0, 0.0, 0.0), 0.0)
        assertEquals(1, coverage.size)
        coverage.reset()
        assertNull(coverage.center())
    }
}
