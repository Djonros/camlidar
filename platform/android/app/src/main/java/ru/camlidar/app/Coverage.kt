package ru.camlidar.app

import kotlin.math.abs
import kotlin.math.atan2

/** Ring state for the UI: which sectors around the object have photos. */
data class CoverageState(
    /** Sector i spans [i, i + 1) * 360 / size degrees of azimuth. */
    val sectors: List<Boolean> = List(Coverage.SECTORS) { false },
    /** Camera azimuth, degrees [0, 360). Growing = walking to the right. */
    val cameraDeg: Float = 0f,
) {
    val share: Float get() = sectors.count { it }.toFloat() / sectors.size

    /**
     * Shortest way to an unseen sector: +1 walk right, -1 walk left, 0 the
     * circle is closed.
     */
    fun direction(): Int {
        val step = 360f / sectors.size
        var best = 0f
        for ((i, seen) in sectors.withIndex()) {
            if (seen) continue
            var d = (i + 0.5f) * step - cameraDeg
            while (d > 180f) d -= 360f
            while (d < -180f) d += 360f
            if (best == 0f || abs(d) < abs(best)) {
                best = if (d == 0f) 0.01f else d
            }
        }
        return if (best == 0f) 0 else if (best > 0f) 1 else -1
    }
}

/**
 * Tracks from which sides the object was photographed. The object is the
 * point all optical axes pass closest to; it moves while the first photos
 * come in, so sectors are recomputed from the stored positions.
 * Framework-free, single-threaded (GL thread).
 */
class Coverage {
    private val xs = ArrayList<Double>()
    private val zs = ArrayList<Double>()

    // Normal equations of the look-at point, horizontal plane only.
    private var axx = 0.0
    private var axz = 0.0
    private var azz = 0.0
    private var bx = 0.0
    private var bz = 0.0

    fun reset() {
        xs.clear()
        zs.clear()
        axx = 0.0
        axz = 0.0
        azz = 0.0
        bx = 0.0
        bz = 0.0
    }

    val size: Int get() = xs.size

    /** [corePose]: camera->world, {qx, qy, qz, qw, tx, ty, tz}, +Z forward. */
    fun add(corePose: DoubleArray, distanceM: Double) {
        val f = ArCoreMath.sphereCenterFromPose(corePose, 1.0)
        var dx = f[0] - corePose[4]
        var dz = f[2] - corePose[6]
        val len = kotlin.math.sqrt(dx * dx + dz * dz)
        val x = corePose[4]
        val z = corePose[6]
        if (xs.isEmpty()) {
            // Weak prior straight ahead: a few photos from one side do not
            // fix the distance on their own.
            val d = if (distanceM > 0.1) distanceM else DEFAULT_DISTANCE_M
            axx = PRIOR
            azz = PRIOR
            bx = PRIOR * (x + dx * d)
            bz = PRIOR * (z + dz * d)
        }
        xs.add(x)
        zs.add(z)
        if (len < 0.1) {
            return // straight down: says nothing about the direction
        }
        dx /= len
        dz /= len
        val mxx = 1 - dx * dx
        val mxz = -dx * dz
        val mzz = 1 - dz * dz
        axx += mxx
        axz += mxz
        azz += mzz
        bx += mxx * x + mxz * z
        bz += mxz * x + mzz * z
    }

    /** Look-at point {x, z}; null before the first photo. */
    fun center(): DoubleArray? {
        val det = axx * azz - axz * axz
        if (xs.isEmpty() || det <= 1e-12) {
            return null
        }
        return doubleArrayOf((bx * azz - bz * axz) / det, (axx * bz - axz * bx) / det)
    }

    /** Current ring for a camera at [corePose]. */
    fun state(corePose: DoubleArray): CoverageState {
        val c = center() ?: return CoverageState()
        val seen = BooleanArray(SECTORS)
        for (i in xs.indices) {
            val deg = azimuth(xs[i] - c[0], zs[i] - c[1])
            seen[(deg / 360.0 * SECTORS).toInt().coerceIn(0, SECTORS - 1)] = true
        }
        val camera = if (corePose.size == 7) {
            azimuth(corePose[4] - c[0], corePose[6] - c[1])
        } else {
            0.0
        }
        return CoverageState(seen.toList(), camera.toFloat())
    }

    private fun azimuth(dx: Double, dz: Double): Double {
        val deg = Math.toDegrees(atan2(dx, dz))
        return if (deg < 0) deg + 360.0 else deg
    }

    companion object {
        const val SECTORS = 24
        private const val DEFAULT_DISTANCE_M = 0.6
        private const val PRIOR = 0.5
    }
}
