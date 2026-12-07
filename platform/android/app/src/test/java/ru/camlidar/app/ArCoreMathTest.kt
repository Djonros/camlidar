package ru.camlidar.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Pins the ARCore -> core conversion math (ArCoreMath): unit scale,
 * intrinsics rescaling to the depth image, and the OpenGL->core frame flip
 * composed into the camera quaternion (capture increment).
 */
class ArCoreMathTest {
    @Test
    fun millimetersToMetersConvertsAndTreatsZeroAsMissing() {
        assertEquals(0.0, ArCoreMath.millimetersToMeters(0), 0.0)
        assertEquals(1.5, ArCoreMath.millimetersToMeters(1500), 1e-12)
        assertEquals(0.001, ArCoreMath.millimetersToMeters(1), 1e-15)
        assertEquals(0.0, ArCoreMath.millimetersToMeters(-7), 0.0)
    }

    @Test
    fun depthIntrinsicsScaleToDepthImageSize() {
        // Official sample formula: fx * depthW / texW etc.
        val k = ArCoreMath.depthIntrinsics(
            fx = 100.0f, fy = 120.0f, cx = 80.0f, cy = 60.0f,
            texW = 640, texH = 480, depthW = 160, depthH = 120,
        )
        assertEquals(25.0, k[0], 1e-9)
        assertEquals(30.0, k[1], 1e-9)
        assertEquals(20.0, k[2], 1e-9)
        assertEquals(15.0, k[3], 1e-9)
    }

    @Test
    fun depthIntrinsicsRejectsNonPositiveDimensions() {
        val k = ArCoreMath.depthIntrinsics(
            fx = 100.0f, fy = 120.0f, cx = 80.0f, cy = 60.0f,
            texW = 0, texH = 480, depthW = 160, depthH = 120,
        )
        assertTrue(k.all { it == 0.0 })
    }

    @Test
    fun identityArCorePoseMapsToIdentityCorePose() {
        val p = ArCoreMath.corePose(0f, 0f, 0f, 1f, 1f, 2f, 3f)
        // q = q_flip: 180 deg about X.
        assertEquals(ArCoreMath.FLIP_QX, p[0], 1e-12)
        assertEquals(0.0, p[1], 1e-12)
        assertEquals(0.0, p[2], 1e-12)
        assertEquals(ArCoreMath.FLIP_QW, p[3], 1e-12)
        // Translation passes through.
        assertEquals(1.0, p[4], 1e-12)
        assertEquals(2.0, p[5], 1e-12)
        assertEquals(3.0, p[6], 1e-12)
    }

    @Test
    fun flipMapsOpenGLCameraAxesToCoreAxes() {
        // Composed rotation R = S * R_ar must map the OpenGL camera basis
        // (X right, Y up, -Z forward) onto the core basis (X right, Y down,
        // +Z forward). Verify by rotating basis vectors numerically.
        val p = ArCoreMath.corePose(0f, 0f, 0f, 1f, 0f, 0f, 0f)
        val q = doubleArrayOf(p[0], p[1], p[2], p[3])
        val forward = rotate(q, 0.0, 0.0, -1.0)
        val up = rotate(q, 0.0, 1.0, 0.0)
        val right = rotate(q, 1.0, 0.0, 0.0)
        // OpenGL forward (-Z) -> core +Z.
        assertEquals(0.0, forward[0], 1e-12)
        assertEquals(0.0, forward[1], 1e-12)
        assertEquals(1.0, forward[2], 1e-12)
        // OpenGL up (+Y) -> core -Y (down).
        assertEquals(0.0, up[0], 1e-12)
        assertEquals(-1.0, up[1], 1e-12)
        assertEquals(0.0, up[2], 1e-12)
        // Right stays right.
        assertEquals(1.0, right[0], 1e-12)
        assertEquals(0.0, right[1], 1e-12)
        assertEquals(0.0, right[2], 1e-12)
    }

    @Test
    fun flipComposesOnTopOfArbitraryRotation() {
        // 90 deg about Z in ARCore space: q_ar = (0, 0, sin45, cos45).
        // The reference repeats the implementation's Float inputs (the
        // caller passes ARCore float arrays) and Hamilton-product math, so
        // it pins the compose order q_ar * q_flip exactly.
        val sf = (1.0 / Math.sqrt(2.0)).toFloat()
        val ax = 0.0
        val ay = 0.0
        val az = sf.toDouble()
        val aw = sf.toDouble()
        val bx = ArCoreMath.FLIP_QX
        val by = 0.0
        val bz = 0.0
        val bw = ArCoreMath.FLIP_QW
        val expect = doubleArrayOf(
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )
        val p = ArCoreMath.corePose(0f, 0f, sf, sf, 0f, 0f, 0f)
        assertEquals(expect[0], p[0], 1e-12)
        assertEquals(expect[1], p[1], 1e-12)
        assertEquals(expect[2], p[2], 1e-12)
        assertEquals(expect[3], p[3], 1e-12)
    }

    @Test
    fun medianCentralThirdUsesTheMiddleThirdAndIgnoresZeros() {
        // 3x3: only the centre cell is in the central third (x,y in [1,2)).
        val depth = intArrayOf(
            100, 200, 300,
            400, 1500, 600,
            700, 800, 900,
        )
        assertEquals(1500.0, ArCoreMath.medianCentralThird(depth, 3, 3), 0.0)
        val empty = IntArray(9)
        assertEquals(0.0, ArCoreMath.medianCentralThird(empty, 3, 3), 0.0)
    }

    @Test
    fun sphereCenterFromPoseWalksAheadOfTheView() {
        // Identity ARCore pose composes with the X-flip into q=(1,0,0,0):
        // a half-turn about X. The camera-space forward (0,0,1) then points
        // along world -Z (the OpenGL camera faces -Z), so the sphere walks
        // 0.5 m toward (0,0,-1).
        val pose = ArCoreMath.corePose(0f, 0f, 0f, 1f, 1f, 2f, 3f)
        val c = ArCoreMath.sphereCenterFromPose(pose, 0.5)
        assertEquals(1.0, c[0], 1e-12)
        assertEquals(2.0, c[1], 1e-12)
        assertEquals(2.5, c[2], 1e-12)
    }

    @Test
    fun sphereCenterFromPoseFacesWorldPlusZWhenTheCameraDoes() {
        // ARCore half-turn about Y (camera facing world +Z): the image
        // forward maps to +Z and the sphere walks that way.
        val pose = ArCoreMath.corePose(0f, 1f, 0f, 0f, 1f, 2f, 3f)
        val c = ArCoreMath.sphereCenterFromPose(pose, 0.5)
        assertEquals(1.0, c[0], 1e-12)
        assertEquals(2.0, c[1], 1e-12)
        assertEquals(3.5, c[2], 1e-12)
    }

    @Test
    fun rayFromScreenAtPrincipalPointIsForward() {
        val k = doubleArrayOf(100.0, 100.0, 50.0, 40.0)
        val ray = ArCoreMath.rayFromScreen(50.0, 40.0, 100.0, 80.0, k)
        assertEquals(0.0, ray[0], 1e-12)
        assertEquals(0.0, ray[1], 1e-12)
        assertEquals(1.0, ray[2], 1e-12)
    }

    @Test
    fun worldRayFromCameraRayUsesPoseTranslationAndRotation() {
        // Identity ARCore pose (half-turn about X): origin is the camera
        // translation; the camera-space +Z ray maps to world -Z.
        val pose = ArCoreMath.corePose(0f, 0f, 0f, 1f, 1f, 2f, 3f)
        val world = ArCoreMath.worldRayFromCameraRay(pose, doubleArrayOf(0.0, 0.0, 1.0))
        assertEquals(1.0, world[0], 1e-12)
        assertEquals(2.0, world[1], 1e-12)
        assertEquals(3.0, world[2], 1e-12)
        assertEquals(0.0, world[3], 1e-12)
        assertEquals(0.0, world[4], 1e-12)
        assertEquals(-1.0, world[5], 1e-12)
    }

    @Test
    fun radiusStepMultipliesAndClamps() {
        assertEquals(0.5, ArCoreMath.radiusStep(0.5, 1.0), 0.0)
        assertEquals(0.15, ArCoreMath.radiusStep(0.15, 0.5), 0.0)
        assertEquals(1.5, ArCoreMath.radiusStep(1.4, 2.0), 0.0)
        assertEquals(0.15, ArCoreMath.radiusStep(Double.NaN, 1.1), 0.0)
    }

    @Test
    fun constantsPinTheHalfTurnAboutX() {
        assertEquals(Math.PI, ArCoreMath.FLIP_ANGLE_RAD, 1e-12)
        // 180-deg quaternion: (sin(90 deg), 0, 0, cos(90 deg)) = (1, 0, 0, 0).
        assertEquals(1.0, ArCoreMath.FLIP_QX, 0.0)
        assertEquals(0.0, ArCoreMath.FLIP_QW, 0.0)
        assertEquals(1.0, ArCoreMath.FLIP_QX * ArCoreMath.FLIP_QX + ArCoreMath.FLIP_QW * ArCoreMath.FLIP_QW, 1e-12)
    }

    private fun rotate(q: DoubleArray, x: Double, y: Double, z: Double): DoubleArray {
        // v' = q * v * q^-1 (Hamilton), q = (x, y, z, w).
        val (qx, qy, qz, qw) = listOf(q[0], q[1], q[2], q[3])
        val t = doubleArrayOf(
            2.0 * (qy * z - qz * y),
            2.0 * (qz * x - qx * z),
            2.0 * (qx * y - qy * x),
        )
        return doubleArrayOf(
            x + qw * t[0] + qy * t[2] - qz * t[1],
            y + qw * t[1] + qz * t[0] - qx * t[2],
            z + qw * t[2] + qx * t[1] - qy * t[0],
        )
    }
}
