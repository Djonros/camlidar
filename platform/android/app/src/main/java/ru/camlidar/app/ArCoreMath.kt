package ru.camlidar.app

/**
 * Pure ARCore -> core conversion math (docs/architecture.md, capture
 * increment). Framework-free so JVM unit tests can pin every constant and
 * the frame-convention flip without an ARCore dependency.
 *
 * Conventions (verified against the ARCore reference and the official
 * raw_depth_java sample):
 *  - Depth images are 16-bit little-endian millimeters (0 = no estimate).
 *  - Depth intrinsics come from Camera.getTextureIntrinsics(), scaled to
 *    the depth image size (the texture plane matches the depth crop).
 *  - ARCore camera poses are OpenGL-style: +X right, +Y up, -Z forward.
 *    The core unprojector expects +X right, +Y down, +Z forward, so the
 *    camera-space frame flips by diag(1, -1, -1).
 */
object ArCoreMath {
    /** Depth image millimeters per meter unit scale. */
    const val MM_PER_METER = 1000.0

    /**
     * Flip quaternion (x, y, z, w): 180 deg about X = (sin45, 0, 0, cos45),
     * s = 1/sqrt(2) spelled as literals (const val needs a constant).
     */
    const val FLIP_QX: Double = 0.7071067811865476
    const val FLIP_QY = 0.0
    const val FLIP_QZ = 0.0
    const val FLIP_QW: Double = 0.7071067811865476

    /** Half turn about X in radians (documented for the flip derivation). */
    const val FLIP_ANGLE_RAD: Double = Math.PI

    /** Millimeters (u16, 0 = missing) to meters; 0 stays 0 (missing pixel). */
    fun millimetersToMeters(millimeters: Int): Double =
        if (millimeters <= 0) 0.0 else millimeters / MM_PER_METER

    /**
     * Depth-image intrinsics: texture intrinsics scaled to the depth image
     * size (official sample PointCloudHelper.convertRawDepthImagesTo3d-
     * PointBuffer). Returns float64 {fx, fy, cx, cy}.
     */
    fun depthIntrinsics(
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float,
        texW: Int,
        texH: Int,
        depthW: Int,
        depthH: Int,
    ): DoubleArray {
        if (texW <= 0 || texH <= 0 || depthW <= 0 || depthH <= 0) {
            return doubleArrayOf(0.0, 0.0, 0.0, 0.0)
        }
        val sx = depthW.toDouble() / texW.toDouble()
        val sy = depthH.toDouble() / texH.toDouble()
        return doubleArrayOf(fx * sx, fy * sy, cx * sx, cy * sy)
    }

    /**
     * Core pose from an ARCore camera pose: composes the OpenGL->core flip
     * after the ARCore rotation and converts the translation verbatim
     * (translation is convention-free). Quaternion order {x, y, z, w};
     * Hamilton compose p' = q_ar * q_flip matches Pose.compose(flip).
     */
    fun corePose(
        qx: Float,
        qy: Float,
        qz: Float,
        qw: Float,
        tx: Float,
        ty: Float,
        tz: Float,
    ): DoubleArray {
        // Hamilton product q = q_ar (x) q_flip, float64 to keep the bits
        // stable for the fusion stage.
        val ax = qx.toDouble()
        val ay = qy.toDouble()
        val az = qz.toDouble()
        val aw = qw.toDouble()
        val bx = FLIP_QX
        val by = FLIP_QY
        val bz = FLIP_QZ
        val bw = FLIP_QW
        val rx = aw * bx + ax * bw + ay * bz - az * by
        val ry = aw * by - ax * bz + ay * bw + az * bx
        val rz = aw * bz + ax * by - ay * bx + az * bw
        val rw = aw * bw - ax * bx - ay * by - az * bz
        return doubleArrayOf(rx, ry, rz, rw, tx.toDouble(), ty.toDouble(), tz.toDouble())
    }
}
