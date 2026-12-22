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
     * Flip quaternion (x, y, z, w): diag(1, -1, -1) is a 180-degree turn
     * about X, i.e. (sin(90 deg), 0, 0, cos(90 deg)) = (1, 0, 0, 0).
     */
    const val FLIP_QX: Double = 1.0
    const val FLIP_QY = 0.0
    const val FLIP_QZ = 0.0
    const val FLIP_QW: Double = 0.0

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

    const val VOLUME_RADIUS_MIN = 0.15
    const val VOLUME_RADIUS_MAX = 1.5
    const val VOLUME_DEFAULT_RADIUS = 0.5
    const val VOLUME_FALLBACK_DIST_M = 0.5

    /**
     * Median of valid (>0) millimetre samples in the central third of both
     * axes. 0.0 when the window has no valid pixels.
     */
    fun medianCentralThird(depthMm: IntArray, w: Int, h: Int): Double {
        if (w <= 0 || h <= 0 || depthMm.size < w * h) {
            return 0.0
        }
        val x0 = w / 3
        val x1 = (2 * w) / 3
        val y0 = h / 3
        val y1 = (2 * h) / 3
        // Primitive buffer + length: an ArrayList<Int> boxes ~35k values per
        // call, and this runs next to the fusion loop.
        val values = IntArray((x1 - x0) * (y1 - y0))
        var count = 0
        var y = y0
        while (y < y1) {
            var x = x0
            while (x < x1) {
                val mm = depthMm[y * w + x]
                if (mm > 0) {
                    values[count] = mm
                    count++
                }
                x++
            }
            y++
        }
        if (count == 0) {
            return 0.0
        }
        java.util.Arrays.sort(values, 0, count)
        val mid = count / 2
        return if (count % 2 == 0) {
            (values[mid - 1].toDouble() + values[mid].toDouble()) * 0.5
        } else {
            values[mid].toDouble()
        }
    }

    /**
     * Sphere centre in core world space: pose translation plus core-forward
     * (+Z after the OpenGL→core flip) times [dist] metres.
     */
    fun sphereCenterFromPose(corePose7: DoubleArray, dist: Double): DoubleArray {
        if (corePose7.size < 7 || !dist.isFinite()) {
            return doubleArrayOf(0.0, 0.0, 0.0)
        }
        val forward = rotateByPose(corePose7, 0.0, 0.0, 1.0)
        return doubleArrayOf(
            corePose7[4] + forward[0] * dist,
            corePose7[5] + forward[1] * dist,
            corePose7[6] + forward[2] * dist,
        )
    }

    /**
     * Camera-space ray through a viewport pixel. [intrinsics4] is
     * {fx, fy, cx, cy} for an image the size of the viewport.
     */
    fun rayFromScreen(
        px: Double,
        py: Double,
        vpW: Double,
        vpH: Double,
        intrinsics4: DoubleArray,
    ): DoubleArray {
        if (intrinsics4.size < 4 || vpW == 0.0 || vpH == 0.0) {
            return doubleArrayOf(0.0, 0.0, 1.0)
        }
        val fx = intrinsics4[0]
        val fy = intrinsics4[1]
        val cx = intrinsics4[2]
        val cy = intrinsics4[3]
        if (fx == 0.0 || fy == 0.0) {
            return doubleArrayOf(0.0, 0.0, 1.0)
        }
        // Viewport pixels are in the same space as cx/cy (image pixels).
        val x = (px - cx) / fx
        val y = (py - cy) / fy
        val len = Math.sqrt(x * x + y * y + 1.0)
        if (len == 0.0) {
            return doubleArrayOf(0.0, 0.0, 1.0)
        }
        return doubleArrayOf(x / len, y / len, 1.0 / len)
    }

    /** Core world point from a camera-space point (metres). */
    fun worldFromCameraPoint(corePose7: DoubleArray, camX: Double, camY: Double, camZ: Double): DoubleArray {
        if (corePose7.size < 7) {
            return doubleArrayOf(camX, camY, camZ)
        }
        val r = rotateByPose(corePose7, camX, camY, camZ)
        return doubleArrayOf(corePose7[4] + r[0], corePose7[5] + r[1], corePose7[6] + r[2])
    }

    /** World ray (origin xyz + direction xyz) from a camera-space ray. */
    fun worldRayFromCameraRay(corePose7: DoubleArray, camRay: DoubleArray): DoubleArray {
        if (corePose7.size < 7 || camRay.size < 3) {
            return doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        }
        val dir = rotateByPose(corePose7, camRay[0], camRay[1], camRay[2])
        val len = Math.sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2])
        val nx = if (len == 0.0) 0.0 else dir[0] / len
        val ny = if (len == 0.0) 0.0 else dir[1] / len
        val nz = if (len == 0.0) 1.0 else dir[2] / len
        return doubleArrayOf(corePose7[4], corePose7[5], corePose7[6], nx, ny, nz)
    }

    /** [radius] × [factor], clamped to [0.15, 1.5] m. */
    fun radiusStep(radius: Double, factor: Double): Double {
        if (!radius.isFinite() || !factor.isFinite()) {
            return VOLUME_RADIUS_MIN
        }
        val next = radius * factor
        return next.coerceIn(VOLUME_RADIUS_MIN, VOLUME_RADIUS_MAX)
    }

    private fun rotateByPose(pose: DoubleArray, x: Double, y: Double, z: Double): DoubleArray {
        val qx = pose[0]
        val qy = pose[1]
        val qz = pose[2]
        val qw = pose[3]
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
