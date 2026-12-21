package org.firstinspires.ftc.teamcode.localization

import kotlin.math.abs
import org.firstinspires.ftc.teamcode.helpers.KalmanFilter
import org.firstinspires.ftc.teamcode.helpers.Matrix
import org.firstinspires.ftc.teamcode.helpers.Pose

/**
 * Fuses odometry (prediction) with vision (correction).
 * All poses are in inches and radians.
 *
 * @param xyVarPerInch position variance (in^2) gained per inch driven
 * @param headingVarPerRad heading variance (rad^2) gained per radian turned
 */
class PoseEstimator(
    start: Pose,
    private val xyVarPerInch: Double = 0.02,
    private val headingVarPerRad: Double = 0.002
) {
    private val initialCovariance = Matrix.diag(1.0, 1.0, 0.01) // 1 in, 0.1 rad
    private val filter = KalmanFilter(stateOf(start), initialCovariance, angleStates = setOf(2))
    private var lastOdom: Pose? = null
    private val history = ArrayDeque<Pair<Long, Pose>>() // last 1 s of odometry

    /** Filtered position, with odometry velocity and acceleration in the corrected frame. */
    val pose: Pose
        get() {
            val x = filter.x[0]
            val y = filter.x[1]
            val theta = filter.x[2]
            val odom = lastOdom ?: return Pose(x, y, theta)
            return odom.rotate(theta - odom.theta).copy(x = x, y = y, theta = theta)
        }

    /** Called every loop with the raw pose from odometry. */
    fun updateOdometry(odom: Pose, timeNanos: Long = System.nanoTime()) {
        history.addLast(timeNanos to odom)
        while (timeNanos - history.first().first > 1_000_000_000L) history.removeFirst()

        val previous = lastOdom
        lastOdom = odom
        if (previous == null) return

        val delta = relative(previous, odom)
        val old = pose
        val new = compose(old, delta)

        // Jacobian: heading error turns into position error as we drive
        val f = Matrix.identity(3)
        f[0, 2] = -(new.y - old.y)
        f[1, 2] = new.x - old.x

        val xyVar = xyVarPerInch * delta.getLength()
        val q = Matrix.diag(xyVar, xyVar, headingVarPerRad * abs(delta.theta))

        filter.predict(f, q, predicted = stateOf(new))
    }

    /**
     * Call once per NEW camera frame.
     *
     * @param latencySec how old the frame is
     * @param xyStd vision position standard deviation, inches
     * @param headingStd radians, or null to ignore camera heading
     * @return true if the measurement was accepted
     */
    fun addVision(
        vision: Pose,
        latencySec: Double,
        xyStd: Double,
        headingStd: Double? = null,
        nowNanos: Long = System.nanoTime()
    ): Boolean {
        val current = lastOdom ?: return false
        val captureTime = nowNanos - (latencySec * 1e9).toLong()
        val atCapture = history.lastOrNull { it.first <= captureTime }?.second ?: return false

        // Latency compensation: move the measurement by how far we drove since the frame
        val z = compose(vision, relative(atCapture, current))

        val n = if (headingStd == null) 2 else 3
        val values = doubleArrayOf(z.x, z.y, z.theta)
        val headingVar = if (headingStd == null) 0.0 else headingStd * headingStd
        val variances = doubleArrayOf(xyStd * xyStd, xyStd * xyStd, headingVar)

        return filter.update(
            z = Matrix.build(n, 1) { r, _ -> values[r] },
            h = Matrix.build(n, 3) { r, c -> if (r == c) 1.0 else 0.0 },
            r = Matrix.build(n, n) { r, c -> if (r == c) variances[r] else 0.0 },
            angleRows = if (n == 3) setOf(2) else emptySet(),
            gate = if (n == 3) 11.34 else 9.21 // chi-square, 99%
        )
    }

    /** Hard reset */
    fun reset(newPose: Pose) {
        filter.reset(stateOf(newPose), initialCovariance)
        lastOdom = null
        history.clear()
    }

    private fun stateOf(p: Pose) = Matrix.vector(p.x, p.y, p.theta)

    /** Motion from a to b, expressed in the robot frame at a. */
    private fun relative(a: Pose, b: Pose): Pose {
        val diff = b - a
        // rotate() also shifts theta, so restore the heading change
        return diff.rotate(-a.theta).copy(theta = diff.theta)
    }

    /** Applies a robot-frame motion to a field pose. */
    private fun compose(base: Pose, motion: Pose): Pose {
        val moved = motion.rotate(base.theta) // theta becomes base.theta + motion.theta
        return moved.copy(x = base.x + moved.x, y = base.y + moved.y)
    }
}
