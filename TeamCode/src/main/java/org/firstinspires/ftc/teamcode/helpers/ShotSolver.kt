package org.firstinspires.ftc.teamcode.helpers

import org.firstinspires.ftc.teamcode.biobuzz.Points

object ShotSolver {
    fun hive(robotPose: Pose): Pose =
        if (robotPose.x < 72) Points.LEFT_HIVE else Points.RIGHT_HIVE

    fun flightTime(dist: Double): Double = 6.0 + 0.0 * dist // TODO: Tune shot time

    /**
     * Where to aim so the ball (which inherits the robot's velocity) lands on [target].
     * Iterates because flight time depends on distance, which depends on the effective target.
     */
    fun effectiveTarget(robotPose: Pose, target: Pose, iterations: Int = 3): Pose {
        val vel = Pose(robotPose.vx, robotPose.vy) // must be field-relative
        var eff = target
        repeat(iterations) {
            val dist = robotPose.distanceTo(eff)
            eff = target - vel * flightTime(dist)
        }
        return eff
    }
}
