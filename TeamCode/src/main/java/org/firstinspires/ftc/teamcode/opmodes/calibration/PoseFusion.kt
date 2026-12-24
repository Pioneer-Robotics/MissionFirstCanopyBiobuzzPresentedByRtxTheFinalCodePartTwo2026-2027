package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.biobuzz.Points
import org.firstinspires.ftc.teamcode.helpers.DashboardPlotter
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.localization.PoseEstimator
import org.firstinspires.ftc.teamcode.opmodes.BaseOpMode
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

@TeleOp
class PoseFusion : BaseOpMode(BotType.COMP_BOT) {
    // TODO: must be the robot's REAL starting pose on the field, not (0, 0, 0)
    val poseEstimator = PoseEstimator(Pose())

    // Camera distances relative to tracking center
    private val camRight = 0.0                  // in, + toward right
    private val camForward = 0.0                // in, + toward front
    private val camHeight = 0.0                 // in, + above floor
    private val camPitch = Math.toRadians(0.0)  // deg, + tilted up
    private val camYaw = Math.toRadians(0.0)    // deg, + CCW

    override fun onLoop() {
        bot.pinpoint?.pose?.let { poseEstimator.updateOdometry(it) }
        telemetry.addData("Odometry measurement", bot.pinpoint?.pose)
        bot.pinpoint?.pose?.let { DashboardPlotter.plotPoint(telemetryPacket, it, "#FFFF00") }

        getAprilTagDetections()

        telemetry.addData("Fused pose", poseEstimator.pose)
        DashboardPlotter.plotPoint(telemetryPacket, poseEstimator.pose, "#00FF00")
    }

    private fun getAprilTagDetections() {
        val processor = bot.camera?.getProcessor<AprilTagProcessor>() ?: return
        val detections = processor.freshDetections ?: return

        for (detection in detections) {
            if (detection !is AprilTagClusterDetection) continue
            val p = detection.ftcPose ?: continue

            telemetry.addData("Camera relative", p)

            // Remove camera tilt
            val right = p.x
            val forward = p.y * cos(camPitch) - p.z * sin(camPitch)
            val up = p.y * sin(camPitch) + p.z * cos(camPitch)

            // Camera frame to robot frame
            val relX = camRight + right * cos(camYaw) - forward * sin(camYaw)
            val relY = camForward + right * sin(camYaw) + forward * cos(camYaw)

            // Robot frame to field frame
            val heading = poseEstimator.pose.theta
            val dx = relX * cos(heading) - relY * sin(heading)
            val dy = relX * sin(heading) + relY * cos(heading)

            // Find robot pose from known tag position
            val cellUp = detection.ftcPose.pitch > -20.0
            val tag = Points.aprilTagPosition(detection.metadata, cellUp)
            val robotPose = Pose(tag.x - dx, tag.y - dy, heading)

            val measuredHeight = camHeight + up
//            telemetry.addData("Target height", measuredHeight)
            telemetry.addData("Vision measurement", robotPose)
            DashboardPlotter.plotPoint(telemetryPacket, robotPose, "#00FFFF")

            // TODO: Reject invalid measurements from tipping hive

            // Calculate the frame latency (plus a constant for shutter time)
            val latencyNs = (System.nanoTime() - detection.frameAcquisitionNanoTime) + 0.0
            poseEstimator.addVision(robotPose, latencyNs, 5.0, 0.25)
        }
    }
}
