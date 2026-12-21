package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.biobuzz.Points
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.localization.PoseEstimator
import org.firstinspires.ftc.teamcode.opmodes.BaseOpMode
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor

@TeleOp
class PoseFusion : BaseOpMode(BotType.COMP_BOT) {
    val poseEstimator = PoseEstimator(Pose())

    override fun onLoop() {
        bot.pinpoint?.pose?.let { poseEstimator.updateOdometry(it) }
        telemetry.addData("Odometry measurement", bot.pinpoint?.pose)
        getAprilTagDetections()

        telemetry.addData("Fused pose", poseEstimator.pose)
        telemetry.update()
    }

    private fun getAprilTagDetections() {
        val detections = bot.camera?.getProcessor<AprilTagProcessor>()?.detections
        for (detection in detections.orEmpty()) {
            if (detection is AprilTagClusterDetection) {
                // TODO: If tag is in a known position (hive not tipping)
                val tagPose = Points.aprilTagPosition(detection.metadata)
                val tagOffset = Pose(
                    detection.ftcPose.x,
                    detection.ftcPose.y,
                    detection.ftcPose.yaw
                )
                val robotPose = tagPose + tagOffset
                telemetry.addData("Vision measurement", robotPose)
                // Use known robot pose to update Kalman filter
                poseEstimator.addVision(robotPose, 0.0, 5.0, 0.25)
            }
        }
    }
}
