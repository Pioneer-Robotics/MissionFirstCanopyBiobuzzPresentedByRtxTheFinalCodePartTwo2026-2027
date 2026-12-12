package org.firstinspires.ftc.teamcode.opmodes.auto

import com.acmerobotics.dashboard.FtcDashboard
import com.pedropathing.api.Paths.*
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.Scheduler.schedule
import com.pedropathing.ivy.commands.Commands.conditional
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.hardware.Camera
import org.firstinspires.ftc.teamcode.hardware.DualFlywheel
import org.firstinspires.ftc.teamcode.hardware.FlowerRamp
import org.firstinspires.ftc.teamcode.hardware.Intake
import org.firstinspires.ftc.teamcode.hardware.LED
import org.firstinspires.ftc.teamcode.hardware.ReleaseServo
import org.firstinspires.ftc.teamcode.hardware.Transfer
import org.firstinspires.ftc.teamcode.hardware.Turret
import org.firstinspires.ftc.teamcode.helpers.Chrono
import org.firstinspires.ftc.teamcode.helpers.TransferData
import org.firstinspires.ftc.teamcode.helpers.toPioneerPose
import org.firstinspires.ftc.teamcode.helpers.withMaxVelocity
import org.firstinspires.ftc.teamcode.pedroPathing.Constants
import org.firstinspires.ftc.teamcode.vision.AprilTag
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.Constants as PioneerConstants

@Autonomous(name = "Solo Auto", group = "Autonomous")
class PartnerAutoClose : OpMode() {

    private lateinit var follower: Follower
    private val poseFactory = PoseFactory.degrees()
    private val chrono = Chrono(false)
    private val runTimer = ElapsedTime()

    // Hardware
    var led: LED? = null
    var turret: Turret? = null
    var flywheel: DualFlywheel? = null
    var intake: Intake? = null
    var transfer: Transfer? = null
    var releaseServo: ReleaseServo? = null
    var flowerRamp: FlowerRamp? = null
    var turretCamera: Camera? = null

    // Hive tip tracking
    private val tippedDetections = ArrayDeque<Boolean>()
    private val detectionWindow = 20 // Store last N sightings
    private val minDetections = 5 // Min amount of detections required
    private var lastDetectionTime = System.nanoTime()

    // Points (viewed from the driver side of the field)
    // Pedro uses +x as 0 degrees
    private val start = poseFactory.of(130.0, 51.0, 270.0)
    private val collect = poseFactory.of(129.5, 5.75, 270.0)
    private val shootFar = poseFactory.of(15.0, 51.0, 180.0)
    private val park = poseFactory.of(43.0, 13.0, 180.0)
    private val control1 = poseFactory.of(96.0, 96.0, 0.0)

    // Paths
    fun startToCollect(): Path = line(start, collect).constant(start)
    fun collectToShoot(): Path = curve(collect, control1, shootFar).linear(collect, shootFar)
    fun shootToPark(): Path = line(shootFar, park).constant(shootFar)

    // Autonomous routine
    fun autoRoutine(): Command = sequential(
        instant { flywheel?.setVelocity(2000.0) },
        waitMs(1500.0), // Wait for turret to aim
        shoot(),
        instant { intake?.setPower(1.0) },
        instant { flywheel?.setVelocity(2000.0) },
        follow(follower, startToCollect()).withMaxVelocity(15.0),
        waitMs(100.0),
        instant { intake?.setPower(0.0) },
        follow(follower, collectToShoot()),
        shoot(),
        follow(follower, shootToPark())
    )

    override fun init() {
        Scheduler.reset()
        TransferData.reset()

        follower = Constants.create(hardwareMap)
        follower.setPose(start)
        follower.update()

        // Create hardware objects
        led = LED(hardwareMap).apply { init() }
        turret = Turret(hardwareMap).apply { init() }
        flywheel = DualFlywheel(hardwareMap).apply { init() }
        intake = Intake(hardwareMap).apply { init() }
        transfer = Transfer(hardwareMap).apply { init() }
        releaseServo = ReleaseServo(hardwareMap).apply { init() }
        flowerRamp = FlowerRamp(hardwareMap).apply { init() }
        turretCamera = Camera(hardwareMap, processors = arrayOf(AprilTag().processor)).apply { init() }

        releaseServo?.close()
        flowerRamp?.up()
    }

    override fun start() {
        schedule(autoRoutine())
        transfer?.setPower(PioneerConstants.Transfer.LOAD_POWER) // Enable transfer
        runTimer.reset()
    }

    override fun loop() {
        // Update subsystems
        chrono.update()
        led?.update(chrono.dt)
        turret?.update(chrono.dt)
        flywheel?.update(chrono.dt)
        intake?.update(chrono.dt)
        transfer?.update(chrono.dt)
        releaseServo?.update(chrono.dt)
        flowerRamp?.update(chrono.dt)
        turretCamera?.update(chrono.dt)
        follower.update()

        // Aim at hive
        // Pedro uses +x as 0 degrees, aiming uses +y as 0 degrees (both counter-clockwise positive)
        val robotPose = follower.pose().toPioneerPose()
        val aimPose = robotPose.copy(theta = robotPose.theta - Math.PI / 2)
        turret?.aimAtHive(aimPose)
//        flywheel?.shootAtHive(aimPose)

        // Update hive vision
        updateHiveVision()

        // Execute scheduler routine
        Scheduler.execute()

        telemetry.addData("x", follower.pose().x())
        telemetry.addData("y", follower.pose().y())
        telemetry.addData("heading", follower.pose().heading())

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint())
            telemetry.addData("Path number", follower.pathIndex())
        }

        telemetry.addData("Hive tipped", hiveIsTipped())
        telemetry.update()

        FtcDashboard.getInstance().telemetry.addData("Flywheel Velocity", flywheel?.getVelocity())
        FtcDashboard.getInstance().telemetry.update()
    }

    override fun stop() {
        TransferData.turretAngle = turret?.getAngle() ?: 0.0
        val robotPose = follower.pose().toPioneerPose()
        val robotPoseConverted = robotPose.copy(theta = robotPose.theta - Math.PI / 2)
        TransferData.pose = robotPoseConverted
    }

    // Pedro ivy commands
    private fun shoot(): Command {
        return sequential(
            instant { transfer?.setPower(0.0) },
            instant { releaseServo?.open() }, // Release shooter servo
            waitMs(PioneerConstants.Turret.RELEASE_TIME_TORQUE.toDouble()), // Wait for servo
            instant { transfer?.setPower(PioneerConstants.Transfer.SHOOT_POWER) },
            waitMs(1000.0), // Wait for shooter
            instant { releaseServo?.close() }, // Close shooter servo
            instant { transfer?.setPower(PioneerConstants.Transfer.LOAD_POWER) }
        )
    }

    private fun updateHiveVision() {
        val detections = turretCamera?.getProcessor<AprilTagProcessor>()?.detections ?: return
        for (detection in detections) {
            if (detection is AprilTagClusterDetection) {
                tippedDetections.addLast(abs(detection.ftcPose.roll) < 90.0)
                lastDetectionTime = System.nanoTime()
                while (tippedDetections.size > detectionWindow) tippedDetections.removeFirst()
                break
            }
        }
    }

    // Is the hive in a scorable position?
    private fun hiveIsTipped(): Boolean {
        if ((System.nanoTime() - lastDetectionTime) > 1e9) return false // too long since last detection
        if (tippedDetections.size < minDetections) return false // not enough data, not tipped
        return tippedDetections.count { it } > tippedDetections.size / 2 // majority wins
    }
}
