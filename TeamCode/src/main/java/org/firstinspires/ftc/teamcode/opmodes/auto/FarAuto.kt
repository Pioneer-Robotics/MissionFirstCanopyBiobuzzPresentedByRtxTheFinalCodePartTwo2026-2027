package org.firstinspires.ftc.teamcode.opmodes.auto

import com.acmerobotics.dashboard.FtcDashboard
import com.pedropathing.api.Paths.*
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.Scheduler.schedule
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import org.firstinspires.ftc.teamcode.Constants as PioneerConstants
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
import org.firstinspires.ftc.teamcode.pedroPathing.Constants
import org.firstinspires.ftc.teamcode.vision.AprilTag
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor

@Autonomous(name = "Far Auto", group = "Autonomous")
class FarAuto : OpMode() {

    val allHubs: List<LynxModule> by lazy {
        hardwareMap.getAll(LynxModule::class.java)
    }

    private lateinit var follower: Follower
    private val poseFactory = PoseFactory.degrees()
    private val chrono = Chrono(false)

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
    private val detectionWindow = 25 // Store last N sightings
    private val minDetections = 15 // Min amount of detections required
    private var lastDetectionTime = System.nanoTime()
    private val minAimTimeMs = 1000.0 // Always give the turret/flywheel at least this long
    private val hiveTimeoutMs = 10000.0 // Stop waiting after this long (on top of minAimTimeMs)

    // Points (viewed from the driver side of the field)
    // Pedro uses +x as 0 degrees
    // All units are inches and degrees
    private val flowerWiggleDistance = 4.0
    private val start = poseFactory.of(6.0, 60.5, 270.0)
    private val flowerFar = poseFactory.of(12.0, 48.5, 180.0)
    private val flowerClose = poseFactory.of(91.5, 12.25, 270.0)
    private val park = poseFactory.of(16.0, 11.0, 270.0)
    private val control1 = poseFactory.of(52.5, 60.0, 0.0) // Start to flower
    private val control2 = poseFactory.of(24.0, 12.0, 0.0) // Far flower to close flower
    private val control3 = poseFactory.of(96.0, 48.0, 0.0)
    private val control4 = poseFactory.of(12.0, 48.0, 0.0) // Far flower to park

    // Paths
    private fun startToFlowerFar() = curve(start, control1, flowerFar).linear(start, flowerFar)
    private fun flowerFarToFlowerClose() = curve(flowerFar, control2, control3, flowerClose).linear(flowerFar, flowerClose)
    private fun flowerCloseToPark() = curve(flowerClose, control4, park).linear(flowerClose, park)

    // Flower wiggle
    private fun flowerFarWiggle1() = line(flowerFar, flowerFar + poseFactory.of(flowerWiggleDistance, 0.0, 0.0)).constant(flowerFar)
    private fun flowerFarWiggle2() = line(flowerFar + poseFactory.of(flowerWiggleDistance, 0.0, 0.0), flowerFar).constant(flowerFar)
    private fun flowerFarWiggle() = path(flowerFarWiggle1(), flowerFarWiggle2())

    private fun flowerCloseWiggle1() = line(flowerClose, flowerClose + poseFactory.of(0.0, flowerWiggleDistance, 0.0)).constant(flowerClose)
    private fun flowerCloseWiggle2() = line(flowerClose + poseFactory.of(0.0, flowerWiggleDistance, 0.0), flowerClose).constant(flowerClose)
    private fun flowerCloseWiggle() = path(flowerCloseWiggle1(), flowerCloseWiggle2())

    // Autonomous routine
    fun autoRoutine(): Command = sequential(
        waitForHiveTip(),
        shoot(),
        parallel(
            sequential(
                waitMs(750.0),
                instant { flowerRamp?.down() },
                instant { intake?.setPower(1.0) }
            ),
            follow(follower, startToFlowerFar())
        ),
        // Wait for pollen
        waitMs(500.0),
        // Repeat as needed
        follow(follower, flowerFarWiggle()),
        waitMs(250.0),
        follow(follower, flowerFarWiggle()),
        waitMs(250.0),
        follow(follower, flowerFarWiggle()),
        // Wait a second for intake
        waitMs(500.0),
        shoot(),
        follow(follower, flowerFarToFlowerClose()),
        // Wait for pollen
        waitMs(250.0),
        // Repeat as needed
        follow(follower, flowerCloseWiggle()),
        waitMs(250.0),
        follow(follower, flowerCloseWiggle()),
        waitMs(250.0),
        follow(follower, flowerCloseWiggle()),
        // Go to park
        parallel(
            sequential(
                waitMs(1000.0),
                instant { flowerRamp?.up() },
                instant { intake?.setPower(0.0) }
            ),
            follow(follower, flowerCloseToPark())
        ),
        shoot()
    )

    override fun init() {
        for (hub in allHubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }

        TransferData.reset()
        Scheduler.reset()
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
        turretCamera =
            Camera(hardwareMap, processors = arrayOf(AprilTag().processor)).apply { init() }

        releaseServo?.close()
        flowerRamp?.up()
    }

    override fun start() {
        schedule(autoRoutine())
        transfer?.setPower(PioneerConstants.Transfer.LOAD_POWER) // Enable transfer
    }

    override fun loop() {
        for (hub in allHubs) {
            hub.clearBulkCache()
        }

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
        updateHiveVision()

        // Aim at hive
        // Pedro uses +x as 0 degrees, aiming uses +y as 0 degrees (both counter-clockwise positive)
        val robotPose = follower.pose().toPioneerPose()
        val aimPose = robotPose.copy(theta = robotPose.theta - Math.PI / 2)
        turret?.aimAtHive(aimPose)
        flywheel?.shootAtHive(aimPose)

        // Execute scheduler routine
        Scheduler.execute()

        telemetry.addData("x", follower.pose().x())
        telemetry.addData("y", follower.pose().y())
        telemetry.addData("heading", follower.pose().heading())
        telemetry.addData("Hive Tipped", hiveIsTipped())

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint())
            telemetry.addData("Path number", follower.pathIndex())
        }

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

    // Hive vision
    private fun updateHiveVision() {
        val detections = turretCamera?.getProcessor<AprilTagProcessor>()?.detections ?: return
        for (detection in detections) {
            if (detection is AprilTagClusterDetection) {
//                if (!detection.metadata.name.contains("SCORING")) continue // Check the other clusters
                tippedDetections.addLast(detection.ftcPose.pitch > -20.0)
                telemetry.addData("Pitch", detection.ftcPose.pitch)
                lastDetectionTime = System.nanoTime()
                while (tippedDetections.size > detectionWindow) tippedDetections.removeFirst()
                break
            }
        }
    }

    // Is the hive in a scorable position?
    private fun hiveIsTipped(): Boolean {
        if ((System.nanoTime() - lastDetectionTime) > 1e9) return false // too long since last detection (1s)
        if (tippedDetections.size < minDetections) return false // not enough data, not tipped
        return tippedDetections.count { it } > tippedDetections.size / 2 // majority wins
    }

    // Pedro ivy commands
    private fun waitForHiveTip(): Command = sequential(
        waitMs(minAimTimeMs),
        race(
            waitUntil { hiveIsTipped() },
            waitMs(hiveTimeoutMs) // Fallback so a missed tag doesn't stall the whole auto
        )
    )

    private fun shoot(): Command = sequential(
        instant { transfer?.setPower(0.0) },
        instant { releaseServo?.open() }, // Release shooter servo
        waitMs(PioneerConstants.Turret.RELEASE_TIME_TORQUE.toDouble()), // Wait for servo
        instant { transfer?.setPower(PioneerConstants.Transfer.SHOOT_POWER) },
        waitMs(750.0), // Wait for shooter
        instant { releaseServo?.close() }, // Close shooter servo
        instant { transfer?.setPower(PioneerConstants.Transfer.LOAD_POWER) }
    )
}
