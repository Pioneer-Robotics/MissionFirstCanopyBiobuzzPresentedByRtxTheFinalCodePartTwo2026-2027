package org.firstinspires.ftc.teamcode.opmodes.teleop

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.general.AllianceColor
import org.firstinspires.ftc.teamcode.helpers.FileLogger
import org.firstinspires.ftc.teamcode.helpers.MathUtils
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.helpers.ShotSolver
import org.firstinspires.ftc.teamcode.helpers.Toggle
import org.firstinspires.ftc.teamcode.helpers.TransferData
import org.firstinspires.ftc.teamcode.helpers.next
import org.firstinspires.ftc.teamcode.opmodes.BaseOpMode
import org.firstinspires.ftc.teamcode.opmodes.teleop.driverProfiles.ControlProfile
import org.firstinspires.ftc.teamcode.opmodes.teleop.driverProfiles.SoloControlProfile
import org.firstinspires.ftc.teamcode.prism.Color

@TeleOp(name = "Teleop", group = "Teleop")
class Teleop : BaseOpMode(BotType.COMP_BOT) {
    private val allianceToggle = Toggle(false)
    private var changedAllianceColor = false
    private lateinit var controls: ControlProfile
    private val dashboard: FtcDashboard = FtcDashboard.getInstance()

    var drivePower = Constants.Drive.DEFAULT_POWER
    var autoStop = false
    var shooting = false
    var prepShooting = false

//    var cameraAiming = false
    var manualFlywheelVelocity = 1450.0
    var manualTurretTarget = 0.0
//    var errorDegrees: Double? = 0.0

    var preShootTimeout = ElapsedTime()

    // Toggles
    val fieldCentricToggle = Toggle(true)
    val flowerToggle = Toggle(false)
    val flywheelToggle = Toggle(false)
    val autoFlywheelToggle = Toggle(true)
    val autoTrack = Toggle(true)

    override fun onInit() {
        controls = SoloControlProfile(gamepad1, gamepad2)
    }

    override fun onInitLoop() {
        allianceToggle.toggle(gamepad1.touchpad)
        if (allianceToggle.justChanged) {
            changedAllianceColor = true
            bot.allianceColor = bot.allianceColor.next()
            bot.led?.setColor(
                when (bot.allianceColor) {
                    AllianceColor.RED -> Color.RED
                    AllianceColor.BLUE -> Color.BLUE
                    AllianceColor.NEUTRAL -> Color.PURPLE
                },
                0,
                23
            )
        }
        telemetry.addData("Alliance Color", bot.allianceColor)
        telemetry.update()
    }

    override fun onStart() {
        if (!changedAllianceColor) bot.allianceColor = TransferData.allianceColor
    }

    override fun onLoop() {
        recordTime("User: Drive") {
            updateDrivePower()
            updateFieldCentric()
            drive()
        }
        updateAutoStop()
        recordTime("User: Intake") { handleIntake() }
        recordTime("User: Transfer") { handleTransfer() }
        recordTime("User: Reset Odo") { handleResetOdo() }
        recordTime("User: Flower Ramp") { handleFlowerRamp() }
        recordTime("User: Flywheel") {
            updateFlywheelToggles()
            handleFlywheel()
        }
        recordTime("User: Turret") {
            updateTurretToggle()
            handleTurret()
        }
        recordTime("User: Shoot") { handleShoot() }
        recordTime("User: LED") { handleLED() }
        recordTime("User: Telemetry Data") { handleTelemetry() }
        recordTime("User: File Log") { handleFileLog() }
        recordTime("User: Dashboard") { handleDashboard() }
    }

    private fun drive() {
        var direction = Pose(controls.strafe.toDouble(), -controls.drive.toDouble())
        if (fieldCentricToggle.state) {
            val angle = atan2(direction.y, direction.x) - bot.pinpoint?.pose!!.theta
            val mag = direction.getLength()
            direction = Pose(mag * cos(angle), mag * sin(angle))
        }
        bot.mecanumBase?.setDrivePower(
            Pose(
                vx = if (abs(direction.x) > 0.05) direction.x else 0.0,
                vy = if (abs(direction.y) > 0.05) direction.y else 0.0,
                omega = if (abs(controls.turn.toDouble()) > 0.05) controls.turn.toDouble() else 0.0
            ),
            drivePower
        )
    }

    private fun updateDrivePower() {
        if (controls.incDrivePower) {
            drivePower += 0.1
        }
        if (controls.decDrivePower) {
            drivePower -= 0.1
        }
        drivePower = drivePower.coerceIn(0.1, 1.0)
    }

    private fun updateFieldCentric() {
        fieldCentricToggle.toggle(controls.toggleFieldCentric)
    }

    private fun updateAutoStop() {
        if (bot.breakBeam?.justDetected == true) {
            autoStop = true
        }
        if (controls.intakeReleased) {
            autoStop = false
        }
    }

    private fun handleIntake() {
        val intakePower = when {
            autoStop -> 0.0
            controls.intake -> Constants.Intake.INTAKE_POWER
            controls.reverseIntake -> Constants.Intake.REVERSE_POWER
            controls.reverseAll -> Constants.Intake.REVERSE_POWER
            else -> 0.0
        }
        bot.intake?.setPower(intakePower)
    }

    private fun handleTransfer() {
        val transferPower = when {
            shooting -> Constants.Transfer.SHOOT_POWER
            prepShooting -> 0.0
            autoStop -> 0.0
            controls.intake -> Constants.Transfer.LOAD_POWER
            controls.reverseAll -> Constants.Transfer.REVERSE_POWER
            else -> 0.0
        }
        bot.transfer?.setPower(transferPower)
    }

    private fun handleResetOdo() {
        if (controls.resetOdoBottomLeft) {
            bot.pinpoint?.reset(Constants.Misc.RESET_POSE_BL)
        } else if (controls.resetBottomRight) {
            bot.pinpoint?.reset(Constants.Misc.RESET_POSE_BR)
        } else if (controls.resetTopRight) {
            bot.pinpoint?.reset(Constants.Misc.RESET_POSE_TR)
        } else if (controls.resetTopLeft) {
            bot.pinpoint?.reset(Constants.Misc.RESET_POSE_TL)
        }

        if (controls.resetY) {
            bot.pinpoint?.reset(
                bot.pinpoint?.pose?.copy(
                    y = Constants.Misc.RESET_POSE_BL.y,
                    theta = Constants.Misc.RESET_POSE_BL.theta
                ) ?: Constants.Misc.RESET_POSE_BL
            )
        }
        if (controls.resetX) {
            bot.pinpoint?.reset(
                bot.pinpoint?.pose?.copy(
                    x = Constants.Misc.RESET_POSE_BL.x,
                    theta = Constants.Misc.RESET_POSE_BL.theta
                ) ?: Constants.Misc.RESET_POSE_BL
            )
        }
    }

    private fun handleFlowerRamp() {
        flowerToggle.toggle(controls.flowerRamp)

        if (flowerToggle.state) {
            bot.flowerRamp?.down()
        } else {
            bot.flowerRamp?.up()
        }
    }

    private fun updateFlywheelToggles() {
        flywheelToggle.toggle(controls.toggleFlywheel)
        autoFlywheelToggle.toggle(controls.toggleAutoFlywheel)
    }

    private fun handleFlywheel() {
        if (flywheelToggle.state) {
            bot.flywheel?.setVelocity(0.0)
        } else {
            if (autoFlywheelToggle.state) {
                bot.flywheel?.shootAtHive(bot.pinpoint?.pose!!)
            } else {
                if (controls.incManFlywheel) {
                    manualFlywheelVelocity += 25.0
                } else if (controls.decManFlywheel) {
                    manualFlywheelVelocity -= 25.0
                }
                bot.flywheel?.setVelocity(manualFlywheelVelocity)
            }
        }
    }

    private fun updateTurretToggle() {
        autoTrack.toggle(controls.toggleAutoTrack)
    }

    private fun handleTurret() {
        if (autoTrack.state) {
// Code if we want camera tracking, but for now odometry seems to work
//            val tagDetections = bot.camera?.getProcessor<AprilTagProcessor>()?.detections
//            val scorableClusters = tagDetections
//                ?.filterIsInstance<AprilTagClusterDetection>()
// //                ?.filter { cluster ->
// //                    cluster.metadata.name.startsWith(bot.allianceColor.name.take(1), true) &&
// //                            abs(cluster.ftcPose.roll) < 90.0
// //                }
//                ?.filter { cluster ->
//                    cluster.metadata.name.startsWith(bot.allianceColor.name.take(1), true)
//                }
//            var targetCluster = scorableClusters?.firstOrNull()
//
//            errorDegrees = targetCluster?.ftcPose?.bearing
//
//            if (errorDegrees != null) {
//                bot.turret?.gotoAngle(errorDegrees!! + (bot.pinpoint?.pose!!.theta))
//                cameraAiming = true
//            } else {
//                bot.turret?.aimAtHive(bot.pinpoint?.pose!!)
//                cameraAiming = false
//            }

            bot.turret?.aimAtHive(bot.pinpoint?.pose!!)
        } else {
            if (autoTrack.justChanged) {
                manualTurretTarget = bot.turret?.getAngle() ?: 0.0
            }
            val change = controls.incManTrack - controls.decManTrack
            manualTurretTarget += change * 3
            bot.turret?.gotoAngle(manualTurretTarget)
        }
    }

    private fun handleShoot() {
        // Shoot was triggered
        if (controls.shootTriggered) {
            preShootTimeout.reset()
        }

        if (controls.shoot) {
            bot.releaseServo?.open()

            if (preShootTimeout.milliseconds() > Constants.Turret.RELEASE_TIME_TORQUE) {
                shooting = true
                prepShooting = false
            } else {
                prepShooting = true
                shooting = false
            }
        } else {
            bot.releaseServo?.close()
            shooting = false
            prepShooting = false
        }
    }

    private fun handleLED() {
        if (bot.breakBeam?.state == true) {
            bot.led?.setColor(Color.GREEN)
        } else {
            bot.led?.setColor(
                when (bot.allianceColor) {
                    AllianceColor.RED -> Color.RED
                    AllianceColor.BLUE -> Color.BLUE
                    AllianceColor.NEUTRAL -> Color.PURPLE
                }
            )
        }
    }

    private fun handleTelemetry() {
        addTelemetryData("Drive Power", drivePower, Verbose.INFO)
        addTelemetryData("Pose", bot.pinpoint!!.pose, Verbose.DEBUG)
        addTelemetryData("Flywheel Target", manualFlywheelVelocity, Verbose.INFO)
        addTelemetryData("Flywheel Velocity", bot.flywheel?.getVelocity(), Verbose.INFO)
        addTelemetryData("Flywheel Velocity 1", bot.flywheel?.getVelocities()?.first, Verbose.INFO)
        addTelemetryData("Flywheel Velocity 2", bot.flywheel?.getVelocities()?.second, Verbose.INFO)
        addTelemetryData("Flywheel On", flywheelToggle.state, Verbose.INFO)
        addTelemetryData("r", bot.pinpoint!!.pose.distanceTo(ShotSolver.hive(bot.pinpoint!!.pose)), Verbose.INFO)
//        addTelemetryData("Camera Aiming", cameraAiming, Verbose.INFO)
        addTelemetryData("Turret angle", bot.turret?.getAngle(), Verbose.INFO)
        addTelemetryData("Turret target", (bot.turret?.targetAngle ?: 0.0), Verbose.INFO)
        addTelemetryData("Turret error", (bot.turret?.targetAngle ?: 0.0) - (bot.turret?.getAngle() ?: 0.0), Verbose.INFO)
//        addTelemetryData("Error Degrees", errorDegrees, Verbose.DEBUG)
        addTelemetryData("dt", dt, Verbose.INFO)

        addTelemetryData("Field Centric", fieldCentricToggle.state, Verbose.INFO)
        addTelemetryData("Velocity", "vx: %.2f, vy: %.2f".format(bot.pinpoint?.pose?.vx, bot.pinpoint?.pose?.vy), Verbose.DEBUG)
        addTelemetryData("Voltage", bot.batteryMonitor?.voltage, Verbose.INFO)
        addTelemetryData("Current Draw (mA)", bot.hubPower?.getCurrentDraw(), Verbose.INFO)
        addTelemetryData("Charged Used (mAh)", bot.hubPower?.getChargeUsed(), Verbose.INFO)
        addTelemetryData("Average Current Draw (mA)", bot.hubPower?.getAverageCurrent(), Verbose.DEBUG)
    }

    private fun handleFileLog() {
        FileLogger.info("Acceleration Y", "${bot.pinpoint?.pose?.ay}")
        FileLogger.info("Acceleration X", "${bot.pinpoint?.pose?.ax}")
        FileLogger.info("Acceleration R", "${bot.pinpoint?.pose?.alpha}")
        FileLogger.info("Theta", "${bot.pinpoint?.pose?.theta}")
    }

    private fun handleDashboard() {
//        FileLogger.info("Flywheel Velocity", bot.flywheel?.getVelocity().toString())
//        if (gamepad1.circle) {
//            FileLogger.flush()
//        }

        val packet = TelemetryPacket()
        packet.put("Flywheel Velocity", bot.flywheel?.getVelocity())
        packet.put("Turret error", MathUtils.wrap((bot.turret?.targetAngle ?: 0.0) - (bot.turret?.getAngle() ?: 0.0), Pair(-180.0, 180.0)))
//        packet.put("Flywheel Power", bot.flywheel?.motor1?.power)
        dashboard.sendTelemetryPacket(packet)
    }

}
