package org.firstinspires.ftc.teamcode.opmodes.utility

import com.acmerobotics.dashboard.FtcDashboard
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.hardware.DualFlywheel
import org.firstinspires.ftc.teamcode.hardware.Transfer
import org.firstinspires.ftc.teamcode.helpers.Chrono
import org.firstinspires.ftc.teamcode.helpers.FileLogger
import org.firstinspires.ftc.teamcode.helpers.Toggle
import org.firstinspires.ftc.teamcode.helpers.next

@TeleOp(name = "Double Flywheel Test", group = "Utility")
class DoubleFlywheelTest : OpMode() {

    private lateinit var flywheel: DualFlywheel
    private lateinit var transfer: Transfer

    val dashboardTelemetry = FtcDashboard.getInstance().telemetry
    var targetVelocity = 0.0
    var transferPower = 0.5

    var flywheelToggle: Toggle = Toggle(false)
    var transferToggle: Toggle = Toggle(false)

    val chrono = Chrono()

    enum class TelemetryPage {
        BASIC,
        CONTROLS,
        INFO,
        ALL
    }

    var telemetryPage = TelemetryPage.BASIC

    val timer = ElapsedTime()
    var spinupTime = 0.0
    var launched = false

    override fun init() {
        flywheel = DualFlywheel(hardwareMap).apply { init() }
        transfer = Transfer(hardwareMap).apply { init() }
        chrono.reset()
    }

    override fun loop() {
        val t = System.nanoTime()

        val speedMulti = if (gamepad1.right_bumper) {
            5.0
        } else if (gamepad1.left_bumper) {
            0.2
        } else {
            1.0
        }

        if (gamepad1.dpadUpWasPressed()) {
            targetVelocity += 50 * speedMulti
        }

        if (gamepad1.dpadDownWasPressed()) {
            targetVelocity -= 50 * speedMulti
        }

        if (gamepad1.crossWasPressed()) {
            targetVelocity = 0.0
            flywheel.setVelocity(0.0)
        }

        flywheelToggle.toggle(gamepad1.square)

        transferToggle.toggle(gamepad1.dpadRightWasPressed())

        if (gamepad1.leftStickButtonWasPressed()) {
            transferPower -= 0.1
        }
        if (gamepad1.rightStickButtonWasPressed()) {
            transferPower += 0.1
        }

        val transferPower = if (gamepad1.dpad_left) -transferPower else transferPower
        if (transferToggle.state) {
            transfer.setPower(transferPower)
        } else {
            transfer.setPower(0.0)
        }

        flywheel.update(chrono.dt)

        if (flywheelToggle.state) {
            flywheel.setVelocity(targetVelocity)
        } else {
            flywheel.setVelocity(0.0)
        }

        val currents = flywheel.getCurrents()

        FileLogger.info("Flywheel Velocity", "${flywheel.getVelocity()}")

        if (gamepad1.circleWasPressed()) {
            telemetryPage = telemetryPage.next()
        }

        val runtime = Runtime.getRuntime()
        val memTot = runtime.totalMemory()
        val memUsed = memTot - runtime.freeMemory()

        val dt = (System.nanoTime() - t).toDouble() / 1000000.0

        if (flywheel.getVelocity() < targetVelocity - 70) {
            launched = true
            timer.reset()
        }

        if (flywheel.getVelocity() > targetVelocity && launched) {
            spinupTime = timer.milliseconds()
            launched = false
        }

        when (telemetryPage) {
            TelemetryPage.BASIC -> {
                telemetry.addData("Running", flywheelToggle.state)
                telemetry.addData("Velocity", flywheel.getVelocity())
                telemetry.addData("Target Velocity", targetVelocity)
                telemetry.addData("Power", flywheel.getPower())
                telemetry.addData("Transfer Power", transfer.getPower())
                telemetry.addLine("Press CIRCLE (Page 1/4)")
            }

            TelemetryPage.CONTROLS -> {
                telemetry.addLine("Press DPAD_UP to increase target velocity/power")
                telemetry.addLine("Press DPAD_DOWN to decrease target velocity/power")
                telemetry.addLine("Press SQUARE to start/stop flywheel")
                telemetry.addLine("Press DPAD_RIGHT to toggle transfer")
                telemetry.addLine("Press DPAD_LEFT to reverse transfer")
                telemetry.addLine("Press LEFT/RIGHT_STICK_BUTTON to decrease/increase transfer speed")

                telemetry.addLine("Press CIRCLE (Page 2/4)")
            }

            TelemetryPage.INFO -> {
                telemetry.addData("Running", flywheelToggle.state)
                telemetry.addData("Velocity", flywheel.getVelocity())
                telemetry.addData("Target Velocity", targetVelocity)
                telemetry.addData("F Power", targetVelocity * flywheel.F)
                telemetry.addData("Other Power", flywheel.getPower() - targetVelocity * flywheel.F)
                telemetry.addData("Transfer Power", transfer.getPower())
                telemetry.addData("Spinup Time", spinupTime)
                telemetry.addData("Current 1", currents.first)
                telemetry.addData("Current 2", currents.second)

                telemetry.addData("Loop dt", chrono.peek())
                telemetry.addData("Used memory", memUsed)
                telemetry.addData("Total memory", memTot)

                telemetry.addLine("Press CIRCLE (Page 3/4)")
            }

            TelemetryPage.ALL -> {
                telemetry.addData("Running", flywheelToggle.state)
                telemetry.addData("Velocity", flywheel.getVelocity())
                telemetry.addData("Target Velocity", targetVelocity)
                telemetry.addData("Transfer Power", transfer.getPower())
                telemetry.addData("Spinup Time", spinupTime)
                telemetry.addData("Current 1", currents.first)
                telemetry.addData("Current 2", currents.second)

                telemetry.addData("Loop dt", chrono.peek())
                telemetry.addData("Used memory", memUsed)
                telemetry.addData("Total memory", memTot)

                telemetry.addLine("Press DPAD_UP to increase target velocity/power")
                telemetry.addLine("Press DPAD_DOWN to decrease target velocity/power")
                telemetry.addLine("Press SQUARE to start/stop flywheel")
                telemetry.addLine("Press DPAD_RIGHT to toggle transfer")
                telemetry.addLine("Press DPAD_LEFT to reverse transfer")
                telemetry.addLine("Press LEFT/RIGHT_STICK_BUTTON to decrease/increase transfer speed")

                telemetry.addLine("Press CIRCLE (Page 4/4)")
            }
        }

        telemetry.update()

        dashboardTelemetry.addData("Velocity", flywheel.getVelocity())
        dashboardTelemetry.addData("Target Velocity", targetVelocity)
        dashboardTelemetry.addData("Current 1", currents.first)
        dashboardTelemetry.addData("Current 2", currents.second)
        dashboardTelemetry.addData("Loop dt", chrono.peek())
        dashboardTelemetry.addData("Used memory", memUsed)
        dashboardTelemetry.update()
    }

    override fun stop() {
        FileLogger.flush()
    }
}
