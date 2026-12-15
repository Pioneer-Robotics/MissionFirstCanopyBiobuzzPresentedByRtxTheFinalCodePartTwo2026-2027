package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.opmodes.BaseOpMode

@TeleOp(name = "Flywheel Regression", group = "Calibration")
class FlywheelRegressionSimple : BaseOpMode(BotType.COMP_BOT) {
    private var vel = 0.0
    private var state = 0
    private var preShootTimeout = ElapsedTime()
    private var shooting = false
    private var velocities = mutableListOf<Double>()

    override fun onInit() {
        telemetry.addLine("Move shooter to center of tile directly in front of hive, then press START")
        telemetry.update()
    }

    override fun onLoop() {
        when (state) {
            0 -> {
                if (gamepad1.rightBumperWasPressed())   vel += 50.0
                if (gamepad1.leftBumperWasPressed())    vel -= 50.0
                bot.flywheel?.setVelocity(vel)
                telemetry.addData("Flywheel Velocity Target", vel)
                telemetry.addData("Flywheel Velocity Actual", bot.flywheel?.getVelocity())
                telemetry.addLine("Press CIRCLE to shoot")
                telemetry.addLine("Press CROSS to continue")
                handleShoot()
                if (gamepad1.crossWasPressed()) {
//                    velocities.add(vel)
                    state += 1
                }
            }
            1 -> {
                telemetry.addLine("Move shooter one tile back")
                if (gamepad1.rightBumperWasPressed())   vel += 50.0
                if (gamepad1.leftBumperWasPressed())    vel -= 50.0
                bot.flywheel?.setVelocity(vel)
                telemetry.addData("Flywheel Velocity Target", vel)
                telemetry.addData("Flywheel Velocity Actual", bot.flywheel?.getVelocity())
                telemetry.addLine("Press CIRCLE to shoot")
                telemetry.addLine("Press CROSS to continue")
                handleShoot()
                if (gamepad1.crossWasPressed()) {
                    velocities.add(vel)
                    state += 1
                }
            }
            2 -> {
                telemetry.addLine("Move shooter one tile left")
                if (gamepad1.rightBumperWasPressed())   vel += 50.0
                if (gamepad1.leftBumperWasPressed())    vel -= 50.0
                bot.flywheel?.setVelocity(vel)
                telemetry.addData("Flywheel Velocity Target", vel)
                telemetry.addData("Flywheel Velocity Actual", bot.flywheel?.getVelocity())
                telemetry.addLine("Press CIRCLE to shoot")
                telemetry.addLine("Press CROSS to continue")
                handleShoot()
                if (gamepad1.crossWasPressed()) {
                    velocities.add(vel)
                    state += 1
                }
            }
            3 -> {
                telemetry.addLine("Move shooter one tile left")
                if (gamepad1.rightBumperWasPressed())   vel += 50.0
                if (gamepad1.leftBumperWasPressed())    vel -= 50.0
                bot.flywheel?.setVelocity(vel)
                telemetry.addData("Flywheel Velocity Target", vel)
                telemetry.addData("Flywheel Velocity Actual", bot.flywheel?.getVelocity())
                telemetry.addLine("Press CIRCLE to shoot")
                telemetry.addLine("Press CROSS to continue")
                handleShoot()
                if (gamepad1.crossWasPressed()) {
                    velocities.add(vel)
                    state += 1
                }
            }
            4 -> {
                // Distances (in)
                val distances = listOf(48.0, 53.666, 67.882)
                val model = SimpleLinearRegression(distances, velocities)
                telemetry.addLine("Equation: y = ${"%.2f".format(model.slope)}x + ${"%.2f".format(model.intercept)}")
                telemetry.update()
            }
        }
        telemetry.addData("State", state)
        telemetry.update()
    }

    private fun handleShoot() {
        // Shoot was triggered
        if (gamepad1.circleWasPressed()) {
            preShootTimeout.reset()
            shooting = true
        }

        if (shooting) {
            bot.releaseServo?.open()
            if (preShootTimeout.milliseconds() > Constants.Turret.RELEASE_TIME_TORQUE) {
                bot.transfer?.setPower(Constants.Transfer.SHOOT_POWER)
            }
            if (preShootTimeout.milliseconds() > Constants.Turret.RELEASE_TIME_TORQUE + 1500) {
                shooting = false
                bot.transfer?.setPower(0.0)
                bot.releaseServo?.close()
            }
        }
    }
}

class SimpleLinearRegression(x: List<Double>, y: List<Double>) {
    val slope: Double
    val intercept: Double

    init {
        require(x.size == y.size && x.isNotEmpty()) { "Lists must be non-empty and of equal size." }

        val meanX = x.average()
        val meanY = y.average()

        var numerator = 0.0
        var denominator = 0.0

        for (i in x.indices) {
            val dx = x[i] - meanX
            val dy = y[i] - meanY
            numerator += dx * dy
            denominator += dx * dx
        }

        slope = numerator / denominator
        intercept = meanY - slope * meanX
    }

    fun predict(xValue: Double): Double = slope * xValue + intercept
}
