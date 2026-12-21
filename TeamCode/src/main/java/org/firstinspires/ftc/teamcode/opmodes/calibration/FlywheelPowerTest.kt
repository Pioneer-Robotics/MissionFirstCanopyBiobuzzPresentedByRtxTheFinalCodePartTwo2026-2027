package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.acmerobotics.dashboard.FtcDashboard
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.teamcode.Constants

@TeleOp()
class FlywheelPowerTest : OpMode() {
    private lateinit var motor1: DcMotorEx
    private lateinit var motor2: DcMotorEx
    val dashboardTelemetry = FtcDashboard.getInstance().telemetry

    var power = 0.0

    override fun init() {
        motor1 = hardwareMap.get(DcMotorEx::class.java, Constants.HardwareNames.FLYWHEEL1)
        motor2 = hardwareMap.get(DcMotorEx::class.java, Constants.HardwareNames.FLYWHEEL2)

        // Set up motors
        motor1.direction = DcMotorSimple.Direction.REVERSE
        motor2.direction = DcMotorSimple.Direction.FORWARD

//        motor1.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
//        motor2.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
//        motor1.mode = DcMotor.RunMode.RUN_USING_ENCODER
//        motor2.mode = DcMotor.RunMode.RUN_USING_ENCODER

        motor1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        motor2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
    }

    override fun loop() {
        motor1.power = power
        //motor2.power = -power

        if (gamepad1.squareWasPressed()) {
            power = gamepad1.left_stick_y.toDouble()
        }

        telemetry.addData("Given Power", power)
        telemetry.addData("Motor1 Vel", motor1.velocity)
        telemetry.addData("Motor2 Vel", motor2.velocity)
        telemetry.addData("Left stick Y", gamepad1.left_stick_y)
        telemetry.update()

        dashboardTelemetry.addData("Given Power", power)
        dashboardTelemetry.addData("Motor1 Vel", motor1.velocity)
        dashboardTelemetry.addData("Motor2 Vel", motor2.velocity)
        dashboardTelemetry.update()
    }

}