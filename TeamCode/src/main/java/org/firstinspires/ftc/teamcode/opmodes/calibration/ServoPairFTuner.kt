package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.Constants.Turret
import org.firstinspires.ftc.teamcode.hardware.CRServoPair
import org.firstinspires.ftc.teamcode.helpers.Chrono

@TeleOp
class ServoPairFTuner: OpMode() {
    lateinit var servoPair: CRServoPair

    override fun init() {
        servoPair = CRServoPair(hardwareMap, "turretServo1", "turretServo2", "transfer", true, pidConstants = arrayOf(Turret.kP, Turret.kI, Turret.kD)).apply { init() }
    }

    override fun loop() {
        if (gamepad1.left_trigger > 0.01) {
            servoPair.setPower(-gamepad1.left_trigger.toDouble() / 10.0)
        } else {
            servoPair.setPower(gamepad1.right_trigger.toDouble() / 10.0)
        }
        telemetry.addData("Power +", gamepad1.right_trigger.toDouble() / 10.0)
        telemetry.addData("Power -", gamepad1.left_trigger.toDouble() / 10.0)
        telemetry.update()
    }
}