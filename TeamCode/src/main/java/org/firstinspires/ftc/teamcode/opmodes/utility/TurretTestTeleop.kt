package org.firstinspires.ftc.teamcode.opmodes.utility

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.hardware.Turret

@TeleOp
class TurretTestTeleop : OpMode() {

    private lateinit var turret: Turret

    override fun init() {
        turret = Turret(hardwareMap).apply { init() }
    }

    override fun loop() {
        val change = (gamepad1.right_trigger - gamepad1.left_trigger) * (if (gamepad1.dpad_down) 0.5 else 1.0)
        turret.setPower(change)

        telemetry.addData("Power", change)
        telemetry.addData("RPM", turret.getRPM())
        telemetry.update()
    }
}