package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.acmerobotics.dashboard.FtcDashboard
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import kotlin.time.DurationUnit
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.Turret
import org.firstinspires.ftc.teamcode.helpers.Chrono

@TeleOp(name = "Turret PID", group = "Calibration")
class TurretPID : OpMode() {
    lateinit var turret: Turret
    val chrono = Chrono(false, units = DurationUnit.MILLISECONDS)
    var target = 0.0
    private lateinit var dummyMotor: DcMotorEx

    override fun init() {
        turret = Turret(hardwareMap).apply { init() }

        dummyMotor = hardwareMap.get(DcMotorEx::class.java, Constants.HardwareNames.INTAKE)
        dummyMotor.direction = DcMotorSimple.Direction.REVERSE
    }

    override fun loop() {
        chrono.update()
        turret.update(chrono.dt)
        if (gamepad1.circle) {
            target = 90.0
        } else {
            target = 0.0
        }
        turret.gotoAngle(target)

        FtcDashboard.getInstance().telemetry.addData("Turret Angle", turret.getAngle())
        FtcDashboard.getInstance().telemetry.addData("Target Angle", target)
        FtcDashboard.getInstance().telemetry.addData("Power", turret.getPower())
        FtcDashboard.getInstance().telemetry.addData("Turret kP", Constants.Turret.kP)
        FtcDashboard.getInstance().telemetry.addData("Turret kI", Constants.Turret.kI)
        FtcDashboard.getInstance().telemetry.addData("Turret kD", Constants.Turret.kD)
        FtcDashboard.getInstance().telemetry.addData("Turret kF", Constants.Turret.kF)
        FtcDashboard.getInstance().telemetry.addData("dt", chrono.dt)
        FtcDashboard.getInstance().telemetry.update()

        Thread.sleep(40)
    }
}
