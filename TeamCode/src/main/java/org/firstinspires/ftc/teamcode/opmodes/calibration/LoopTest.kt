package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.acmerobotics.dashboard.FtcDashboard
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.util.ElapsedTime

@TeleOp(name="Loop Time Test", group="calibration")
class LoopTest : OpMode() {
    lateinit var motor: DcMotorEx
    val reads
        get() = gamepad1.left_bumper
    val writes
        get() = gamepad1.right_bumper

    val timer = ElapsedTime()
    val dash = FtcDashboard.getInstance()

    override fun init() {
        motor = hardwareMap.get(DcMotorEx::class.java, "driveLF")
    }

    override fun loop() {
        val startTime = timer.milliseconds()
        if (reads) {
            motor.velocity
        }
        if (writes) {
            motor.velocity = 0.0
        }
        val dt = timer.milliseconds() - startTime
        dash.telemetry.addData("Reads", reads)
        dash.telemetry.addData("Writes", writes)
        dash.telemetry.addData("dt", dt)
        dash.telemetry.update()
    }
}