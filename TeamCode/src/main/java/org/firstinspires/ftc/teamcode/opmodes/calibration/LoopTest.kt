package org.firstinspires.ftc.teamcode.opmodes.calibration

import com.acmerobotics.dashboard.FtcDashboard
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingDcMotorEx
import org.firstinspires.ftc.teamcode.helpers.Toggle

@TeleOp(name="Loop Time Test", group="calibration")
class LoopTest : OpMode() {
    lateinit var motor: DcMotorEx
    lateinit var cachingMotor: CachingDcMotorEx
    val reads
        get() = gamepad1.left_bumper
    val writes
        get() = gamepad1.right_bumper

    val timer = ElapsedTime()
    val dash = FtcDashboard.getInstance()

    val cachingToggle = Toggle(false)

    override fun init() {
        motor = hardwareMap.get(DcMotorEx::class.java, "driveLF")
        cachingMotor = CachingDcMotorEx(motor)
    }

    override fun loop() {

        cachingToggle.toggle(gamepad1.square)

        val startTime = timer.milliseconds()
        if (reads) {
            if (cachingToggle.state) cachingMotor.velocity else motor.velocity
        }
        if (writes) {
            if (cachingToggle.state) cachingMotor.velocity = 0.0 else motor.velocity = 0.0
        }
        val dt = timer.milliseconds() - startTime

        dash.telemetry.addData("Caching", cachingToggle.state)
        dash.telemetry.addData("Reading", reads)
        dash.telemetry.addData("Writing", writes)
        dash.telemetry.addData("dt", dt)
        dash.telemetry.update()
    }
}