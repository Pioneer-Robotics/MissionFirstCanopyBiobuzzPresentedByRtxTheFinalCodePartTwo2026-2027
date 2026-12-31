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
    lateinit var cachingMotor: CachingDcMotorEx
    val reads
        get() = gamepad1.left_bumper
    val writes
        get() = gamepad1.right_bumper

    val timer = ElapsedTime()
    val dash = FtcDashboard.getInstance()

    override fun init() {
        cachingMotor = CachingDcMotorEx(hardwareMap.get(DcMotorEx::class.java, "driveLF"))

        cachingMotor.perVelocityCacheTol = 5.0
        cachingMotor.absVelocityCacheTol = 0.05
    }

    override fun loop() {

        if (gamepad1.squareWasPressed()) {
            cachingMotor.cacheMode = when (cachingMotor.cacheMode) {
                CachingDcMotorEx.CacheMode.OFF -> { CachingDcMotorEx.CacheMode.ABSOLUTE }
                CachingDcMotorEx.CacheMode.ABSOLUTE -> { CachingDcMotorEx.CacheMode.PERCENT }
                CachingDcMotorEx.CacheMode.PERCENT -> { CachingDcMotorEx.CacheMode.OFF }
            }
        }

        val startTime = timer.milliseconds()

        if (reads) { cachingMotor.velocity }
        if (writes) { cachingMotor.velocity = gamepad1.left_trigger.toDouble() }

        val dt = timer.milliseconds() - startTime

        when (cachingMotor.cacheMode) {
            CachingDcMotorEx.CacheMode.OFF -> { dash.telemetry.addData("Caching Mode", "OFF") }
            CachingDcMotorEx.CacheMode.ABSOLUTE -> { dash.telemetry.addData("Caching Mode", "ABSOLUTE") }
            CachingDcMotorEx.CacheMode.PERCENT -> { dash.telemetry.addData("Caching Mode", "PERCENT") }
        }
        dash.telemetry.addData("Reading", reads)
        dash.telemetry.addData("Writing", writes)
        dash.telemetry.addData("dt", dt)
        dash.telemetry.update()
    }
}