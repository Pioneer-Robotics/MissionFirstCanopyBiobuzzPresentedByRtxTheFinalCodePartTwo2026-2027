package org.firstinspires.ftc.teamcode.opmodes.auto

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

class MecanumDriveKT {
    var m1: DcMotorEx
    var m2: DcMotorEx
    var m3: DcMotorEx
    var m4: DcMotorEx
    var turret: DcMotorEx
    var spin: DcMotorEx
    var imu: IMU

    @JvmField
    var isNorthMode: Boolean = false

    @JvmField
    var isTestMode: Boolean = false



    constructor(hardwareMap: HardwareMap) {
        m1 = hardwareMap.get(DcMotorEx::class.java, "driveLB")
        m2 = hardwareMap.get(DcMotorEx::class.java, "driveLF")
        m3 = hardwareMap.get(DcMotorEx::class.java, "driveRF")
        m4 = hardwareMap.get(DcMotorEx::class.java, "driveRB")
        turret = hardwareMap.get(DcMotorEx::class.java, "flywheel")
        spin = hardwareMap.get(DcMotorEx::class.java, "turretMotor")
        m1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        m2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        m3.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        m4.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        m1.direction = DcMotorSimple.Direction.REVERSE
        m2.direction = DcMotorSimple.Direction.REVERSE
        imu = hardwareMap.get(IMU::class.java, "imu")
        val orientationOnRobot = RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.UP,
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        )
        imu.initialize(IMU.Parameters(orientationOnRobot))
        imu.resetYaw()
    }

    fun SetTestMode(TestMode: Boolean)
    {
        isTestMode = TestMode
    }
    fun SetNorthMode(northMode: Boolean) {
        isNorthMode = northMode
    }
    fun turret(power: Double) {
        turret.setVelocity(power * 2000)
    }

    fun spin(power: Double) {
        spin.setVelocity(power * 2000)
    }
    fun ResetYaw() {
        imu.resetYaw()
    }

    fun drive(pyParam: Double, pxParam: Double, paParam: Double) {
        val heading: Double = imu.robotYawPitchRollAngles.getYaw(AngleUnit.RADIANS)
        var px: Double = pxParam
        var py: Double = pyParam
        var pa: Double = paParam
        if (isNorthMode) {
            val apx: Double = px * cos(-heading) - py * sin(-heading)
            py = px * sin(-heading) + py * cos(-heading)
            px = apx
        }

        if (abs(pa) < 0.05) {
            pa = 0.0
        }

        var p1 = -px + py - pa
        var p2 = px + py - pa
        var p3 = -px + py + pa
        var p4 = px + py + pa
        var max = max(1.0, abs(p1))
        max = max(max, abs(p2))
        max = max(max, abs(p3))
        max = max(max, abs(p4))
        p1 /= max
        p2 /= max
        p3 /= max
        p4 /= max
        setMotorPowers(p2, p3, p1, p4)
    }

    fun setMotorPowers(fl: Double, fr: Double, bl: Double, br: Double) {
        m1.velocity = bl * 2500
        m2.velocity = fl * 2500
        m3.velocity = fr * 2500
        m4.velocity = br * 2500
    }
}
