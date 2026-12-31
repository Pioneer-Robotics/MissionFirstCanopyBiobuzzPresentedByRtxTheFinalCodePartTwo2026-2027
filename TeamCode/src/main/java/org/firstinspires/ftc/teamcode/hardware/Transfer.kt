package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingDcMotorEx

class Transfer(
    private val hardwareMap: HardwareMap,
    private val motorName: String = Constants.HardwareNames.TRANSFER
) : HardwareComponent {
    private lateinit var motor: CachingDcMotorEx

    override fun init() {
        motor = CachingDcMotorEx(hardwareMap.get(DcMotorEx::class.java, motorName))

        motor.direction = DcMotorSimple.Direction.FORWARD
        motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    }

    fun setPower(power: Double) {
        motor.velocity = power * 2600
    }

    fun getPower(): Double = motor.power
}
