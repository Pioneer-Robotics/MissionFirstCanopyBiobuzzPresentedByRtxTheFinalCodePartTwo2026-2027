package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingServo

class ReleaseServo(
    private val hardwareMap: HardwareMap,
    private val servoName: String = Constants.HardwareNames.RELEASE_SERVO
) : HardwareComponent {

    private lateinit var servo: CachingServo

    override fun init() {
        servo = CachingServo(hardwareMap.get(Servo::class.java, servoName))
    }

    fun open() {
        servo.position = Constants.ServoPositions.RELEASE_OPEN
    }

    fun close() {
        servo.position = Constants.ServoPositions.RELEASE_CLOSE
    }
}
