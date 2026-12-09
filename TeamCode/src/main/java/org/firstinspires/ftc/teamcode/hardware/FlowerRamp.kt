package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.Constants

class FlowerRamp(
    private val hardwareMap: HardwareMap,
    private val servoName1: String = Constants.HardwareNames.FLOWER_SERVO_1,
    private val servoName2: String = Constants.HardwareNames.FLOWER_SERVO_2
) : HardwareComponent {

    private lateinit var servoPair: ServoPair

    override fun init() {
        servoPair = ServoPair(
            hardwareMap,
            servoName1,
            servoName2,
            Pair(Constants.ServoPositions.FLOWER_UP_1, Constants.ServoPositions.FLOWER_DOWN_1),
            Pair(Constants.ServoPositions.FLOWER_UP_2, Constants.ServoPositions.FLOWER_DOWN_2)
        ).apply { init() }
    }

    fun down() {
        servoPair.position = 1.0
    }

    fun up() {
        servoPair.position = 0.0
    }
}