package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.math.abs
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingDcMotorEx
import org.firstinspires.ftc.teamcode.helpers.Pose

/**
 * Drives a four-motor mecanum drivetrain with encoder-ready motor setup.
 *
 * Call [init] once before movement commands. Use [setDrivePower] for robot-centric velocity
 * control, and [stop] to halt all motors.
 */
class MecanumBase(
    private val hardwareMap: HardwareMap,
    private val motorConfig: Map<String, DcMotorSimple.Direction> = Constants.Drive.MOTOR_CONFIG
) : HardwareComponent {
    private lateinit var motors: Map<String, CachingDcMotorEx>

    override fun init() {
        motors =
            motorConfig.mapValues { (name, direction) ->
                CachingDcMotorEx(hardwareMap.get(DcMotorEx::class.java, name)).apply {
                    configureMotor(direction)
                }
            }
    }

    private val leftFront get() = motors.getValue(Constants.HardwareNames.DRIVE_LEFT_FRONT)
    private val leftBack get() = motors.getValue(Constants.HardwareNames.DRIVE_LEFT_BACK)
    private val rightFront get() = motors.getValue(Constants.HardwareNames.DRIVE_RIGHT_FRONT)
    private val rightBack get() = motors.getValue(Constants.HardwareNames.DRIVE_RIGHT_BACK)

    private fun DcMotorEx.configureMotor(direction: DcMotorSimple.Direction) {
        mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
        mode = DcMotor.RunMode.RUN_USING_ENCODER
        zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        this.direction = direction
    }

    fun setZeroPowerBehavior(behavior: DcMotor.ZeroPowerBehavior) {
        motors.values.forEach { it.zeroPowerBehavior = behavior }
    }

    fun setMotorPowers(powers: List<Double>) {
        leftFront.power = powers[0]
        leftBack.power = powers[1]
        rightFront.power = powers[2]
        rightBack.power = powers[3]
    }

    fun getMotorPowers(): List<Double> = listOf(
        leftFront.power,
        leftBack.power,
        rightFront.power,
        rightBack.power
    )

    fun getMotorPositions(): List<Int> = listOf(
        leftFront.currentPosition,
        leftBack.currentPosition,
        rightFront.currentPosition,
        rightBack.currentPosition
    )

    /**
     * Drive using robot-centric coordinates: x=strafe, y=forward, rotation=turn
     */
    fun setDrivePower(
        pose: Pose,
        power: Double,
        maxMotorVelocityTps: Double
    ) {
        val motorPowers = calculateMotorPowers(pose)
        val maxPower = motorPowers.maxOf { abs(it) }.coerceAtLeast(1.0)
        val scale = power / maxPower

        motors.values.forEachIndexed { index, motor ->
            motor.velocity = motorPowers[index] * scale * maxMotorVelocityTps
        }
    }

    private fun calculateMotorPowers(pose: Pose): List<Double> {
        val leftFrontPower = pose.vy + pose.vx + pose.omega
        val leftBackPower = pose.vy - pose.vx + pose.omega
        val rightFrontPower = pose.vy - pose.vx - pose.omega
        val rightBackPower = pose.vy + pose.vx - pose.omega
        return listOf(leftFrontPower, leftBackPower, rightFrontPower, rightBackPower)
    }

    fun stop() {
        motors.values.forEach { it.power = 0.0 }
    }

    fun getMotorVelocities(): List<Double> = listOf(leftFront.velocity, leftBack.velocity, rightBack.velocity, rightFront.velocity)
}
