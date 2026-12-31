package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingCRServo
import org.firstinspires.ftc.teamcode.helpers.PIDController
import kotlin.math.sign

/**
 * Controls two linked servos as a single mechanism position.
 *
 * Call [init] before use, then set [position] to move both servos together. When [reversed]
 * is true, the second servo is driven with mirrored output for opposing linkage motion.
 */
class CRServoPair(
    private val hardwareMap: HardwareMap,
    private val servo1Name: String,
    private val servo2Name: String,
    private val encoderName: String,
    private val reverseServo: Boolean = true,
    private val reverseEncoder: Boolean = true,
    private val encoderResolution: Int = Constants.Turret.TICKS_PER_REV, // Counts per revolution
    private val pidConstants: Array<Double> = arrayOf(0.0001, 0.0, 0.0, 0.0, 1.0)
) : HardwareComponent {
    var pid = PIDController(pidConstants[0], pidConstants[1], pidConstants[2], pidConstants[3], pidConstants[4])

    private lateinit var servo1: CachingCRServo
    private lateinit var servo2: CachingCRServo
    private lateinit var encoder: DcMotorEx
    private var targetTicks = 0

    val encoderPosition: Double
        get() = encoder.currentPosition * if (reverseEncoder) -1.0 else 1.0

    val relativeAngle: Double
        get() = encoderPosition * 360.0 / encoderResolution

    val angle: Double
        get() = (encoderPosition / encoderResolution.toDouble()).mod(1.0) * 360

    override fun init() {
        servo1 = CachingCRServo(hardwareMap.get(CRServo::class.java, servo1Name))
        servo2 = CachingCRServo(hardwareMap.get(CRServo::class.java, servo2Name))
        encoder = hardwareMap.get(DcMotorEx::class.java, encoderName)

        encoder.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER

        if (reverseServo) {
            servo1.direction = DcMotorSimple.Direction.REVERSE
            servo2.direction = DcMotorSimple.Direction.REVERSE
        } else {
            servo1.direction = DcMotorSimple.Direction.FORWARD
            servo2.direction = DcMotorSimple.Direction.FORWARD
        }
    }

    /**
     * Set a target position to run to using PID from 0-1
     * Set a target position to run to using PID from 0-1
     */
    fun setAngle(angle: Double) {
        targetTicks = (angle * encoderResolution / 360).toInt()
        targetTicks = (angle * encoderResolution / 360).toInt()
    }

    override fun update(dt: Double) {
        val error = targetTicks - encoderPosition
        val correction = pid.update(error, dt)
        setPower(correction)
    }

    fun setPower(power: Double) {
        servo1.power = power
        servo2.power = power
    }

    fun getPower() : Double {
        return servo1.power
    }

    fun getVelocity() : Double {
        return encoder.velocity
    }
}
