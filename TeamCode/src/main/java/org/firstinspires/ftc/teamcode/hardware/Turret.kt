package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.math.PI
import kotlin.math.atan2
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.Constants.Turret as T
import org.firstinspires.ftc.teamcode.biobuzz.Points
import org.firstinspires.ftc.teamcode.helpers.MathUtils
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.helpers.ShotSolver
import org.firstinspires.ftc.teamcode.helpers.TransferData

class Turret(
    private val hardwareMap: HardwareMap,
    private val servo1Name: String = Constants.HardwareNames.TURRET_SERVO_1,
    private val servo2Name: String = Constants.HardwareNames.TURRET_SERVO_2,
    private val encoderName: String = Constants.HardwareNames.INTAKE,
    private var startAngle: Double? = null
) : HardwareComponent {

    private lateinit var servoPair: CRServoPair
    private val minAngleDeg = T.MIN_ANGLE_DEG
    private val maxAngleDeg = T.MAX_ANGLE_DEG
    var targetAngle = 0.0

    override fun init() {
        // Check for transfer data
        if (startAngle == null) {
            startAngle = TransferData.turretAngle
        }

        servoPair = CRServoPair(
            hardwareMap,
            servo1Name,
            servo2Name,
            encoderName,
            reverseServo = false,
            reverseEncoder = true,
            pidConstants = arrayOf(T.kP, T.kI, T.kD, T.kF, T.kIntScale)
        ).apply { init() }
    }

    override fun update(dt: Double) {
        servoPair.update(dt)
    }

    fun gotoAngle(angleDeg: Double) {
        val target = MathUtils.wrap(angleDeg, Pair(minAngleDeg, maxAngleDeg))
        servoPair.setAngle(target - startAngle!!)
    }

    fun getAngle(): Double = servoPair.relativeAngle + startAngle!!

    fun aimAtPos(robotPose: Pose, goalPose: Pose) {
        val dx = goalPose.x - robotPose.x
        val dy = goalPose.y - robotPose.y

        val turretAngle = (atan2(dy, dx) - robotPose.theta) * 360.0 / 2.0 / PI
        targetAngle = turretAngle - 90
        gotoAngle(turretAngle - 90)
    }

    fun aimAtHive(robotPose: Pose) {
        val target = ShotSolver.hive(robotPose)
        aimAtPos(robotPose, target)
    }

    fun aimAtHiveMoving(robotPose: Pose) {
        val target = ShotSolver.hive(robotPose)
        val effTarget = ShotSolver.effectiveTarget(robotPose, target)
        aimAtPos(robotPose, effTarget)
    }

    fun getPower() : Double {
        return servoPair.getPower()
    }
    fun setPower(power: Double) {
        servoPair.setPower(power)
    }
    fun getVelocity() : Double {
        return servoPair.getVelocity()
    }
    fun getRPM() : Double {
        return 60.0 * getVelocity() / T.TICKS_PER_REV
    }
}
