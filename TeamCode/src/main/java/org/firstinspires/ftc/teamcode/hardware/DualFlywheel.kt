package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.math.abs
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.biobuzz.Points
import org.firstinspires.ftc.teamcode.helpers.PIDController
import org.firstinspires.ftc.teamcode.helpers.Pose

class DualFlywheel(
    private val hardwareMap: HardwareMap,
    private val motor1Name: String = Constants.HardwareNames.FLYWHEEL1,
    private val motor2Name: String = Constants.HardwareNames.FLYWHEEL2
) : HardwareComponent {
    private lateinit var motor1: DcMotorEx
    private lateinit var motor2: DcMotorEx

    private val motor1PID = PIDController(0.00075, 0.0, 0.0)
    private val motor2PID = PIDController(0.00075, 0.0, 0.0)
    private val F = 0.0004

    private var bangBang = true
    private var on = false // For bang bang
    private var bangBangTolerancePercent = 0.01

    private var targetVelocity = 0.0

    override fun init() {
        motor1 = hardwareMap.get(DcMotorEx::class.java, motor1Name)
        motor2 = hardwareMap.get(DcMotorEx::class.java, motor2Name)

        // Set up motors
        motor1.direction = DcMotorSimple.Direction.REVERSE
        motor2.direction = DcMotorSimple.Direction.FORWARD

        motor1.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
        motor2.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
        motor1.mode = DcMotor.RunMode.RUN_USING_ENCODER
        motor2.mode = DcMotor.RunMode.RUN_USING_ENCODER

        motor1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        motor2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
    }

    /** Commands the flywheel to spin at a target velocity (encoder ticks/sec). */
    fun setVelocity(ticksPerSecond: Double) {
        targetVelocity = ticksPerSecond
    }

    override fun update(dt: Double) {
        if (targetVelocity <= 0.0) {
            motor1.power = 0.0
            motor2.power = 0.0
            return
        }

        val averageVel = (motor1.velocity + motor2.velocity) / 2.0
        val error = targetVelocity - averageVel

        val power = if (error > targetVelocity * bangBangTolerancePercent) {
            1.0 // far below target: full power for fast recovery
        } else {
            // near or above target: feedforward + P on the average
            val correction = motor1PID.update(error, dt)
            (F * targetVelocity + correction).coerceIn(0.0, 1.0)
        }

        motor1.power = power
        motor2.power = -power

//        if (bangBang) {
//            // Handle zero target case
//            if (targetVelocity <= 0.0) {
//                on = false
//                motor1.power = 0.0
//                motor2.power = 0.0
//                return
//            }
//
//            val averageVel = (motor1.velocity + motor2.velocity) / 2.0
//            val band = targetVelocity * bangBangTolerancePercent
//
//            // Hysteresis
//            if (averageVel < targetVelocity - band) {
//                on = true
//            } else if (averageVel > targetVelocity + band) {
//                on = false
//            }
//
//            val power = if (on) 1.0 else 0.0
//            motor1.power = power
//            motor2.power = power
//        } else {
//            val motor1Error = targetVelocity - motor1.velocity
//            val motor2Error = targetVelocity - motor2.velocity
//            val correction1 = motor1PID.update(motor1Error, dt)
//            val correction2 = motor2PID.update(motor2Error, dt)
//            val power1 = correction1 + F * targetVelocity
//            val power2 = correction2 + F * targetVelocity
//            motor1.power = power1
//            motor2.power = power2
//        }
    }

    fun getVelocity(): Double = (motor1.velocity + motor2.velocity) / 2.0

    fun isAtVelocity(toleranceTicksPerSec: Double = 50.0): Boolean = abs(getVelocity() - targetVelocity) <= toleranceTicksPerSec

    fun getCurrents(): Pair<Double, Double> {
        val unit = CurrentUnit.AMPS
        return Pair(motor1.getCurrent(unit), motor2.getCurrent(unit))
    }

    fun useBangBang() {
        bangBang = true
    }

    fun usePID() {
        bangBang = false
    }

    fun getVelocities(): Pair<Double, Double> = Pair(motor1.velocity, motor2.velocity)

    private fun velRegression(r: Double, theta: Double): Double {
        return 6.63064 * r + 1727.45158
    }

    fun shootAtHive(robotPose: Pose) {
        val target = if (robotPose.x < 72) Points.LEFT_HIVE else Points.RIGHT_HIVE
        val dist = robotPose.distanceTo(target)
        val angle = robotPose.angleTo(target)
        val velocity = velRegression(dist, angle)

        setVelocity(velocity)
    }

    // Very basic, assumes a constant flight time of 0.6 seconds
    // (not unreasonable given farther shot = higher power and faster ball).
    fun shootAtHiveMoving(robotPose: Pose) {
        val target = if (robotPose.x < 72) Points.LEFT_HIVE else Points.RIGHT_HIVE
        val dx = target.x - robotPose.x
        val dy = target.y - robotPose.y

        val robotVel = Pose(robotPose.vx, robotPose.vy)
        val parDir = Pose(dx, dy).normalize()
        val velPar = robotVel.proj(parDir) // Effective velocity of the robot that matters for flywheel speed

        val flightTime = 0.6

        // After its flight, the robot's velocity will mess up the position of the ball by this much
        val flightDisplacement = velPar * flightTime
        val effTarget = target - flightDisplacement

        val dist = robotPose.distanceTo(effTarget)
        val angle = robotPose.angleTo(target)
        val velocity = velRegression(dist, angle)

        setVelocity(velocity)
    }
}
