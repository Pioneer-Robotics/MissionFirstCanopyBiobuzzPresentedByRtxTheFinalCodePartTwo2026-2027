package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.math.abs
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingDcMotorEx
import org.firstinspires.ftc.teamcode.helpers.PIDController
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.helpers.ShotSolver

class DualFlywheel(
    private val hardwareMap: HardwareMap,
    private val motor1Name: String = Constants.HardwareNames.FLYWHEEL1,
    private val motor2Name: String = Constants.HardwareNames.FLYWHEEL2
) : HardwareComponent {
    private lateinit var motor1: CachingDcMotorEx
    private lateinit var motor2: CachingDcMotorEx

    private val motor1PID = PIDController(0.007, 0.0, 0.0)
    private val motor2PID = PIDController(0.005, 0.0, 0.0)
    val F = 0.00037 // 1/(max_vel)

    private var bangBang = true
    private var on = false // For bang bang
    private var bangBangTolerancePercent = 0.03

    private var targetVelocity = 0.0
    private var power = 0.0

    override fun init() {
        motor1 = CachingDcMotorEx(hardwareMap.get(DcMotorEx::class.java, motor1Name))
        motor2 = CachingDcMotorEx(hardwareMap.get(DcMotorEx::class.java, motor2Name))

        // Set up motors
        motor1.direction = DcMotorSimple.Direction.REVERSE
        motor2.direction = DcMotorSimple.Direction.FORWARD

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

        power = if (error > targetVelocity * bangBangTolerancePercent) {
            1.0 // far below target: full power for fast recovery
        } else {
            // near or above target: feedforward + P on the average
            val correction = motor1PID.update(error, dt)
            (F * targetVelocity + correction).coerceIn(0.0, 1.0)
        }
//        power = (F * targetVelocity + motor1PID.update(error, dt)).coerceIn(0.0, 1.0)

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

    fun getPower(): Double = power


    fun shootAtHive(robotPose: Pose) {
        val target = ShotSolver.hive(robotPose)
        val r = robotPose.distanceTo(target)
        val theta = robotPose.angleTo(target)
        setVelocity(velRegression(r, theta))
    }

    fun shootAtHiveMoving(robotPose: Pose) {
        val target = ShotSolver.hive(robotPose)
        val effTarget = ShotSolver.effectiveTarget(robotPose, target)
        val r = robotPose.distanceTo(effTarget)
        val theta = robotPose.angleTo(effTarget)
        setVelocity(velRegression(r, theta))
    }

    private fun velRegression(r: Double, theta: Double): Double {
        //return 6.63064 * r + 1727.45158
        return 7.6029 * r + 1032.52533 // 72.5 degree hood
    }
}
