package org.firstinspires.ftc.teamcode.hardware.cacheWrappers

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorController
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.PIDCoefficients
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import kotlin.math.abs

class CachingDcMotorEx(val motor: DcMotorEx) : DcMotorEx {

    enum class CacheMode {
        OFF,
        ABSOLUTE,
        PERCENT
    }

    var cacheMode = CacheMode.ABSOLUTE
    private var lastVelocity = Double.MAX_VALUE
    private var lastPower = Double.MAX_VALUE

    var absVelocityCacheTol = 0.0
    var perVelocityCacheTol = 0.0
    var absPowerCacheTol = 0.0
    var perPowerCacheTol = 0.0

    override fun setMotorEnable() {
        motor.setMotorEnable()
    }

    override fun setMotorDisable() {
        motor.setMotorDisable()
    }

    override fun isMotorEnabled(): Boolean {
        return motor.isMotorEnabled()
    }

    override fun setVelocity(angularRate: Double) {
        when (cacheMode) {
            CacheMode.OFF -> motor.setVelocity(angularRate)
            CacheMode.ABSOLUTE -> {
                if (abs(angularRate - lastVelocity) > absVelocityCacheTol) {
                    motor.setVelocity(angularRate)
                    lastVelocity = angularRate
                }
            }
            CacheMode.PERCENT -> {
                if (abs((angularRate - lastVelocity) / lastVelocity) > 0.01*perVelocityCacheTol) {
                    motor.setVelocity(angularRate)
                    lastVelocity = angularRate
                }
            }
        }
    }

    override fun setVelocity(
        angularRate: Double,
        unit: AngleUnit?
    ) {
        when (cacheMode) {
            CacheMode.OFF -> motor.setVelocity(angularRate, unit)
            CacheMode.ABSOLUTE -> {
                if (abs(angularRate - lastVelocity) > absVelocityCacheTol) {
                    motor.setVelocity(angularRate, unit)
                    lastVelocity = angularRate
                }
            }
            CacheMode.PERCENT -> {
                if (abs((angularRate - lastVelocity) / lastVelocity) > 0.01*perVelocityCacheTol) {
                    motor.setVelocity(angularRate, unit)
                    lastVelocity = angularRate
                }
            }
        }
    }

    override fun getVelocity(): Double {
        return motor.getVelocity()
    }

    override fun getVelocity(unit: AngleUnit?): Double {
        return motor.getVelocity(unit)
    }

    @Deprecated("sdk said its deprecated idrk")
    override fun setPIDCoefficients(
        mode: DcMotor.RunMode?,
        pidCoefficients: PIDCoefficients?
    ) {

    }

    override fun setPIDFCoefficients(
        mode: DcMotor.RunMode?,
        pidfCoefficients: PIDFCoefficients?
    ) {
        motor.setPIDFCoefficients(mode, pidfCoefficients)
    }

    override fun setVelocityPIDFCoefficients(
        p: Double,
        i: Double,
        d: Double,
        f: Double
    ) {
        motor.setVelocityPIDFCoefficients(p, i, d, f)
    }

    override fun setPositionPIDFCoefficients(p: Double) {
        motor.setPositionPIDFCoefficients(p)
    }

    @Deprecated("sdk said its deprecated idrk")
    override fun getPIDCoefficients(mode: DcMotor.RunMode?): PIDCoefficients? {
        return null
    }

    override fun getPIDFCoefficients(mode: DcMotor.RunMode?): PIDFCoefficients? {
        return motor.getPIDFCoefficients(mode)
    }

    override fun setTargetPositionTolerance(tolerance: Int) {
        motor.setTargetPositionTolerance(tolerance)
    }

    override fun getTargetPositionTolerance(): Int {
        return motor.getTargetPositionTolerance()
    }

    override fun getCurrent(unit: CurrentUnit?): Double {
        return motor.getCurrent(unit)
    }

    override fun getCurrentAlert(unit: CurrentUnit?): Double {
        return motor.getCurrentAlert(unit)
    }

    override fun setCurrentAlert(
        current: Double,
        unit: CurrentUnit?
    ) {
        motor.setCurrentAlert(current, unit)
    }

    override fun isOverCurrent(): Boolean {
        return motor.isOverCurrent()
    }

    override fun getMotorType(): MotorConfigurationType? {
        return motor.getMotorType()
    }

    override fun setMotorType(motorType: MotorConfigurationType?) {
        motor.setMotorType(motorType)
    }

    override fun getController(): DcMotorController? {
        return motor.getController()
    }

    override fun getPortNumber(): Int {
        return motor.getPortNumber()
    }

    override fun setZeroPowerBehavior(zeroPowerBehavior: DcMotor.ZeroPowerBehavior?) {
        motor.setZeroPowerBehavior(zeroPowerBehavior)
    }

    override fun getZeroPowerBehavior(): DcMotor.ZeroPowerBehavior? {
        return motor.getZeroPowerBehavior()
    }

    @Deprecated("sdk said its deprecated idrk")
    override fun setPowerFloat() {

    }

    override fun getPowerFloat(): Boolean {
        return motor.getPowerFloat()
    }

    override fun setTargetPosition(position: Int) {
        motor.setTargetPosition(position)
    }

    override fun getTargetPosition(): Int {
        return motor.getTargetPosition()
    }

    override fun isBusy(): Boolean {
        return motor.isBusy()
    }

    override fun getCurrentPosition(): Int {
        return motor.getCurrentPosition()
    }

    override fun setMode(mode: DcMotor.RunMode?) {
        motor.setMode(mode)
    }

    override fun getMode(): DcMotor.RunMode? {
        return motor.getMode()
    }

    override fun setDirection(direction: DcMotorSimple.Direction?) {
        motor.setDirection(direction)
    }

    override fun getDirection(): DcMotorSimple.Direction? {
        return motor.getDirection()
    }

    override fun setPower(power: Double) {
        when (cacheMode) {
            CacheMode.OFF -> motor.setPower(power)
            CacheMode.ABSOLUTE -> {
                if (abs(power - lastPower) > absPowerCacheTol) {
                    motor.setPower(power)
                    lastPower = power
                }
            }
            CacheMode.PERCENT -> {
                if (abs((power - lastPower) / lastPower) > 0.01*perPowerCacheTol) {
                    motor.setPower(power)
                    lastPower = power
                }
            }
        }
    }

    override fun getPower(): Double {
        return motor.getPower()
    }

    override fun getManufacturer(): HardwareDevice.Manufacturer? {
        return motor.getManufacturer()
    }

    override fun getDeviceName(): String? {
        return motor.getDeviceName()
    }

    override fun getConnectionInfo(): String? {
        return motor.getConnectionInfo()
    }

    override fun getVersion(): Int {
        return motor.getVersion()
    }

    override fun resetDeviceConfigurationForOpMode() {
        motor.resetDeviceConfigurationForOpMode()
    }

    override fun close() {
        motor.close()
    }

}