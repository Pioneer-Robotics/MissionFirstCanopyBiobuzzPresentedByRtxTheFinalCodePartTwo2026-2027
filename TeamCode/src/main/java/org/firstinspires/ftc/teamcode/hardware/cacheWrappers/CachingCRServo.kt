package org.firstinspires.ftc.teamcode.hardware.cacheWrappers

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.ServoController
import kotlin.math.abs

class CachingCRServo(val servo: CRServo) : CRServo {

    enum class CacheMode {
        OFF,
        ABSOLUTE,
        PERCENT
    }

    var cacheMode = CacheMode.ABSOLUTE
    private var lastPower = Double.MAX_VALUE
    var absPowerCacheTol = 0.0
    var perPowerCacheTol = 0.0

    override fun getController(): ServoController? {
        return servo.getController()
    }

    override fun getPortNumber(): Int {
        return servo.getPortNumber()
    }

    override fun setDirection(direction: DcMotorSimple.Direction?) {
        servo.setDirection(direction)
    }

    override fun getDirection(): DcMotorSimple.Direction? {
        return servo.getDirection()
    }

    override fun setPower(power: Double) {
        when (cacheMode) {
            CacheMode.OFF -> servo.setPower(power)
            CacheMode.ABSOLUTE -> {
                if (abs(power - lastPower) > absPowerCacheTol) {
                    servo.setPower(power)
                    lastPower = power
                }
            }
            CacheMode.PERCENT -> {
                if (abs((power - lastPower) / lastPower) > 0.01*perPowerCacheTol) {
                    servo.setPower(power)
                    lastPower = power
                }
            }
        }
    }

    override fun getPower(): Double {
        return servo.getPower()
    }

    override fun getManufacturer(): HardwareDevice.Manufacturer? {
        return servo.getManufacturer()
    }

    override fun getDeviceName(): String? {
        return servo.getDeviceName()
    }

    override fun getConnectionInfo(): String? {
        return servo.getConnectionInfo()
    }

    override fun getVersion(): Int {
        return servo.getVersion()
    }

    override fun resetDeviceConfigurationForOpMode() {
        servo.resetDeviceConfigurationForOpMode()
    }

    override fun close() {
        servo.close()
    }
}