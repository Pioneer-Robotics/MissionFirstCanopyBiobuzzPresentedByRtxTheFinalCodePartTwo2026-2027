package org.firstinspires.ftc.teamcode.hardware.cacheWrappers

import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoController
import kotlin.math.abs

class CachingServo(val servo: Servo) : Servo {

    enum class CacheMode {
        OFF,
        ABSOLUTE,
        PERCENT
    }

    var cacheMode = CacheMode.ABSOLUTE
    private var lastPosition = Double.MAX_VALUE
    var absPositionCacheTol = 0.0
    var perPositionCacheTol = 0.0

    override fun getController(): ServoController? {
        return servo.getController()
    }

    override fun getPortNumber(): Int {
        return servo.getPortNumber()
    }

    override fun setDirection(direction: Servo.Direction?) {
        servo.setDirection(direction)
    }

    override fun getDirection(): Servo.Direction? {
        return servo.getDirection()
    }

    override fun setPosition(position: Double) {
        when (cacheMode) {
            CacheMode.OFF -> servo.setPosition(position)
            CacheMode.ABSOLUTE -> {
                if (abs(position - lastPosition) > absPositionCacheTol) {
                    servo.setPosition(position)
                    lastPosition = position
                }
            }
            CacheMode.PERCENT -> {
                if (abs((position - lastPosition) / lastPosition) > 0.01*perPositionCacheTol) {
                    servo.setPosition(position)
                    lastPosition = position
                }
            }
        }
    }

    override fun getPosition(): Double {
        return servo.getPosition()
    }

    override fun scaleRange(min: Double, max: Double) {
        servo.scaleRange(min, max)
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