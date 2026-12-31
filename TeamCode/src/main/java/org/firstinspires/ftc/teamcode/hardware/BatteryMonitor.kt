package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.time.Duration.Companion.milliseconds
import org.firstinspires.ftc.teamcode.helpers.RoundRobinSampler

/**
 * Monitors battery health from all available voltage sensors.
 *
 * Call [init] before use, then [update] each loop. Voltages are the latest samples, not live reads.
 */
class BatteryMonitor(
    private val hardwareMap: HardwareMap
) : HardwareComponent {
    private lateinit var voltages: RoundRobinSampler

    override fun init() {
        voltages = RoundRobinSampler(SAMPLE_INTERVAL, hardwareMap.voltageSensor.map { sensor -> { sensor.voltage } })
    }

    override fun update(dt: Double) {
        voltages.update()
    }

    /** Valid voltage readings; excludes sensors reporting 0 V or less. */
    val allVoltages: List<Double>
        get() = voltages.latest.filter { it > 0.0 }

    /** Minimum voltage, or 0.0 if there are no valid readings. */
    val voltage: Double
        get() = allVoltages.minOrNull() ?: 0.0

    /** Maximum voltage, or 0.0 if there are no valid readings. */
    val maxVoltage: Double
        get() = allVoltages.maxOrNull() ?: 0.0

    /** Average voltage, or 0.0 if there are no valid readings. */
    val averageVoltage: Double
        get() = allVoltages.takeIf { it.isNotEmpty() }?.average() ?: 0.0

    fun isVoltageLow(threshold: Double): Boolean = voltage < threshold

    private companion object {
        val SAMPLE_INTERVAL = 250.milliseconds
    }
}
