package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import kotlin.time.Duration.Companion.milliseconds
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.helpers.PowerMeter
import org.firstinspires.ftc.teamcode.helpers.RoundRobinSampler

class HubPower(
    private val hardwareMap: HardwareMap
) : HardwareComponent {

    private lateinit var currents: RoundRobinSampler
    private val meters = HUB_NAMES.map { PowerMeter() }

    override fun init() {
        val hubs = HUB_NAMES.map { hardwareMap.get(LynxModule::class.java, it) }
        currents = RoundRobinSampler(SAMPLE_INTERVAL, hubs.map { hub -> { hub.getCurrent(CurrentUnit.MILLIAMPS) } })
        meters.forEach { it.reset() }
    }

    override fun update(dt: Double) {
        currents.update()?.let { meters[it].update(currents.latest[it]) }
    }

    fun getChargeUsed(): Double = meters.sumOf { it.getTotalChargeUsed() }

    fun getAverageCurrent(): Double = meters.sumOf { it.getAvCurrent() }

    /** Sum of the latest sample from each hub, in mA. */
    fun getCurrentDraw(): Double = currents.latest.sum()

    private companion object {
        val HUB_NAMES = listOf("Control Hub", "Expansion Hub 2")
        val SAMPLE_INTERVAL = 100.milliseconds
    }
}
