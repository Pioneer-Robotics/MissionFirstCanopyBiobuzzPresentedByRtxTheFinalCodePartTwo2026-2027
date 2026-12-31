package org.firstinspires.ftc.teamcode.helpers

import kotlin.time.DurationUnit

class PowerMeter {
    private val timer = Chrono(autoUpdate = false, units = DurationUnit.HOURS)
    private var totChargeUsed = 0.0 // Q = I*t. Battery gives capacity in mAh, so this is appropriate
    private var totT = 0.0

    init {
        timer.reset()
    }

    fun update(current: Double) {
        totChargeUsed += timer.dt * current
        totT += timer.dt
        timer.reset()
    }

    fun reset() {
        totChargeUsed = 0.0
        totT = 0.0
        timer.reset()
    }

    fun getTotalChargeUsed(): Double = totChargeUsed

    /** Average since [reset], or 0.0 before the first [update]. */
    fun getAvCurrent(): Double = if (totT > 0.0) totChargeUsed / totT else 0.0
}
