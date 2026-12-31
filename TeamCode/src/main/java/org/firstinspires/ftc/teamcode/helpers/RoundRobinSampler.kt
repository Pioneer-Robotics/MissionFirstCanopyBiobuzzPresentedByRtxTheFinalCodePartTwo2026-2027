package org.firstinspires.ftc.teamcode.helpers

import kotlin.time.Duration
import kotlin.time.TimeSource

/** Reads one of [sources] per [interval], in turn, and keeps the latest value of each. */
class RoundRobinSampler(
    private val interval: Duration,
    private val sources: List<() -> Double>,
    private val timeSource: TimeSource = TimeSource.Monotonic,
) {
    private val values = sources.map { it() }.toMutableList()
    private var lastSample = timeSource.markNow()
    private var next = 0

    val latest: List<Double> get() = values

    /** Returns the index of the source that was read, or null if none was due. */
    fun update(): Int? {
        if (sources.isEmpty() || lastSample.elapsedNow() < interval) return null

        lastSample = timeSource.markNow()
        return next.also {
            values[it] = sources[it]()
            next = (it + 1) % sources.size
        }
    }
}
