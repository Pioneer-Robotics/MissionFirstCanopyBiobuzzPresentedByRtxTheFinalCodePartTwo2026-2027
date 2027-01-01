package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxDcMotorController
import com.qualcomm.hardware.lynx.LynxDigitalChannelController
import com.qualcomm.hardware.lynx.LynxServoController
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.LastKnown

internal const val MIN_FRESHNESS_MS = 500.0
internal const val MAX_FRESHNESS_MS = 1500.0

private val CONTROLLER_TYPES =
    listOf(
        LynxDcMotorController::class.java,
        LynxServoController::class.java,
        LynxDigitalChannelController::class.java,
    )

internal fun HardwareMap.writeCaches(): List<LastKnown<*>> =
    CONTROLLER_TYPES
        .flatMap { getAll(it) }
        .flatMap { lastKnownsIn(it) }

/** Spreads expiry evenly from [MIN_FRESHNESS_MS] up to, but not including, [MAX_FRESHNESS_MS]. */
internal fun staggerFreshness(caches: List<LastKnown<*>>) {
    require(caches.isNotEmpty()) { "No SDK write caches found" }

    val freshness = LastKnown::class.java.getDeclaredField("msFreshness").apply { isAccessible = true }
    val step = (MAX_FRESHNESS_MS - MIN_FRESHNESS_MS) / caches.size
    caches.forEachIndexed { index, cache -> freshness.setDouble(cache, MIN_FRESHNESS_MS + index * step) }
}

/** Finds every [LastKnown] held by [holder] directly, in an array, or by an array's elements. */
internal fun lastKnownsIn(holder: Any): List<LastKnown<*>> =
    holder.javaClass.declaredFields
        .filterNot { it.type.isPrimitive }
        .onEach { it.isAccessible = true }
        .flatMap { field ->
            when (val value = field.get(holder)) {
                is LastKnown<*> -> listOf(value)
                is Array<*> -> value.filterNotNull().flatMap { if (it is LastKnown<*>) listOf(it) else lastKnownsIn(it) }
                else -> emptyList()
            }
        }
