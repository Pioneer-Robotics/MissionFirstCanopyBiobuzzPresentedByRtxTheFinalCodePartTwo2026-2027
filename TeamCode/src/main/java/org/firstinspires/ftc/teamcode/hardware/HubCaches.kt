package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.RobotLog

/**
 * Configures the SDK's read and write caches on every hub.
 *
 * Create once per OpMode, then call [clearReads] at the start of each loop.
 */
class HubCaches(
    hardwareMap: HardwareMap,
) {
    private val hubs = hardwareMap.getAll(LynxModule::class.java)

    init {
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

        runCatching { staggerFreshness(hardwareMap.writeCaches()) }
            .onFailure { RobotLog.ww("HubCaches", it, "Using default SDK write cache expiry") }
    }

    fun clearReads() = hubs.forEach { it.clearBulkCache() }
}
