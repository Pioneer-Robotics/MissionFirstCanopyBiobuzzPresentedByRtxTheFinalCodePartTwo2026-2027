package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import kotlin.time.Duration
import kotlin.time.DurationUnit
import kotlin.time.measureTime
import org.firstinspires.ftc.teamcode.Bot
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.Constants
import org.firstinspires.ftc.teamcode.hardware.HubCaches
import org.firstinspires.ftc.teamcode.helpers.FileLogger
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.helpers.TransferData

/**
 * Shared OpMode base that wires bot lifecycle, bulk reads, follower updates, and telemetry.
 *
 * Subclasses should assign [bot] in [onInit], then implement [onStart], [onLoop], and [onStop]
 * for behavior. The framework handles bot.initAll(), bot.updateAll(),
 * dashboard packet sending, and stop-time cleanup automatically.
 */
abstract class BaseOpMode(val botType: BotType) : OpMode() {
    // Bot instance to be defined in subclasses
    protected lateinit var bot: Bot

    // Telemetry packet for dashboard
    protected var telemetryPacket = TelemetryPacket()

    // Dashboard instance
    private val dashboard =
        FtcDashboard
            .getInstance()

    val runTimer = ElapsedTime()

    val elapsedTime: Double
        get() = runTimer.seconds()

    var prevTime = 0.0
    var dt = 0.0

    private lateinit var hubCaches: HubCaches

    final override fun init() {
        telemetry.msTransmissionInterval = Constants.Misc.TELEMETRY_INTERVAL_MS
        hubCaches = HubCaches(hardwareMap)
        bot = Bot.fromType(botType, hardwareMap)
        bot.initAll() // Initialize bot hardware
        onInit() // Call user-defined init method
        telemetry.update()

        // Transfer data
        bot.allianceColor = TransferData.allianceColor
        bot.pinpoint?.reset(TransferData.pose)
    }

    final override fun init_loop() {
        onInitLoop()
    }

    final override fun start() {
        onStart()
        runTimer.reset()
    }

    final override fun loop() {
        val total = measureTime {
            hubCaches.clearReads()
            recordTime("Bot Update") { bot.updateAll(dt) }
            recordTime("User Logic") { onLoop() }
            recordTime("Telemetry") { telemetry.update() }
        }
        putTime("Total Loop", total)

        dashboard.sendTelemetryPacket(telemetryPacket)
        telemetryPacket = TelemetryPacket()

        val cur = runTimer.milliseconds()
        dt = cur - prevTime
        prevTime = cur
    }

    private inline fun recordTime(label: String, block: () -> Unit) = putTime(label, measureTime(block))

    private fun putTime(label: String, time: Duration) = telemetryPacket.put("$label Time (ms)", time.toDouble(DurationUnit.MILLISECONDS))

    final override fun stop() {
        // Transfer data
        TransferData.turretAngle = bot.turret?.getAngle() ?: 0.0
        TransferData.allianceColor = bot.allianceColor
        TransferData.pose = bot.pinpoint?.pose ?: Pose()

        bot.led?.clear()
        bot.mecanumBase?.stop() // Ensure motors are stopped
        FileLogger.flush() // Flush any logged data
        onStop() // Call user-defined stop method
    }

    enum class Verbose {
        DEBUG,
        INFO,
        FATAL
    }

    fun addTelemetryData(caption: String, value: Any? = null, verbose: Verbose) {
        if (verbose.ordinal >= Constants.Misc.VERBOSE_LEVEL.ordinal) {
            telemetry.addData(caption, value)
        }
    }

    // These functions are meant to be overridden in subclasses
    protected open fun onInit() {}

    protected open fun onInitLoop() {}

    protected open fun onStart() {}

    protected open fun onLoop() {}

    protected open fun onStop() {}
}
