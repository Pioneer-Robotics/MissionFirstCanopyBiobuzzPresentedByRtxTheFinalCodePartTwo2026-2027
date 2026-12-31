package org.firstinspires.ftc.teamcode.opmodes

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.Bot
import org.firstinspires.ftc.teamcode.BotType
import org.firstinspires.ftc.teamcode.Constants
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

    val testTimer = ElapsedTime()
    var startTime = 0.0
    var hubReadTime = 0.0
    var botUpdateTime = 0.0
    var userLogicTime = 0.0
    var telemetryTime = 0.0
    var totalTime = 0.0

    var prevTime = 0.0
    var dt = 0.0

    val allHubs: List<LynxModule> by lazy {
        hardwareMap.getAll(LynxModule::class.java)
    }

    final override fun init() {
        for (hub in allHubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }
        bot = Bot.fromType(botType, hardwareMap)
        bot.initAll() // Initialize bot hardware
        onInit() // Call user-defined init method
        updateTelemetry()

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
        startTime = testTimer.milliseconds()
        for (hub in allHubs) {
            hub.clearBulkCache()
        }
        hubReadTime = testTimer.milliseconds()
        // Update bot systems
        bot.updateAll(dt)
        botUpdateTime = testTimer.milliseconds()
        // Call user-defined loop logic
        onLoop()
        userLogicTime = testTimer.milliseconds()
        // Automatically handle telemetry updates
        updateTelemetry()
        telemetryTime = testTimer.milliseconds()

        val cur = runTimer.milliseconds()
        dt = cur - prevTime
        prevTime = cur
        totalTime = testTimer.milliseconds()
        val packet = TelemetryPacket()
        packet.put("Total Loop Time (ms)", totalTime - startTime)
        packet.put("Hub Read Time (ms)", hubReadTime - startTime)
        packet.put("Bot Update Time (ms)", botUpdateTime - hubReadTime)
        packet.put("User Logic Time (ms)", userLogicTime - botUpdateTime)
        packet.put("Telemetry Time (ms)", telemetryTime - userLogicTime)
        dashboard.sendTelemetryPacket(packet)
    }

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

    private fun updateTelemetry() {
        telemetry.update()
//        dashboard.sendTelemetryPacket(telemetryPacket)
//        telemetryPacket = TelemetryPacket() // Reset packet for next loop
    }

    // These functions are meant to be overridden in subclasses
    protected open fun onInit() {}

    protected open fun onInitLoop() {}

    protected open fun onStart() {}

    protected open fun onLoop() {}

    protected open fun onStop() {}
}
