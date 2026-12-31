package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.hardware.cacheWrappers.CachingServo
import org.firstinspires.ftc.teamcode.helpers.MathUtils

/**
 * Controls two linked servos as a single mechanism position.
 *
 * Call [init] before use, then set [position] to move both servos together. When [reversed]
 * is true, the second servo is driven with mirrored output for opposing linkage motion.
 */
class ServoPair(
    private val hardwareMap: HardwareMap,
    private val servo1Name: String,
    private val servo2Name: String,
    private val servo1Range: Pair<Double, Double>,
    private val servo2Range: Pair<Double, Double>,
    private val reversed: Boolean = true
) : HardwareComponent {
    private lateinit var servo1: CachingServo
    private lateinit var servo2: CachingServo

    /** Normalized mechanism position, 0.0..1.0. */
    var position: Double
        get() {
            val (min, max) = servo1Range
            val span = max - min
            return if (span == 0.0) 0.0 else ((servo1.position - min) / span).coerceIn(0.0, 1.0)
        }

        set(value) {
            val p = value.coerceIn(0.0, 1.0)
            servo1.position = MathUtils.lerp(servo1Range.first, servo1Range.second, p)
            servo2.position = MathUtils.lerp(servo2Range.first, servo2Range.second, if (reversed) 1.0 - p else p)
        }

    override fun init() {
        servo1 = CachingServo(hardwareMap.get(Servo::class.java, servo1Name))
        servo2 = CachingServo(hardwareMap.get(Servo::class.java, servo2Name))
    }
}
