package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx

/**
 * Switches to closed-loop velocity control, where a power of 1.0 commands [maxTicksPerSecond].
 *
 * Set `power`, not `velocity`: the SDK only skips repeated writes for `power`.
 */
fun DcMotorEx.enableVelocityControl(maxTicksPerSecond: Double) {
    motorType =
        motorType.clone().apply {
            maxRPM = maxTicksPerSecond * 60 / ticksPerRev
            achieveableMaxRPMFraction = 1.0
        }
    mode = DcMotor.RunMode.RUN_USING_ENCODER
}
