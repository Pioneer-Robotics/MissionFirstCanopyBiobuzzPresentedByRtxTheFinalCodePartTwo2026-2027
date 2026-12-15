package org.firstinspires.ftc.teamcode.helpers

import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.general.AllianceColor

object TransferData {
    fun reset() {
        turretAngle = 0.0
        allianceColor = AllianceColor.NEUTRAL
        pose = Pose()
    }

    fun printContents(telemetry: Telemetry) {
        telemetry.addData("Turret Angle", turretAngle)
        telemetry.addData("Alliance Color", allianceColor)
        telemetry.addData("Pose", pose)
    }

    var turretAngle = 0.0
    var allianceColor = AllianceColor.NEUTRAL
    var pose = Pose()
}
