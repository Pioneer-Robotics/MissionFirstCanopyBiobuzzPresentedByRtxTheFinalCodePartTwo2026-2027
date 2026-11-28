package org.firstinspires.ftc.teamcode.pedroPathing

import com.pedropathing.algorithm.Foresight
import com.pedropathing.algorithm.ForesightConfig
import com.pedropathing.config.Configuration
import com.pedropathing.controllers.Controller
import com.pedropathing.follower.Follower
import com.pedropathing.math.Matrix
import com.pedropathing.math.Vector2D
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.drivetrains.MecanumConfig
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.Constants.HardwareNames as H

object Constants {
    @JvmStatic
    fun create(h: HardwareMap): Follower {
        return Follower(
            PinpointLocalizer(h, localizerConfig),
            Mecanum(h, drivetrainConfig),
            Foresight(foresightConfig)
        )
    }

    @JvmField
    var drivetrainConfig: MecanumConfig = MecanumConfig { c: MecanumConfig? ->
        c!!.frontLeftName.set(H.DRIVE_LEFT_FRONT)
        c.frontRightName.set(H.DRIVE_RIGHT_FRONT)
        c.backLeftName.set(H.DRIVE_LEFT_BACK)
        c.backRightName.set(H.DRIVE_RIGHT_BACK)
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD)
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD)
    }

    @JvmField
    var localizerConfig: PinpointConfig = PinpointConfig { c: PinpointConfig? ->
        c!!.name.set(H.PINPOINT)
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
        c.offsetUnits.set(DistanceUnit.INCH)
        c.xPodOffset.set(-2.5868753748615894)
        c.yPodOffset.set(-8.345687746062993)
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD)
        c.globalDistanceUnit.set(DistanceUnit.INCH)
    }

    @JvmField
    var foresightConfig: ForesightConfig = ForesightConfig { c: ForesightConfig? ->
        val primaryTranslationalForward = Controller.proportional(0.47671548326443863)
        val secondaryTranslationalForward = Controller.proportional(0.17613363299389684)
        val primaryTranslationalLateral = Controller.proportional(1.0259898964217298)
        val secondaryTranslationalLateral = Controller.proportional(0.37907585177288833)

        c!!.forwardTranslational.set(
            Controller.piecewise(secondaryTranslationalForward)
                .put(2.5, primaryTranslationalForward)
        )
        c.strafeTranslational.set(
            Controller.piecewise(secondaryTranslationalLateral)
                .put(2.5, primaryTranslationalLateral)
        )

        c.coast.set(Controller.proportionalFeedforward(0.012173472373854166))
        c.brake.set(Controller.proportionalFeedforward(0.010347451517776041))

        c.headingFeedback.set(Controller.proportional(8.233346045282204))
        c.headingBrakeCoefficients.set(
            Vector2D.cartesian(
                0.06464112469551721,
                0.007354621008884687
            )
        )

        c.linearBrakeCoefficients.set(Matrix.diag(0.1196337426983486, 0.05996009303387044))
        c.quadraticBrakeCoefficients.set(
            Matrix.diag(
                0.0018483919902014788,
                0.0020674171852548655
            )
        )

        c.maxAchievableForwardVelocity.set(71.9891760746522)
        c.maxAchievableStrafeVelocity.set(48.412363506521146)
        c.naturalForwardDeceleration.set(36.437105906174885)
        c.naturalStrafeDeceleration.set(81.95143516857601)
    }
}