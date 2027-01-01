package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import kotlin.math.PI
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.biobuzz.Points
import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.teamcode.opmodes.BaseOpMode.Verbose

@Config
object Constants {
    object HardwareNames {
        // Drive motors
        const val DRIVE_LEFT_FRONT = "driveLF"
        const val DRIVE_LEFT_BACK = "driveLB"
        const val DRIVE_RIGHT_FRONT = "driveRF"
        const val DRIVE_RIGHT_BACK = "driveRB"

        // Other motors
        const val FLYWHEEL1 = "flywheelMotor1"
        const val FLYWHEEL2 = "flywheelMotor2"
        const val INTAKE = "intake"
        const val TRANSFER = "transfer"

        const val TURRET_ENCODER = "turretEncoder"

        // Odometry
        const val ODO_LEFT = "odoLeft"
        const val ODO_RIGHT = "odoRight"
        const val ODO_CENTER = "odoCenter"

        // Pinpoint
        const val PINPOINT = "pinpoint"

        // Servos
        const val RELEASE_SERVO = "releaseServo"
        const val TURRET_SERVO_1 = "turretServo1"
        const val TURRET_SERVO_2 = "turretServo2"
        const val FLOWER_SERVO_1 = "flowerServo1"
        const val FLOWER_SERVO_2 = "flowerServo2"

        // Other
        const val WEBCAM = "Webcam 1"
        const val LED_DRIVER = "prism"
        const val BREAK_BEAM_1 = "breakBeam1"
        const val BREAK_BEAM_2 = "breakBeam2"
    }

    // -------- Odometry (3-wheel) --------
    object Odometry {
        // geometry (cm)
        const val TRACK_WIDTH_CM = 26.5
        const val FORWARD_OFFSET_CM = 15.1
        const val WHEEL_DIAMETER_CM = 4.8

        // encoder
        const val TICKS_PER_REV = 2000.0
        const val TICKS_TO_CM = (WHEEL_DIAMETER_CM * PI) / TICKS_PER_REV
    }

    // -------- Drivebase (mecanum) --------
    object Drive {
        // geometry (cm)
        const val TRACK_WIDTH_CM = 0.0
        const val WHEEL_BASE_CM = 0.0

        // limits
        const val MAX_MOTOR_VELOCITY_TPS = 2500.0
        const val DEFAULT_POWER = 1.0 // Updated from 0.7

        // Feedforward gains using Pose(x,y,theta)
//        @JvmField var kVX = 0.0
//        @JvmField var kVY = 0.0
//        @JvmField var kVT = 0.0
//        @JvmField var kAX = 0.0
//        @JvmField var kAY = 0.0
//        @JvmField var kAT = 0.0

        val kV = Pose(x = 0.0063, y = 0.0055, theta = -0.147)
        val kA = Pose(x = 0.00125, y = 0.001, theta = 0.0)
        val kS = Pose(x = 0.11, y = 0.06, theta = 0.0)

        val MOTOR_CONFIG =
            mapOf(
                HardwareNames.DRIVE_LEFT_FRONT to DcMotorSimple.Direction.REVERSE,
                HardwareNames.DRIVE_LEFT_BACK to DcMotorSimple.Direction.REVERSE,
                HardwareNames.DRIVE_RIGHT_FRONT to DcMotorSimple.Direction.FORWARD,
                HardwareNames.DRIVE_RIGHT_BACK to DcMotorSimple.Direction.FORWARD
            )
    }

    // -------- Pinpoint (odometry pods) --------
    object Pinpoint {
        // offsets from tracking point (in): +forward, +left
        const val Y_POD_OFFSET_IN = -7.886326707254245
        const val X_POD_OFFSET_IN = -4.222902312992126

        // encoder configuration. Y should increase left, X should increase forward
        @JvmField
        val Y_ENCODER_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD

        @JvmField
        val X_ENCODER_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD

        @JvmField
        val ENCODER_RESOLUTION = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD
    }

    object Camera {
        // Camera position constants (cm)
        val XYZ_UNITS = DistanceUnit.CM
        val XYZ_OFFSET: List<Double> = listOf(0.0, 0.0, 0.0)
        val XYZ_CAMERA_ROBOT_CENTER_OFFSET: List<Double> = listOf(0.0, 0.0, 0.0)
        val XYZ_CAMERA_BALL_CENTER: List<Double> = listOf(0.0, 0.0, 0.0)

        // Camera orientation constants (degrees)
        val RPY_UNITS = AngleUnit.DEGREES
        val RPY_OFFSET: List<Double> = listOf(0.0, -90.0, 0.0) // Pitch=-90 to face forward

        // Lens Intrinsics
        const val FX = 915.97454765
        const val FY = 915.69375972
        const val CX = 634.56292469
        const val CY = 370.77742622

        // val distortionCoefficients = floatArrayOf(0.0573F, 2.0205F, -0.0331F, 0.0021F, -14.6155F, 0F, 0F, 0F)
    }

    @Config
    object Turret {
        // Turret PID
//        val kP = 0.00025
//        val kI = 0.030
//        val kD = 0.00001
        @JvmField
        val kP = 0.00016
        @JvmField
        val kI = 0.07
        @JvmField
        val kD = 0.0
        @JvmField
        val kF = 0.0
        val kIntScale = 0.005

        const val MIN_ANGLE_DEG = -160.0
        const val MAX_ANGLE_DEG = 200.0

        const val RELEASE_TIME_TORQUE = 420 // Time for release servo to open if it is a torque servo
        const val RELEASE_TIME_SPEED = 150 // If it is a speed servo

        val XYZ_OFFSET: List<Double> = listOf(17.5, 24.0, 30.5)

        const val TICKS_PER_REV = 16747
    }

    object ServoPositions {
        const val RELEASE_OPEN = 0.0
        const val RELEASE_CLOSE = 1.0

        const val FLOWER_DOWN_1 = 0.6643
        const val FLOWER_UP_1 = 0.2984
        const val FLOWER_UP_2 = 0.315
        const val FLOWER_DOWN_2 = 0.6875
    }

    @Config
    object Flywheel

    object Transfer {
        const val LOAD_POWER = 1.0
        const val SHOOT_POWER = 0.75
        const val REVERSE_POWER = -1.0

        const val MAX_VELOCITY_TPS = 2600.0

        const val BREAK_BEAM_TIME_MS = 500.0
    }

    object Intake {
        const val INTAKE_POWER = 1.0
        const val REVERSE_POWER = -1.0
    }

    object Misc {
        val VERBOSE_LEVEL = Verbose.DEBUG
        const val TELEMETRY_INTERVAL_MS = 500
        val RESET_POSE_BL = Points.BOTTOM_LEFT_REACHABLE
        val RESET_POSE_BR = Points.BOTTOM_RIGHT_REACHABLE
        val RESET_POSE_TL = Points.TOP_LEFT_REACHABLE
        val RESET_POSE_TR = Points.TOP_RIGHT_REACHABLE
    }
}
