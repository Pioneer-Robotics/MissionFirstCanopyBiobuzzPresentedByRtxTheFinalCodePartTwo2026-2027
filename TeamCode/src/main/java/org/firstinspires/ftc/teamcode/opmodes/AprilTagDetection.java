package org.firstinspires.ftc.teamcode.opmodes.auto;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.general.AllianceColor;
import org.firstinspires.ftc.teamcode.vision.AprilTag;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessorImpl;

import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
//Uses the camera to aim at the hive and detect tipping.
@Autonomous(name = "April Tag Test")
public class AprilTagTest extends OpMode
{
    private final AprilTagProcessor processor = new AprilTag().getProcessor();
    WebcamName camera;
    MecanumDriveKT drive;
    String name;

    double yaw;
    double pitch;
    double lastPitch;

    boolean isTipping;
    boolean loop = false;

    AllianceColor color;

    public void init()
    {
        color = AllianceColor.BLUE;
        drive = new MecanumDriveKT(hardwareMap);

        camera = hardwareMap.get(WebcamName.class,"Webcam 1");
        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new Size(640,480))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .addProcessor(processor)
                .setLiveViewContainerId(1)
                .build();

    }

    @Override
    public void loop()
    {
       // telemetry.addData("BEAM:",beam.getState());

        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x);
        if (gamepad1.b)
        {
            drive.SetNorthMode(!drive.isNorthMode);
        }
     /*  if (gamepad1.dpad_up)
        {
            drive.turret(1);
        } else if (gamepad1.dpad_down)
        {
            drive.turret(-1);
        } else
        {
            drive.turret(0);
        }
        if (gamepad1.dpad_left)
        {
            drive.spin(-1);
        } else if (gamepad1.dpad_right)
        {
            drive.spin(1);
        } else
        {
            if (!drive.isTestMode)
            {
                drive.spin(0);
            }
        }*/
        if (gamepad1.x)
        {
            drive.SetTestMode(!drive.isTestMode);
        }
        if (gamepad1.y)
        {
            drive.ResetYaw();
        }
        List<AprilTagDetection> tags = processor.getDetections();

        telemetry.addData("AprilTag",tags);
        for (AprilTagDetection tag:tags)
        {
            if (tag instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterTag = (AprilTagClusterDetection)tag;

                name = clusterTag.metadata.name;
                if (name != "BLUE SCORING")
                {
                    continue;
                }
                telemetry.addData("name:", name);

                yaw = tag.ftcPose.yaw;
                pitch = tag.ftcPose.pitch;



                telemetry.addData("YAW", yaw);
                telemetry.addData("Pitch", pitch);
                telemetry.addData("Roll", tag.ftcPose.roll);

                telemetry.addData("LastPitch", lastPitch);
            }
            else if (tag instanceof AprilTagSingleDetection)
            {
                AprilTagSingleDetection singleTag = (AprilTagSingleDetection)tag;
                int id = singleTag.id;
                telemetry.addData("Id",id);
                if (singleTag.ftcPose != null)
                {
                    telemetry.addData("PoseX", singleTag.ftcPose.x);
                    telemetry.addData("PoseY", singleTag.ftcPose.y);
                    telemetry.addData("PoseZ", singleTag.ftcPose.z);
                }
            }
        }
        telemetry.addData("ON:",drive.isTestMode);

        isTipping = Math.abs(lastPitch - pitch) > 0.5;

        telemetry.addData("Is Tipping:", isTipping);

        loop = !loop;

        if(loop)
        {
            lastPitch = pitch;
        }
        if(drive.isTestMode && (long)tags.size() != 0)
        {
            if (yaw < -5)
            {
                drive.spin(-0.25);
            }
            else if (yaw > 5)
            {
                drive.spin(0.25);
            }
            else
            {
                drive.spin(0);
            }
        }
        else
        {
            drive.spin(0);
        }
        telemetry.update();
    }
}
