//package org.firstinspires.ftc.teamcode.opmodes.auto;
//
//import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
//
//import android.util.Size;
//
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DigitalChannel;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
//import org.firstinspires.ftc.robotcore.external.navigation.Position;
//import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
//import org.firstinspires.ftc.teamcode.Bot;
//import org.firstinspires.ftc.teamcode.Constants;
//import org.firstinspires.ftc.teamcode.general.AllianceColor;
//import org.firstinspires.ftc.teamcode.vision.AprilTag;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
//import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
//import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
//import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessorImpl;
//
//import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
//
//import java.util.List;
//
//public class AprilTagTest
//{
//    private final AprilTagProcessor processor = new AprilTag().getProcessor();
//    WebcamName camera;
//    MecanumDriveKT drive;
//    String name;
//
//    double yaw;
//    double pitch;
//    double lastPitch;
//
//    boolean isTipping;
//    boolean loop = false;
//
//    String tagName = "BLUE SCORING";
//
//    public void initialize(HardwareMap hardwareMap)
//    {
//        drive = new MecanumDriveKT(hardwareMap);
//
//        camera = hardwareMap.get(WebcamName.class,"Webcam 1");
//        VisionPortal visionPortal = new VisionPortal.Builder()
//                .setCamera(camera)
//                .setCameraResolution(new Size(640,480))
//                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
//                .addProcessor(processor)
//                .build();
//
//    }
//
//    public void checkAimAndTipping()
//    {
//        List<AprilTagDetection> tags = processor.getDetections();
//
//        telemetry.addData("AprilTag",tags);
//        for (AprilTagDetection tag:tags)
//        {
//            if (tag instanceof AprilTagClusterDetection) {
//                AprilTagClusterDetection clusterTag = (AprilTagClusterDetection)tag;
//
//                name = clusterTag.metadata.name;
//                if (name != tagName)
//                {
//                    continue;
//                }
//                telemetry.addData("name:", name);
//                yaw = 0;
//                yaw = tag.ftcPose.yaw;
//                pitch = tag.ftcPose.pitch;
//
//
//
//           //    telemetry.addData("YAW", yaw);
//           //     telemetry.addData("Pitch", pitch);
//                //telemetry.addData("Roll", tag.ftcPose.roll);
//
//                //telemetry.addData("LastPitch", lastPitch);
//            }
//            /*else if (tag instanceof AprilTagSingleDetection)
//            {
//                AprilTagSingleDetection singleTag = (AprilTagSingleDetection)tag;
//                int id = singleTag.id;
//                telemetry.addData("Id",id);
//                if (singleTag.ftcPose != null)
//                {
//                    telemetry.addData("PoseX", singleTag.ftcPose.x);
//                    telemetry.addData("PoseY", singleTag.ftcPose.y);
//                    telemetry.addData("PoseZ", singleTag.ftcPose.z);
//                }
//            }*/
//        }
//
//        //check if currently tipping
//        isTipping = Math.abs(lastPitch - pitch) > 1.5;
//
//        telemetry.addData("Is Tipping:", isTipping);
//
//        loop = !loop;
//
//        if(loop)
//        {
//            lastPitch = pitch;
//        }
//        //Track tag with turret
//        if((long)tags.size() != 0)
//        {
//            if (yaw < -5)
//            {
//                drive.spin(-0.25);
//            }
//            else if (yaw > 5)
//            {
//                drive.spin(0.25);
//            }
//            else
//            {
//                drive.spin(0);
//            }
//        }
//        else
//        {
//            drive.spin(0);
//        }
//        telemetry.update();
//    }
//}
