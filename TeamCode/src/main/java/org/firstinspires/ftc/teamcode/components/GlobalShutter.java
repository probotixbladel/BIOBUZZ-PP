package org.firstinspires.ftc.teamcode.components;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class GlobalShutter {
    private VisionPortal portal;
    private AprilTagProcessor tagProcessor;
    private HardwareMap hardwareMap;
    private ComponentShell comps;
    public Pose camPos = new Pose(0, 0);
    double fx = (Constants.GlobalShutter.W / 2) / Math.tan(Math.toRadians(Constants.GlobalShutter.FOV / 2));
    public HivePos hive = HivePos.SCORING;
    public enum HivePos{
        AUDIENCE,
        SCORING
    }
    public GlobalShutter (HardwareMap hwm, ComponentShell cmps) {
        this.hardwareMap = hwm;
        this.comps = cmps;
        this.tagProcessor = new AprilTagProcessor.Builder()
                .setLensIntrinsics(fx, fx, Constants.GlobalShutter.W / 2, Constants.GlobalShutter.H / 2)   // fx, fy, cx, cy (pixels)
                .setDrawTagID(true)
                .build();   // uses the current game's tag library by default

        this.portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))  // your configured name
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .setCameraResolution(new Size((int) Constants.GlobalShutter.W, (int) Constants.GlobalShutter.H))
                .addProcessor(tagProcessor)
                .enableLiveView(true)
                .build();

        if (comps.alliance == ComponentShell.Alliance.BLUE) {
            hive = HivePos.SCORING;
        }
        else {
            hive = HivePos.AUDIENCE;
        }
    }

    public void update() {
        if (Constants.General.TELEMETRY) {
            comps.telemetryM.addData("Tag pos: ", camPos);
            comps.telemetryM.addData("hivePos: ", hive);
        }

        List<AprilTagDetection> currentDetections = tagProcessor.getDetections();

        if (Constants.General.TELEMETRY) {
            comps.telemetryM.addData("cam", portal.getCameraState());
            comps.telemetryM.addData("# AprilTags Detected", currentDetections.size());
        }

        Pose sumTagPoses = new Pose(0, 0);
        int aprilTagNum = 0;
        boolean seenAprilTag = false;

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (Constants.General.TELEMETRY) {
                    comps.telemetryM.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                    comps.telemetryM.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                    comps.telemetryM.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    comps.telemetryM.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    comps.telemetryM.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                }

                if(comps.alliance == ComponentShell.Alliance.BLUE) {
                    if (clusterDet.metadata.name.contains("BLUE")) {
                        seenAprilTag = true;
                        if (comps.follower.pose().y() > 72) {
                            hive = HivePos.SCORING;
                        }
                        else {
                            hive = HivePos.AUDIENCE;
                        }
                    }
                }
                else {
                    if (clusterDet.metadata.name.contains("RED")) {
                        seenAprilTag = true;
                        if (comps.follower.pose().y() > 72) {
                            hive = HivePos.SCORING;
                        }
                        else {
                            hive = HivePos.AUDIENCE;
                        }
                    }
                }

                if (clusterDet.metadata.name.equals("BLUE AUDIENCE")) {
                    Pose tempPos = PosFromTag(clusterDet.ftcPose, Constants.GlobalShutter.BLUE_AUDIENCE_TAG);
                    sumTagPoses = new Pose(sumTagPoses.x() + tempPos.x(), sumTagPoses.y() + tempPos.y());
                    aprilTagNum++;
                }
                else if(clusterDet.metadata.name.equals("BLUE SCORING")) {
                    Pose tempPos = PosFromTag(clusterDet.ftcPose, Constants.GlobalShutter.BLUE_SCORING_TAG);
                    sumTagPoses = new Pose(sumTagPoses.x() + tempPos.x(), sumTagPoses.y() + tempPos.y());
                    aprilTagNum++;
                }
                else if(clusterDet.metadata.name.equals("RED AUDIENCE")) {
                    Pose tempPos = PosFromTag(clusterDet.ftcPose, Constants.GlobalShutter.RED_AUDIENCE_TAG);
                    sumTagPoses = new Pose(sumTagPoses.x() + tempPos.x(), sumTagPoses.y() + tempPos.y());
                    aprilTagNum++;
                }
                else if(clusterDet.metadata.name.equals("RED SCORING")) {
                    Pose tempPos = PosFromTag(clusterDet.ftcPose, Constants.GlobalShutter.RED_SCORING_TAG);
                    sumTagPoses = new Pose(sumTagPoses.x() + tempPos.x(), sumTagPoses.y() + tempPos.y());
                    aprilTagNum++;
                }
            }
        } // end for loop

        // We take the average between all seen
        if(aprilTagNum != 0) {
            camPos = new Pose(sumTagPoses.x() / aprilTagNum, sumTagPoses.y() / aprilTagNum);
        }

        if(!seenAprilTag) {
            if (comps.alliance == ComponentShell.Alliance.BLUE) {
                if (comps.follower.pose().y() > 72) {
                    hive = HivePos.AUDIENCE;
                }
                else {
                    hive = HivePos.SCORING;
                }
            }
            else {
                if (comps.follower.pose().y() > 72) {
                    hive = HivePos.AUDIENCE;
                }
                else {
                    hive = HivePos.SCORING;
                }
            }
        }
    }

    private Pose PosFromTag(AprilTagPoseFtc locPos, Pose tagPos) {
        double alpha = Math.toRadians(Constants.GlobalShutter.ALPHA);
        double th = comps.turret.getHeading();   // camera's field heading, rad
        // if getHeading() is already the absolute field heading, use just that

        // tag position relative to the turret pivot (inches)
        double fwd = Constants.GlobalShutter.FORWARD_OFFSET / 2.54
                + Math.cos(alpha) * locPos.y
                - Math.sin(alpha) * locPos.z;
        double right = Constants.GlobalShutter.LATERAL_OFFSET / 2.54      // positive if the camera is right of the pivot
                + locPos.x;

        // rotate into the field frame (heading counterclockwise from +x)
        double dx = fwd * Math.cos(th) + right * Math.sin(th);
        double dy = fwd * Math.sin(th) - right * Math.cos(th);

        return new Pose(tagPos.x() - dx, tagPos.y() - dy);
    }
}
