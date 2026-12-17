package org.firstinspires.ftc.teamcode.components;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class GlobalShutter {
    private VisionPortal portal;
    private AprilTagProcessor tagProcessor;
    private HardwareMap hardwareMap;
    private ComponentShell comps;
    double fx = (Constants.GlobalShutter.W / 2) / Math.tan(Math.toRadians(Constants.GlobalShutter.FOV / 2));
    public GlobalShutter (HardwareMap hwm, ComponentShell cmps) {
        this.hardwareMap = hwm;
        this.comps = cmps;
        this.tagProcessor = new AprilTagProcessor.Builder()
                .setLensIntrinsics(fx, fx, Constants.GlobalShutter.W / 2, Constants.GlobalShutter.H / 2)   // fx, fy, cx, cy (pixels)
                .setDrawTagID(true)
                .build();   // uses the current game's tag library by default

        this.portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))  // your configured name
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCameraResolution(new Size((int) Constants.GlobalShutter.W, (int) Constants.GlobalShutter.H))
                .addProcessor(tagProcessor)
                .enableLiveView(true)
                .build();

    }

    public void update() {

        List<AprilTagDetection> currentDetections = tagProcessor.getDetections();
        comps.telemetryM.addData("cam", portal.getCameraState());
        comps.telemetryM.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) {
                    comps.telemetryM.addLine(String.format("\n==== (ID %d) %s", singleDet.id, singleDet.metadata.name));
                    comps.telemetryM.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    comps.telemetryM.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    comps.telemetryM.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                } else {
                    comps.telemetryM.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    comps.telemetryM.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                comps.telemetryM.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                comps.telemetryM.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                comps.telemetryM.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                comps.telemetryM.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                comps.telemetryM.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            }
        }
    }
}
