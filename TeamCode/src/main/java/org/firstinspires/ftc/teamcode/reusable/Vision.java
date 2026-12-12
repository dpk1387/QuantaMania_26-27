
package org.firstinspires.ftc.teamcode.reusable;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class Vision {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;

    // Latest target information
    private AprilTagClusterDetection bestCluster;
    private boolean targetFound = false;

    private double tagBearing = 0.0;
    private double tagRange = 0.0;
    private double percentFound = 0.0;

    public Vision(HardwareMap hardwareMap) {

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(
                        WebcamName.class,
                        RobotConfig.Vision.CAMERA_NAME
                ))
                .addProcessor(aprilTagProcessor)
                .build();
    }

    // Call this repeatedly from TeleOp
    public void update() {

        bestCluster = null;
        targetFound = false;

        tagBearing = 0.0;
        tagRange = 0.0;
        percentFound = 0.0;

        double bestPercentFound = -1;

        List<AprilTagDetection> detections =
                aprilTagProcessor.getDetections();

        for (AprilTagDetection detection : detections) {

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null || detection.ftcPose == null) {
                continue;
            }

            if (Math.abs(detection.ftcPose.roll) >= 90) {
                continue;
            }

            if (cluster.percentClusterFound > bestPercentFound) {

                bestPercentFound = cluster.percentClusterFound;
                bestCluster = cluster;
                targetFound = true;
            }
        }

        if (targetFound) {
            tagBearing = bestCluster.ftcPose.bearing;
            tagRange = bestCluster.ftcPose.range;
            percentFound = bestCluster.percentClusterFound;
        }
    }

    // ---------------- GETTERS ----------------

    public boolean isTargetFound() {
        return targetFound;
    }

    public double getTagBearing() {
        return tagBearing;
    }

    public double getTagRange() {
        return tagRange;
    }

    public double getPercentFound() {
        return percentFound;
    }

    public AprilTagClusterDetection getBestCluster() {
        return bestCluster;
    }

    // ---------------- CLEANUP ----------------

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
