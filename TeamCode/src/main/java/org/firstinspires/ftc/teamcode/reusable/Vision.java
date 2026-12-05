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

    public Vision(HardwareMap hardwareMap) {
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(
                        WebcamName.class,
                        RobotConfig.Vision.CAMERA_NAME)
                )
                .addProcessor(aprilTagProcessor)
                .build();

    }

    public AprilTagClusterDetection getBestCluster() {

        AprilTagClusterDetection bestCluster = null;
        double bestPercentFound = -1;

        List<AprilTagDetection> detections =
                aprilTagProcessor.getDetections();

        for (AprilTagDetection detection : detections) {

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null) {
                continue;
            }

            if (Math.abs(detection.ftcPose.roll) >= 90) {
                continue;
            }

            if (cluster.percentClusterFound > bestPercentFound) {
                bestPercentFound = cluster.percentClusterFound;
                bestCluster = cluster;
            }
        }

        return bestCluster;
    }

    public boolean isTargetFound() {
        return getBestCluster() != null;
    }
}
