
package org.firstinspires.ftc.teamcode.biobuzz.tests;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "responsive turret")
public class ResponsiveTurretTest extends LinearOpMode {

    // Turret
    private double turretCenter = 0.5;
    private double turretBearingGain = 0.005;
    private double turretDirection = 1.0;

    // Hood
    private double hoodMinPosition = 0.2;
    private double hoodMaxPosition = 0.8;
    private double TEST_MAX_RANGE = 100.0;

    // Flywheel
    private double flywheelMinVelocity = 500;
    private double flywheelMaxVelocity = 1500;
    private double commandedVelocity = 0;

    // Camera data
    private double tagBearing = 0.0;
    private double tagRange = 0.0;
    private boolean targetFound = false;

    // Hardware
    private Servo turret;
    private Servo hood;
    private DcMotorEx shooter;

    // Vision
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagClusterDetection desiredCluster = null;

    @Override
    public void runOpMode() {

        initHardware();
        initVision();

        telemetry.addLine("Camera initializing...");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                testCamera();

                if (targetFound) {
                    testTurret();
                    testHood();
                    testFlywheel();
                } else {
                    commandedVelocity = 0;
                    shooter.setVelocity(0);
                }

                getTelemetry();
            }

        } finally {
            commandedVelocity = 0;
            shooter.setVelocity(0);

            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }

    // ---------------- CAMERA ----------------

    private void testCamera() {

        targetFound = false;
        desiredCluster = null;

        List<AprilTagDetection> currentDetections =
                aprilTag.getDetections();

        double bestPercentFound = -1;

        for (AprilTagDetection detection : currentDetections) {

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null) {
                continue;
            }

            if (detection.ftcPose == null) {
                continue;
            }

            if (Math.abs(detection.ftcPose.roll) >= 90) {
                continue;
            }

            if (cluster.percentClusterFound > bestPercentFound) {

                bestPercentFound = cluster.percentClusterFound;
                desiredCluster = cluster;
                targetFound = true;
            }
        }

        if (targetFound) {

            tagBearing = desiredCluster.ftcPose.bearing;
            tagRange = desiredCluster.ftcPose.range;

            telemetry.addData(
                    "Selected Cluster",
                    desiredCluster.metadata.name
            );

            telemetry.addData("Percent Found", bestPercentFound);

        } else {

            tagBearing = 0.0;
            tagRange = 0.0;
        }
    }

    // ---------------- TURRET ----------------

    private void testTurret() {

        if (!targetFound) return;

        double position = turretCenter
                + (tagBearing * turretBearingGain * turretDirection);

        position = Math.max(0.0, Math.min(1.0, position));

        turret.setPosition(position);
    }

    // ---------------- HOOD ----------------

    private void testHood() {

        if (!targetFound) return;

        double rangeFactor = Math.max(0.0, Math.min(1.0, tagRange / TEST_MAX_RANGE));

        double hoodPosition = hoodMinPosition
                + rangeFactor * (hoodMaxPosition - hoodMinPosition);

        hood.setPosition(hoodPosition);
    }

    // ---------------- FLYWHEEL ----------------

    private void testFlywheel() {

        if (!targetFound) return;

        double rangeFactor = Math.max(0.0, Math.min(1.0, tagRange / TEST_MAX_RANGE));

        commandedVelocity = flywheelMinVelocity + rangeFactor * (flywheelMaxVelocity - flywheelMinVelocity);
        shooter.setVelocity(commandedVelocity);
    }

    // ---------------- TELEMETRY ----------------

    private void getTelemetry() {

        telemetry.addData("Target Found", targetFound);
        telemetry.addData("Tag Bearing", tagBearing);
        telemetry.addData("Tag Range", tagRange);

        telemetry.addLine("--- Turret ---");
        telemetry.addData("Turret Command", turret.getPosition());

        telemetry.addLine("--- Hood ---");
        telemetry.addData("Hood Command", hood.getPosition());

        telemetry.addLine("--- Flywheel ---");

        telemetry.addData("Commanded Velocity", commandedVelocity);
        telemetry.addData("Measured Velocity", shooter.getVelocity());

        telemetry.addData("Encoder Position", shooter.getCurrentPosition());
        telemetry.addData("Motor Power", shooter.getPower());
        telemetry.addData("Motor Mode", shooter.getMode());

        telemetry.update();
    }

    // ---------------- HARDWARE ----------------

    private void initHardware() {

        turret = hardwareMap.get(Servo.class, "turret");
        hood = hardwareMap.get(Servo.class, "hood");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        turret.setPosition(turretCenter);
        hood.setPosition(hoodMinPosition);

        commandedVelocity = 0;
        shooter.setVelocity(0);
    }

    // ---------------- VISION INITIALIZATION ----------------

    private void initVision() {

        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(
                        AprilTagProcessor.TagFamily.TAG_36h11
                )
                .setLensIntrinsics(
                        822.317,
                        822.317,
                        319.495,
                        242.502
                )
                .build();

        aprilTag.setDecimation(2);

        visionPortal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(WebcamName.class, "Webcam 1")
                )
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .build();
    }
}
