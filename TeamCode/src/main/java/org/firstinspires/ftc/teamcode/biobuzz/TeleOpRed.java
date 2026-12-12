package org.firstinspires.ftc.teamcode.biobuzz;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.reusable.Shooter;
import org.firstinspires.ftc.teamcode.reusable.Intake;
import org.firstinspires.ftc.teamcode.reusable.Utilities;
import org.firstinspires.ftc.teamcode.reusable.Vision;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;

@TeleOp(name = "TeleOp Red")
public class TeleOpRed extends LinearOpMode {

    // Subsystems
    private Shooter shooter;
    private Intake intake;
    private Vision vision;
    private MecanumDrive drive;

    // Button tracking
    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousShot = false;

    // Starting location
    private Pose2d startPose;

    @Override
    public void runOpMode() {
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a) {
                // ending of audience side auto
                startPose = new Pose2d(0,0,0);
            }
            if (gamepad1.b) {
                // ending of scoring side auto
                startPose = new Pose2d(0,0,0);
            }
        }

        // Initialize subsystems
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        vision = new Vision(hardwareMap);
        drive = new MecanumDrive(hardwareMap,startPose);

        telemetry.addLine("Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }


        while (opModeIsActive()) {

            // intake
            intake.setIntakePower(1.0);

            // --------------------------------
            // VISION
            // --------------------------------

            vision.update();

            // --------------------------------
            // SHOOTER
            // --------------------------------

            // Update turret, hood, and flywheel
            // using the latest AprilTag reading
            shooter.updateFromVision(
                    vision.isTargetFound(),
                    vision.getTagBearing(),
                    vision.getTagRange()
            );

            // Update gate and flywheel recovery logic
            shooter.update();

            // Request one shot with right trigger
            if (gamepad1.right_trigger_pressed && !previousShot) {
                shooter.requestShot();
            }

            previousShot = gamepad1.right_trigger_pressed;

            // --------------------------------
            // INTAKE
            // --------------------------------

            // Intake runs continuously.
            // Toggle the flower intake with A.
            if (gamepad1.a && !previousA) {
                intake.toggleFlowerIntake();
            }

            previousA = gamepad1.a;

            // --------------------------------
            // DRIVE
            // --------------------------------

            double forward = -gamepad1.left_stick_y / 1.25;
            double strafe = -gamepad1.left_stick_x / 1.25;
            double turn = -gamepad1.right_stick_x / 1.5;

            // Keep your existing manual drive method.
            if (drive != null) {
                drive.manualDrive(forward, strafe, turn);
                drive.updatePoseEstimate();
            }

            // --------------------------------
            // TELEMETRY
            // --------------------------------

            telemetry.addData("Target Found", vision.isTargetFound());
            telemetry.addData("Tag Bearing", vision.getTagBearing());
            telemetry.addData("Tag Range", vision.getTagRange());
            telemetry.addData("Flywheel Velocity", shooter.getVelocity());

            telemetry.addData("Target Velocity", shooter.getTargetVelocity());

            telemetry.addData("Flywheel Recovered", shooter.isFlywheelRecovered());

            telemetry.update();
        }

        // --------------------------------
        // CLEANUP
        // --------------------------------

        shooter.stop();
        intake.stopIntake();
        vision.close();
    }
}