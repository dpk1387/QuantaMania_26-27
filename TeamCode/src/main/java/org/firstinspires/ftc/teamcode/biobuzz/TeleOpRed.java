package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

import android.util.Size;

import org.firstinspires.ftc.teamcode.biobuzz.reusable.*;

@TeleOp(name="TeleOp Red")

public class TeleOpRed extends LinearOpMode
{
    private final double SPEED_GAIN = 0;
    private final double STRAFE_GAIN = 0;
    private final double TURN_GAIN = 0;

    private DcMotor frontLeftDrive;  //  Used to control the left front drive wheel
    private DcMotor frontRightDrive;  //  Used to control the right front drive wheel
    private DcMotor backLeftDrive;  //  Used to control the left back drive wheel
    private DcMotor backRightDrive;  //  Used to control the right back drive wheel

    private DcMotorEx intake;
    private DcMotorEx shooter;
    private Servo turret;
    private Servo gate;
    private Servo flowerIntake;
    private Servo dumper;

    private AnalogInput turretFeedback;

    // Servo command: 0.0 to 1.0
    private double turretPosition = 0.5;

    // Feedback voltage
    private double turretVoltage = 0.0;

    // Actual measured turret angle, in degrees
    private double turretAngle = 0.0;

    // Desired turret angle, in degrees
    private double turretTargetAngle = 0.0;

    // Calibration
    private double turretZeroOffset = 0.0;

    // Camera mounting alignment relative to turret
    private double cameraYawOffset = 0.0;

    private double cameraPitch = 0.0, cameraRoll = 0.0;

    // turret calibration placeholders
    private double TURRET_MIN_ANGLE = -90.0;
    private double TURRET_MAX_ANGLE = 90.0;

    private double TURRET_MIN_POSITION = 0.0;
    private double TURRET_MAX_POSITION = 1.0;
    private double TURRET_CENTER_POSITION = 0.5;

    private Position cameraPosition;
    private YawPitchRollAngles cameraOrientation;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private boolean targetFound = false;
    private AprilTagClusterDetection desiredCluster = null;

    private static final String RED_AUDIENCE = "RED AUDIENCE";
    private static final String RED_SCORING = "RED SCORING";

    private double SHOOTER_VELOCITY;
    private double voltage;

    // flower intake
    private double FLOWER_INTAKE_UP = 0.9;
    private double FLOWER_INTAKE_DOWN = 0;

    // target positions
    private static double audienceX; double audienceY; double audienceYaw;

    private GoBildaPinpointDriver pinpoint;
    private double robotX, robotY, robotHeading;

    @Override
    public void runOpMode() {

        initPinpoint();
        initMotors();
        initTurret();
        initVision();

        boolean targetFound = false;

        waitForStart();

        while (opModeIsActive()) {
            double intakePower = 0.8;

            if (gamepad1.left_bumper) { // manual shooting as backup
                shootManual(SHOOTER_VELOCITY);
            }

            if (gamepad1.right_bumper) { // normal camera based shooting
                shoot();
            }

            if (gamepad1.right_trigger_pressed) {
                runIntake(intakePower);
            }
            else if (gamepad1.left_trigger_pressed) {
                runIntake(-intakePower);
            }

            if (gamepad1.a) { // intake from flower
                if (flowerIntake.getPosition() == FLOWER_INTAKE_DOWN) {
                    flowerIntake.setPosition(FLOWER_INTAKE_UP);
                }

                else if (flowerIntake.getPosition() == FLOWER_INTAKE_DOWN) {
                    flowerIntake.setPosition(FLOWER_INTAKE_UP);
                }
            }

            if (gamepad1.b) {

            }

            if (gamepad1.x) {

            }

            if (gamepad1.y) {

            }

            double drive = gamepad1.left_stick_y / 1.25;
            double strafe = gamepad1.left_stick_x / 1.25;
            double turn = gamepad1.right_stick_x / 1.5;

            moveRobot(drive, strafe, turn);

            updateAprilTag();
            updateTurret();
            getTelemetry();
        }
    }

    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double frontLeftPower    =  x - y - yaw;
        double frontRightPower   =  x + y + yaw;
        double backLeftPower     =  x + y - yaw;
        double backRightPower    =  x - y + yaw;

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Send powers to the wheels.
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }

    public void shoot() {

    }

    private static class DriveCommand {
        public final double drive;
        public final double strafe;
        public final double turn;
        public DriveCommand(double drive, double strafe, double turn) {
            this.drive  = drive;
            this.strafe = strafe;
            this.turn   = turn;
        }
    }

    /*private DriveCommand pinpoint(double targetX, double targetY, double targetYaw) {
        double drive = 0;
        double strafe = 0;
        double turn = 0;

    }*/

    private void initMotors(){
        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must match the names assigned during the robot configuration.
        // step (using the FTC Robot Controller app on the phone).

        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeftWheel"); //frontLeftWheel
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightWheel");//frontRightWheel
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeftWheel"); //backLeftWheel
        backRightDrive = hardwareMap.get(DcMotor.class, "backRightWheel");//backRightWheel

        //1. need initial the shooter, intake1, 2, turret
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");

        // To drive forward, most robots need the motor on one side to be reversed, because the axles point in opposite directions.
        // When run, this OpMode should start both motors driving forward. So adjust these two lines based on your first test drive.
        // Note: The settings here assume direct drive on left and right wheels.  Gear Reduction or 90 Deg drives may require direction flips
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void initVision() {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                //.setCameraPose(cameraPosition, cameraOrientation)
                .setLensIntrinsics(539.0239404, 539.0239404, 316.450283269, 236.364794005)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640,480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .build();
    }

    public void initTurret() {
        turret = hardwareMap.get(Servo.class, "turret");
        turretFeedback = hardwareMap.get(AnalogInput.class, "turretFeedback");

        turret.setPosition(0.5);
    }

    public void updateTurret() {
        turretPosition = turret.getPosition();
        turretAngle = positionToAngle(turretPosition);

        turretVoltage = turretFeedback.getVoltage();
        telemetry.addData("Turret Position", turretPosition);
        telemetry.addData("Turret Feedback Voltage", turretVoltage);
        telemetry.addData("Turret Angle", turretAngle);
    }

    private double positionToAngle(double position) {
        return TURRET_MIN_ANGLE +
                (position - TURRET_MIN_POSITION) *
                (TURRET_MAX_ANGLE - TURRET_MIN_ANGLE) /
                (TURRET_MAX_POSITION - TURRET_MIN_POSITION);
    }

    private double angleToPosition(double angle) {
        angle = Math.max(TURRET_MIN_ANGLE,
                Math.min(TURRET_MAX_ANGLE, angle));

        return TURRET_MIN_POSITION +
                (angle - TURRET_MIN_ANGLE) *
                (TURRET_MAX_POSITION - TURRET_MIN_POSITION) /
                (TURRET_MAX_ANGLE - TURRET_MIN_ANGLE);
    }

    private void updateAprilTag() {
        targetFound = false;
        desiredCluster = null;

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        double bestPercentFound = -1;

        for (AprilTagDetection detection : currentDetections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

            if (cluster.metadata == null) {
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
            double tagBearing = desiredCluster.ftcPose.bearing;

            telemetry.addData("Selected Cluster", desiredCluster.metadata.name);
            telemetry.addData("Percent Found", bestPercentFound);
            telemetry.addData("Bearing", tagBearing);
            telemetry.addData("Range", desiredCluster.ftcPose.range);
        } else {
            telemetry.addData("Target", "Not found");
        }
    }

    public void parkInLoadingZone() {

    }

    public void initPinpoint() {
        // Get a reference to the sensor
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // Configure the sensor
        configurePinpoint();
        // Set the location of the robot - this should be the place you are starting the robot from
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
    }
    public void configurePinpoint(){
        /*
         *  Set the odometry pod positions relative to the point that you want the position to be measured from.
         *
         *  The X pod offset refers to how far sideways from the tracking point the X (forward) odometry pod is.
         *  Left of the center is a positive number, right of center is a negative number.
         *
         *  The Y pod offset refers to how far forwards from the tracking point the Y (strafe) odometry pod is.
         *  Forward of center is a positive number, backwards is a negative number.
         */
        //pinpoint.setOffsets( , ,DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
         * Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
         * the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
         * If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
         * number of ticks per unit of your odometry pod.  For example:
         *     pinpoint.setEncoderResolution(13.26291192, DistanceUnit.MM);
         */
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        /*
         * Set the direction that each of the two odometry pods count. The X (forward) pod should
         * increase when you move the robot forward. And the Y (strafe) pod should increase when
         * you move the robot to the left.
         */
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                //GoBildaPinpointDriver.EncoderDirection.FORWARD);
                GoBildaPinpointDriver.EncoderDirection.REVERSED);

        /*
         * Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
         * The IMU will automatically calibrate when first powered on, but recalibrating before running
         * the robot is a good idea to ensure that the calibration is "good".
         * resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
         * This is recommended before you run your autonomous, as a bad initial calibration can cause
         * an incorrect starting value for x, y, and heading.
         */
        pinpoint.resetPosAndIMU();
    }

    public void runIntake(double intakePower){
        intake.setPower(intakePower);
    }

    public void shootManual(double base){
        shooter.setVelocity(base);
        //shooter2.setVelocity((double) (base * SHOOTER_GEAR_RATIO));
    }

    public void getTelemetry() {
        telemetry.addData("Shooter Velocity", shooter.getVelocity());
        telemetry.addData("Turret Voltage", voltage);
        telemetry.addData("Turret Position", turret.getPosition());
        telemetry.update();
    }
}