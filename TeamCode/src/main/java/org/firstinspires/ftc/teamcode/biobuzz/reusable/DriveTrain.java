package org.firstinspires.ftc.teamcode.biobuzz.reusable;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class DriveTrain {
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    public DriveTrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, RobotConfig.Drive.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, RobotConfig.Drive.FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, RobotConfig.Drive.BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, RobotConfig.Drive.BACK_RIGHT);

        // Motor directions
        frontLeft.setDirection(RobotConfig.Drive.FRONT_LEFT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        frontRight.setDirection(RobotConfig.Drive.FRONT_RIGHT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        backLeft.setDirection(RobotConfig.Drive.BACK_LEFT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        backRight.setDirection(RobotConfig.Drive.BACK_RIGHT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        // Brake when no power is applied
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void drive(double x, double y, double yaw) {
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

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    public void stop() {
        drive(0,0,0);
    }
}
