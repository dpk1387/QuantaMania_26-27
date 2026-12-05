package org.firstinspires.ftc.teamcode.reusable;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    private final DcMotor intake;
    // private final DcMotorEx intake2;

    private final Servo flowerIntake;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, RobotConfig.Intake.INTAKE);
        // intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        flowerIntake = hardwareMap.get(Servo.class, RobotConfig.Intake.FLOWER_INTAKE);

        intake.setDirection(RobotConfig.Intake.REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    public void runIntake(double power) {
        intake.setPower(power);
        // intake2.setPower(power);
    }

    public void stopIntake() {
        intake.setPower(0);
        // intake2.setPower(0);
    }

}
