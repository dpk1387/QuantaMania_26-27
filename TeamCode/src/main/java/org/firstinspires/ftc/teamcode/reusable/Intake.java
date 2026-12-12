
package org.firstinspires.ftc.teamcode.reusable;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {

    // Hardware
    private DcMotorEx intake;
    private Servo flowerIntake;

    // Intake settings
    private static final double FLOWER_INTAKE_UP = 0.9;
    private static final double FLOWER_INTAKE_DOWN = 0.0;

    // Flower intake state
    private boolean flowerIntakeDown = false;

    public Intake(HardwareMap hardwareMap) {

        intake = hardwareMap.get(DcMotorEx.class, "intake");

        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");

        // Initial position
        flowerIntake.setPosition(FLOWER_INTAKE_UP);
    }

    // Run intake motor
    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    // Stop intake motor
    public void stopIntake() {
        intake.setPower(0);
    }

    // Lower flower intake
    public void lowerFlowerIntake() {
        flowerIntakeDown = true;
        flowerIntake.setPosition(FLOWER_INTAKE_DOWN);
    }

    // Raise flower intake
    public void raiseFlowerIntake() {
        flowerIntakeDown = false;
        flowerIntake.setPosition(FLOWER_INTAKE_UP);
    }

    // Toggle flower intake
    public void toggleFlowerIntake() {

        if (flowerIntakeDown) {
            raiseFlowerIntake();
        } else {
            lowerFlowerIntake();
        }
    }

    public boolean isFlowerIntakeDown() {
        return flowerIntakeDown;
    }
}
