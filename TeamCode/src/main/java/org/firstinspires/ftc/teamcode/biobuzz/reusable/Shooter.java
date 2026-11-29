package org.firstinspires.ftc.teamcode.biobuzz.reusable;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    private DcMotorEx flywheel;
    private Servo turretRotator;
    private Servo hood;

    private AnalogInput turretFeedback;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConfig.Shooter.MOTOR);
        turretRotator = hardwareMap.get(Servo.class, RobotConfig.Shooter.SERVO);
        hood = hardwareMap.get(Servo.class, RobotConfig.Shooter.HOOD);

        turretFeedback = hardwareMap.get(AnalogInput.class, RobotConfig.Shooter.FEEDBACK);
    }

    public void setVelocity(double velocity) {
        flywheel.setVelocity(velocity);
    }

    public void stopShooter() {
        flywheel.setVelocity(0);
    }

    public void setTurretPosition(double position) {
        turretRotator.setPosition(position);
    }
}
