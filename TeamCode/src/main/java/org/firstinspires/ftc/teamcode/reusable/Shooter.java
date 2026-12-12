
package org.firstinspires.ftc.teamcode.reusable;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    // Hardware
    private DcMotorEx flywheel;
    private Servo turretRotator;
    private Servo hood;
    private Servo gate;

    // Turret settings
    private double turretCenter = 0.5;
    private double turretBearingGain = 0.005;
    private double turretDirection = 1.0;

    // Hood settings
    private double hoodMinPosition = 0.2;
    private double hoodMaxPosition = 0.8;
    private double TEST_MAX_RANGE = 100.0;

    // Flywheel settings
    private double flywheelMinVelocity = 500;
    private double flywheelMaxVelocity = 1500;

    private double targetVelocity = 600;

    // Recovery settings
    private double recoveryMargin = 75;

    // Gate settings
    private static final double GATE_UP = 0.8;
    private static final double GATE_DOWN = 0.2;

    private static final double GATE_OPEN_TIME_MS = 700;

    private boolean shotRequested = false;
    private boolean gateOpen = false;

    private ElapsedTime gateTimer = new ElapsedTime();

    // Vision data
    private boolean targetFound = false;
    private double tagBearing = 0.0;
    private double tagRange = 0.0;


    // Constructor
    public Shooter(HardwareMap hardwareMap) {

        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");

        turretRotator = hardwareMap.get(Servo.class, "turretRotator");
        hood = hardwareMap.get(Servo.class, "hood");
        gate = hardwareMap.get(Servo.class, "gate");

        gate.setPosition(GATE_DOWN);
    }


    // Update shooter settings using AprilTag readings
    public void updateFromVision(
            boolean targetFound,
            double tagBearing,
            double tagRange) {

        this.targetFound = targetFound;

        // Keep the last valid settings if the target disappears
        if (!targetFound) {
            return;
        }

        this.tagBearing = tagBearing;
        this.tagRange = tagRange;

        updateTurret();
        updateHood();
        updateFlywheel();
    }


    // Calculate turret position from target bearing
    private void updateTurret() {

        double position = turretCenter
                + (tagBearing * turretBearingGain * turretDirection);

        position = Math.max(0.0, Math.min(1.0, position));

        turretRotator.setPosition(position);
    }


    // Calculate hood position from target range
    private void updateHood() {

        double rangeFactor = Math.max(
                0.0,
                Math.min(1.0, tagRange / TEST_MAX_RANGE)
        );

        double hoodPosition = hoodMinPosition
                + rangeFactor * (hoodMaxPosition - hoodMinPosition);

        hood.setPosition(hoodPosition);
    }


    // Calculate flywheel velocity from target range
    private void updateFlywheel() {
        double rangeFactor = Math.max(0.0, Math.min(1.0, tagRange / TEST_MAX_RANGE));

        targetVelocity = flywheelMinVelocity + rangeFactor * (flywheelMaxVelocity - flywheelMinVelocity);
        flywheel.setVelocity(targetVelocity);
    }


    // Check whether the flywheel has recovered enough to shoot
    public boolean isFlywheelRecovered() {
        if (targetVelocity <= 0) {
            return false;
        }

        return flywheel.getVelocity() >= targetVelocity - recoveryMargin;
    }


    // Request one shot
    public void requestShot() {
        shotRequested = true;
    }

    // Update gate timing and shooting logic
    // Call this continuously inside the TeleOp loop
    public void update() {

        // If the gate is open, check whether it is time to close it
        if (gateOpen) {

            if (gateTimer.milliseconds() >= GATE_OPEN_TIME_MS) {
                gate.setPosition(GATE_DOWN);
                gateOpen = false;
            }

            return;
        }

        // If a shot was requested, wait for flywheel recovery
        if (shotRequested && isFlywheelRecovered()) {
            gate.setPosition(GATE_UP);

            gateTimer.reset();

            gateOpen = true;
            shotRequested = false;
        }
    }

    // Manually set flywheel velocity if needed
    public void setVelocity(double velocity) {
        targetVelocity = velocity;
        flywheel.setVelocity(velocity);
    }


    // Get current flywheel velocity
    public double getVelocity() {
        return flywheel.getVelocity();
    }


    // Get target flywheel velocity
    public double getTargetVelocity() {
        return targetVelocity;
    }


    // Manually set turret position
    public void setTurretPosition(double position) {

        position = Math.max(0.0, Math.min(1.0, position));

        turretRotator.setPosition(position);
    }


    // Manually set hood position
    public void setHoodPosition(double position) {

        position = Math.max(0.0, Math.min(1.0, position));

        hood.setPosition(position);
    }


    // Stop flywheel
    public void stopFlywheel() {
        flywheel.setVelocity(0);
        targetVelocity = 0;
    }


    // Close gate and stop flywheel
    public void stop() {
        gate.setPosition(GATE_DOWN);

        gateOpen = false;
        shotRequested = false;

        stopFlywheel();
    }
}
