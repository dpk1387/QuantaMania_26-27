package org.firstinspires.ftc.teamcode.reusable;

public class RobotConfig {
    public static class Drive {
        public static final String FRONT_LEFT = "frontLeftWheel";
        public static final String FRONT_RIGHT = "frontRightWheel";
        public static final String BACK_LEFT = "backLeftWheel";
        public static final String BACK_RIGHT = "backRightWheel";

        public static final boolean FRONT_LEFT_REVERSED = false;
        public static final boolean FRONT_RIGHT_REVERSED = true;
        public static final boolean BACK_LEFT_REVERSED = false;
        public static final boolean BACK_RIGHT_REVERSED = true;


        public static final double DRIVE_GAIN = 1.0;
        public static final double STRAFE_GAIN = 1.0;
        public static final double TURN_GAIN = 1.0;

        // odometry
        public static final double WHEEL_DIAMETER = 104.0;
        public static final double GEAR_RATIO = 1.0;
    }

    public static class Shooter {
        // shooting
        public static final String MOTOR = "flywheel";
        public static final boolean REVERSED = true;

        public static final String GATE = "gate";
        public static final double GATE_CLOSED = 0.0;
        public static final double GATE_OPEN = 1.0;

        public static final int BASE_VELOCITY = 2000;

        // turret
        public static final String SERVO = "turret";
        public static final String FEEDBACK = "turretFeedback";

        public static final String HOOD = "turretHood";

        public static final double MIN_POSITION = 0.0;
        public static final double MAX_POSITION = 1.0;
        public static final double CENTER_POSITION = 0.5;

        // Physical turret angles
        public static final double MIN_ANGLE = -90.0;
        public static final double MAX_ANGLE = 90.0;

        // Calibration
        public static final double ZERO_OFFSET = 0.0;
    }

    public static class Intake {
        public static final String INTAKE = "intake";
        public static final String INTAKE_2 = "intake2"; // if we use a second motor for intake

        public static final boolean REVERSED = true;

        public static final String FLOWER_INTAKE = "flowerIntake";
        public static final double FLOWER_UP = 0.9;
        public static final double FLOWER_DOWN = 0.0;

        public static final double INTAKE_POWER = 0.9;
    }

    public static class Vision {

        public static final String CAMERA_NAME = "Webcam 1";

        public static final int CAMERA_WIDTH = 640;
        public static final int CAMERA_HEIGHT = 480;

        // Camera calibration
        public static final double FX = 539.0239404;
        public static final double FY = 539.0239404;
        public static final double CX = 316.450283269;
        public static final double CY = 236.364794005;

        // Camera alignment
        public static final double CAMERA_YAW_OFFSET = 0.0;
        public static final double CAMERA_PITCH = 0.0;
        public static final double CAMERA_ROLL = 0.0;
    }

    public static class Pinpoint {

        public static final String HARDWARE_NAME = "pinpoint";

        // Odometry pod offsets
        public static final double X_OFFSET = 0.0;
        public static final double Y_OFFSET = 0.0;
    }

}
