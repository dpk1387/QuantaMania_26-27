package org.firstinspires.ftc.teamcode.reusable;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Utilities { // math utilities
    public static class MathUtils {
        public double clamp(double value, double min, double max) {
            return Math.max(min, Math.min(max, value));
        }

        public double deadzone(double value, double deadzone) {
            return Math.abs(value) < deadzone ? 0 : value;
        }

        public double normalizeAngle(double angle) {
            return ((angle % 360) + 360) % 360;
        }
    }

    public static class Toggle { // for buttons that toggle between 2 states
        private boolean state;
        private boolean previousButton;

        public boolean update(boolean buttonPressed) {
            if (buttonPressed && !previousButton) {
                state = !state;
            }

            previousButton = buttonPressed;
            return state;
        }

        public boolean getState() {
            return state;
        }
    }

    public static Pose2D pose(double x, double y, double yaw) {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, yaw);
    }

}
