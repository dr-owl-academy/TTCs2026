
package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

public class YajatAutoAimer {

    // =========================
    // TEAM
    // =========================

    public enum Team {
        BLUE,
        RED
    }

    public static Team CURRENT_TEAM = Team.BLUE;


    // =========================
    // HIVE SELECTION
    // =========================

    public enum HiveSide {
        NEAR,
        FAR
    }

    public static HiveSide selectedHive = HiveSide.NEAR;


    // =========================
    // FIELD CONSTANTS
    // =========================

    private static final double FIELD_CENTER = 72.0;
    private static final double HIVE_OFFSET = 14.5;


    // =========================
    // TURRET CONSTANTS
    // =========================

    // Maximum turret rotation from center
    private static final double MAX_TURRET_ANGLE = 135.0;

    // External gear ratio
    private static final double GEAR_RATIO = 128.0 / 71.0;

    // Servo rotation range
    private static final double SERVO_TOTAL_DEGREES = 1800.0;

    // Servo position at turret center
    private static final double SERVO_CENTER_POSITION = 0.5;

    // Set to -1 if servo direction is reversed
    private static final double SERVO_DIRECTION = 1.0;


    // =========================
    // BUTTON EDGE DETECTION
    // =========================

    private static boolean lastX = false;
    private static boolean lastY = false;


    // =========================
    // UPDATE CONTROLS
    // =========================

    public static void updateControls(Gamepad gamepad2) {

        // X selects Near Hive
        if (gamepad2.x && !lastX) {
            selectedHive = HiveSide.NEAR;
        }

        // Y selects Far Hive
        if (gamepad2.y && !lastY) {
            selectedHive = HiveSide.FAR;
        }

        lastX = gamepad2.x;
        lastY = gamepad2.y;
    }


    // =========================
    // GET TARGET HIVE
    // =========================

    public static Pose getTargetHive() {

        double targetX;
        double targetY;

        // Blue is on the right
        if (CURRENT_TEAM == Team.BLUE) {
            targetX = FIELD_CENTER + HIVE_OFFSET;
        }

        // Red is on the left
        else {
            targetX = FIELD_CENTER - HIVE_OFFSET;
        }

        // Near Hive
        if (selectedHive == HiveSide.NEAR) {
            targetY = FIELD_CENTER - HIVE_OFFSET;
        }

        // Far Hive
        else {
            targetY = FIELD_CENTER + HIVE_OFFSET;
        }

        return new Pose(targetX, targetY, 0);
    }


    // =========================
    // NORMALIZE ANGLE
    // =========================

    private static double normalizeAngle(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }


    // =========================
    // CALCULATE DESIRED TURRET ANGLE
    // =========================

    public static double calculateAimAngle(Pose robotPose) {

        Pose targetPose = getTargetHive();

        double deltaX = targetPose.getX() - robotPose.getX();
        double deltaY = targetPose.getY() - robotPose.getY();

        // Angle from robot to hive in field coordinates
        double fieldAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        // Convert robot heading from radians to degrees
        double robotHeading = Math.toDegrees(
                robotPose.getHeading()
        );

        // Convert field angle into robot-relative angle
        return normalizeAngle(fieldAngle - robotHeading);
    }


    // =========================
    // FIND SAFE TURRET ANGLE
    // =========================

    private static double getSafeTargetAngle(
            double desiredAngle,
            double currentTurretAngle
    ) {

        double bestAngle = Double.NaN;
        double shortestMovement = Double.MAX_VALUE;

        // Check equivalent angles within one revolution
        for (int i = -1; i <= 1; i++) {

            double candidate = desiredAngle + (360.0 * i);

            // Reject angles outside the safe range
            if (candidate < -MAX_TURRET_ANGLE ||
                    candidate > MAX_TURRET_ANGLE) {

                continue;
            }

            double movement = Math.abs(
                    candidate - currentTurretAngle
            );

            // Choose the closest safe angle
            if (movement < shortestMovement) {

                shortestMovement = movement;
                bestAngle = candidate;
            }
        }

        return bestAngle;
    }


    // =========================
    // CONVERT TURRET ANGLE TO SERVO POSITION
    // =========================

    private static double turretAngleToServoPosition(
            double turretAngle
    ) {

        // Convert turret degrees into servo degrees
        double servoAngle = turretAngle * GEAR_RATIO;

        // Convert servo degrees into normalized position
        double position = SERVO_CENTER_POSITION
                + (SERVO_DIRECTION * servoAngle
                / SERVO_TOTAL_DEGREES);

        // Final position safety limits
        return Math.max(0.0, Math.min(1.0, position));
    }


    // =========================
    // AUTO AIM
    // =========================

    public static void auto_aim(
            Pose robotPose,
            double turretAngle,
            Servo turretServo
    ) {

        // Reject invalid turret readings
        if (turretAngle < -MAX_TURRET_ANGLE ||
                turretAngle > MAX_TURRET_ANGLE) {

            return;
        }

        // Calculate desired angle toward hive
        double desiredAngle = calculateAimAngle(robotPose);

        // Find an equivalent angle inside the safe range
        double safeTargetAngle = getSafeTargetAngle(
                desiredAngle,
                turretAngle
        );

        // If target is in the blind spot, hold position
        if (Double.isNaN(safeTargetAngle)) {
            return;
        }

        // Convert target angle to servo position
        double servoPosition = turretAngleToServoPosition(
                safeTargetAngle
        );

        // Move turret
        turretServo.setPosition(servoPosition);
    }


    // =========================
    // GET SELECTED HIVE NAME
    // =========================

    public static String getSelectedHiveName() {

        if (selectedHive == HiveSide.NEAR) {
            return "Near Hive";
        }

        return "Far Hive";
    }
}
