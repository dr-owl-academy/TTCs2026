
package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

public class YajatAutoAimer {

    // TEAM SELECTION
    public enum Team {
        BLUE,
        RED
    }

    public static Team CURRENT_TEAM = Team.BLUE;


    // HIVE SELECTION
    public enum HiveSide {
        NEAR,
        FAR
    }

    public static HiveSide selectedHive = HiveSide.NEAR;

    private static boolean lastX = false;
    private static boolean lastY = false;


    // HIVE COORDINATES
    private static final double RED_AUDIENCE_X = 57.7;
    private static final double RED_AUDIENCE_Y = 59.8;

    private static final double RED_NON_AUDIENCE_X = 57.7;
    private static final double RED_NON_AUDIENCE_Y = 86.0;

    private static final double BLUE_AUDIENCE_X = 84.2;
    private static final double BLUE_AUDIENCE_Y = 59.8;

    private static final double BLUE_NON_AUDIENCE_X = 84.2;
    private static final double BLUE_NON_AUDIENCE_Y = 86.0;


    // TURRET SETTINGS
    private static final double MAX_TURRET_ANGLE = 135.0;

    private static final double GEAR_RATIO = 128.0 / 56.8;

    private static final double SERVO_TOTAL_DEGREES = 1800.0;

    private static final double SERVO_CENTER_POSITION = 0.5;

    // Change to -1.0 if the turret rotates in the wrong direction.
    private static final double SERVO_DIRECTION = 1.0;


    // SOFTWARE POSITION TRACKING
    private static double lastCommandedAngle = 0.0;

    private static double lastServoPosition = 0.5;


    // INITIALIZE TURRET
    public static void initialize(Servo turret) {

        lastCommandedAngle = 0.0;
        lastServoPosition = SERVO_CENTER_POSITION;

        turret.setPosition(SERVO_CENTER_POSITION);
    }


    // GAMEPAD CONTROLS
    public static void updateControls(Gamepad gamepad2) {

        // X = Near Hive
        if (gamepad2.x && !lastX) {
            selectedHive = HiveSide.NEAR;
        }

        // Y = Far Hive
        if (gamepad2.y && !lastY) {
            selectedHive = HiveSide.FAR;
        }

        lastX = gamepad2.x;
        lastY = gamepad2.y;
    }


    // GET SELECTED HIVE
    public static Pose getTargetHive() {

        double targetX;
        double targetY;

        if (CURRENT_TEAM == Team.BLUE) {

            if (selectedHive == HiveSide.NEAR) {
                targetX = BLUE_AUDIENCE_X;
                targetY = BLUE_AUDIENCE_Y;
            } else {
                targetX = BLUE_NON_AUDIENCE_X;
                targetY = BLUE_NON_AUDIENCE_Y;
            }

        } else {

            if (selectedHive == HiveSide.NEAR) {
                targetX = RED_AUDIENCE_X;
                targetY = RED_AUDIENCE_Y;
            } else {
                targetX = RED_NON_AUDIENCE_X;
                targetY = RED_NON_AUDIENCE_Y;
            }
        }

        return new Pose(targetX, targetY, 0);
    }


    // NORMALIZE ANGLE TO -180 THROUGH +180
    public static double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }


    // CALCULATE ANGLE NEEDED TO AIM AT HIVE
    public static double calculateAimAngle(Pose robotPose) {

        Pose targetHive = getTargetHive();

        double deltaX = targetHive.getX() - robotPose.getX();
        double deltaY = targetHive.getY() - robotPose.getY();

        double fieldAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        double robotHeading = Math.toDegrees(
                robotPose.getHeading()
        );

        return normalizeAngle(fieldAngle - robotHeading);
    }


    // CONVERT TURRET ANGLE TO SERVO POSITION
    public static double turretAngleToServoPosition(double turretAngle) {

        double servoAngle = turretAngle * GEAR_RATIO;

        double servoPosition =
                SERVO_CENTER_POSITION
                        + SERVO_DIRECTION * servoAngle / SERVO_TOTAL_DEGREES;

        return Math.max(0.0, Math.min(1.0, servoPosition));
    }


    // CONTINUOUS AUTO AIM
    public static void autoAim(Pose robotPose, Servo turret) {

        double desiredAngle = calculateAimAngle(robotPose);

        // Do not command the turret outside its permitted range.
        if (desiredAngle < -MAX_TURRET_ANGLE ||
                desiredAngle > MAX_TURRET_ANGLE) {

            // Keep the previous servo command.
            turret.setPosition(lastServoPosition);

            return;
        }

        // Calculate the servo position.
        double servoPosition =
                turretAngleToServoPosition(desiredAngle);

        // Remember the latest commanded position.
        lastCommandedAngle = desiredAngle;
        lastServoPosition = servoPosition;

        // Move the turret.
        turret.setPosition(servoPosition);
    }


    // TELEMETRY HELPERS
    public static String getSelectedHiveName() {

        if (selectedHive == HiveSide.NEAR) {
            return "Near Hive (Audience)";
        }

        return "Far Hive (Non-Audience)";
    }

    public static double getLastCommandedAngle() {
        return lastCommandedAngle;
    }

    public static double getLastServoPosition() {
        return lastServoPosition;
    }
}
