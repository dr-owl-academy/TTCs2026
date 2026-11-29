package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.hardware.Gamepad;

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

        // Save button states
        lastX = gamepad2.x;
        lastY = gamepad2.y;
    }

    // =========================
    // GET TARGET HIVE
    // =========================

    public static Pose getTargetHive() {

        double targetX;
        double targetY;

        // Blue is on the right side
        if (CURRENT_TEAM == Team.BLUE) {
            targetX = FIELD_CENTER + HIVE_OFFSET;
        }

        // Red is on the left side
        else {
            targetX = FIELD_CENTER - HIVE_OFFSET;
        }

        // Near hive
        if (selectedHive == HiveSide.NEAR) {
            targetY = FIELD_CENTER - HIVE_OFFSET;
        }

        // Far hive
        else {
            targetY = FIELD_CENTER + HIVE_OFFSET;
        }

        return new Pose(targetX, targetY, 0);
    }

    // =========================
    // CALCULATE AIM ANGLE
    // =========================

    public static double calculateAimAngle(Follower follower) {

        // Get robot's current pose
        Pose robotPose = follower.getPose();

        // Get selected hive
        Pose targetPose = getTargetHive();

        // Calculate differences
        double deltaX = targetPose.getX() - robotPose.getX();
        double deltaY = targetPose.getY() - robotPose.getY();

        // Calculate angle in degrees
        double aimAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        return aimAngle;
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