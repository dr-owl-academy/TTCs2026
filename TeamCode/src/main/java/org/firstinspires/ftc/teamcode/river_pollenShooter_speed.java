
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "river_pollenShooter_speed", group = "Competition")

public class river_pollenShooter_speed extends OpMode {

    // =========================================
    // HARDWARE
    // =========================================

    private Follower follower;

    private DcMotorEx pollenShooter;


    // =========================================
    // REGRESSION CONSTANTS
    // =========================================

    private static final double REGRESSION_A = -0.00350856;
    private static final double REGRESSION_B = 0.842724;
    private static final double REGRESSION_C = -50.21116;
    private static final double REGRESSION_D = 2739.13089;


    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void init() {

        // Initialize PedroPathing and Pinpoint
        follower = Constants.createFollower(hardwareMap);

        // Initialize flywheel motor
        pollenShooter = hardwareMap.get(
                DcMotorEx.class,
                "pollenShooter"
        );

        // Configure encoder-based velocity control
        pollenShooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        telemetry.addLine("Hive Distance Flywheel Initialized");
        telemetry.addData("Selected Hive",
                YajatAutoAimer.getSelectedHiveName());

        telemetry.update();
    }


    // =========================================
    // MAIN LOOP
    // =========================================

    @Override
    public void loop() {

        // Update PedroPathing localization
        follower.update();

        // Update selected HIVE using teammate's controls
        YajatAutoAimer.updateControls(gamepad2);

        // Calculate and apply flywheel velocity
        updateFlywheelVelocity();

    }


    // =========================================
    // FLYWHEEL VELOCITY CALCULATION
    // =========================================

    private void updateFlywheelVelocity() {

        // Get current robot position
        Pose robotPose = follower.getPose();

        // Get selected HIVE coordinates
        // Does NOT modify YajatAutoAimer
        Pose hivePose = YajatAutoAimer.getTargetHive();

        // Calculate distance between robot and HIVE
        double deltaX = hivePose.getX() - robotPose.getX();

        double deltaY = hivePose.getY() - robotPose.getY();

        double distance = Math.hypot(deltaX, deltaY);


        // Apply cubic regression equation
        double targetVelocity =
                REGRESSION_A * Math.pow(distance, 3)
                        + REGRESSION_B * Math.pow(distance, 2)
                        + REGRESSION_C * distance
                        + REGRESSION_D;


        // Apply calculated velocity to flywheel
        pollenShooter.setVelocity(targetVelocity);


        // =====================================
        // TELEMETRY
        // =====================================

        telemetry.addData("Selected Hive",
                YajatAutoAimer.getSelectedHiveName());

        telemetry.addData("Robot X",
                "%.2f", robotPose.getX());

        telemetry.addData("Robot Y",
                "%.2f", robotPose.getY());

        telemetry.addData("Hive X",
                "%.2f", hivePose.getX());

        telemetry.addData("Hive Y",
                "%.2f", hivePose.getY());

        telemetry.addData("Distance to Hive",
                "%.2f inches", distance);

        telemetry.addData("Target Flywheel Velocity",
                "%.2f ticks/sec", targetVelocity);

        telemetry.addData("Actual Flywheel Velocity",
                "%.2f ticks/sec",
                pollenShooter.getVelocity());

        telemetry.update();
    }


    // =========================================
    // STOP
    // =========================================

    @Override
    public void stop() {

        // Stop flywheel when OpMode ends
        pollenShooter.setVelocity(0);

    }

}
