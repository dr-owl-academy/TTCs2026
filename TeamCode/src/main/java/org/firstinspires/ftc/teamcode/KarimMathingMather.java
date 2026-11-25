
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "KarimMathingMather")
public class KarimMathingMather extends OpMode {

    // =========================================
    // HARDWARE
    // =========================================

    private Follower follower;
    private DcMotorEx shooter;

    private static final String FLYWHEEL_NAME = "shooter";

    // =========================================
    // STARTING POSITION
    // =========================================

    private static final double INITIAL_X = 66.5;
    private static final double INITIAL_Y = 132.6;
    private static final double INITIAL_HEADING = 270;

    // =========================================
    // HIVE CENTER AND OPENING OFFSET
    // =========================================

    private static final double HIVE_X = 72.0;
    private static final double HIVE_Y = 72.0;

    private static final double OPENING_OFFSET_X = 14.5;
    private static final double OPENING_OFFSET_Y = 14.5;

    // =========================================
    // FLYWHEEL POWER
    // =========================================

    private double flywheelPower = 0.0;

    private static final double POWER_INCREMENT = 0.01;

    // =========================================
    // RECORDING
    // =========================================

    private boolean recording = false;

    private static final double SAMPLE_INTERVAL = 0.1;

    private final ElapsedTime recordingTimer = new ElapsedTime();
    private final ElapsedTime sampleTimer = new ElapsedTime();

    // =========================================
    // DATA STORAGE
    // =========================================

    private static class CalibrationSample {

        double time;
        double robotX;
        double robotY;
        double openingX;
        double openingY;
        double distance;
        double flywheelSpeed;
        double motorPower;

        CalibrationSample(
                double time,
                double robotX,
                double robotY,
                double openingX,
                double openingY,
                double distance,
                double flywheelSpeed,
                double motorPower
        ) {
            this.time = time;
            this.robotX = robotX;
            this.robotY = robotY;
            this.openingX = openingX;
            this.openingY = openingY;
            this.distance = distance;
            this.flywheelSpeed = flywheelSpeed;
            this.motorPower = motorPower;
        }
    }

    private final List<CalibrationSample> samples = new ArrayList<>();

    // =========================================
    // BUTTON TRACKING
    // =========================================

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastUp = false;
    private boolean lastDown = false;

    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setStartingPose(
                new Pose(
                        INITIAL_X,
                        INITIAL_Y,
                        Math.toRadians(INITIAL_HEADING)
                )
        );

        shooter = hardwareMap.get(
                DcMotorEx.class,
                FLYWHEEL_NAME
        );

        shooter.setPower(0);

        telemetry.addLine("HIVE CALIBRATION READY");
        telemetry.addLine("Position robot and start calibration.");
        telemetry.update();
    }

    // =========================================
    // MAIN LOOP
    // =========================================

    @Override
    public void loop() {

        follower.update();

        // =====================================
        // FLYWHEEL POWER CONTROL
        // =====================================

        if (gamepad1.dpad_up && !lastUp) {
            flywheelPower = Math.min(
                    1.0,
                    flywheelPower + POWER_INCREMENT
            );
        }

        if (gamepad1.dpad_down && !lastDown) {
            flywheelPower = Math.max(
                    0.0,
                    flywheelPower - POWER_INCREMENT
            );
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        shooter.setPower(flywheelPower);

        // =====================================
        // RECORDING TOGGLE
        // =====================================

        if (gamepad1.a && !lastA) {

            recording = !recording;

            if (recording) {
                recordingTimer.reset();
                sampleTimer.reset();
            }
        }

        lastA = gamepad1.a;

        // =====================================
        // CLEAR DATA
        // =====================================

        if (gamepad1.x && !lastX) {
            samples.clear();
        }

        lastX = gamepad1.x;

        // =====================================
        // ROBOT POSITION
        // =====================================

        Pose pose = follower.getPose();

        double robotX = pose.getX();
        double robotY = pose.getY();

        // =====================================
        // FOUR-QUADRANT OPENING CALCULATION
        // =====================================

        double directionX =
                robotX >= HIVE_X ? 1.0 : -1.0;

        double directionY =
                robotY >= HIVE_Y ? 1.0 : -1.0;

        double openingX =
                HIVE_X + directionX * OPENING_OFFSET_X;

        double openingY =
                HIVE_Y + directionY * OPENING_OFFSET_Y;

        double dx = robotX - openingX;
        double dy = robotY - openingY;

        double distance = Math.sqrt(
                dx * dx + dy * dy
        );

        // =====================================
        // CONTINUOUS RECORDING
        // =====================================

        if (recording &&
                sampleTimer.seconds() >= SAMPLE_INTERVAL) {

            samples.add(
                    new CalibrationSample(
                            recordingTimer.seconds(),
                            robotX,
                            robotY,
                            openingX,
                            openingY,
                            distance,
                            shooter.getVelocity(),
                            flywheelPower
                    )
            );

            sampleTimer.reset();
        }

        // =====================================
        // SAVE CSV
        // =====================================

        if (gamepad1.b && !lastB) {
            saveData();
        }

        lastB = gamepad1.b;

        // =====================================
        // TELEMETRY
        // =====================================

        telemetry.addData("Recording", recording);

        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);

        telemetry.addData("Opening X", "%.2f", openingX);
        telemetry.addData("Opening Y", "%.2f", openingY);

        telemetry.addData(
                "Opening Distance",
                "%.2f",
                distance
        );

        telemetry.addData(
                "Flywheel Power",
                "%.2f",
                flywheelPower
        );

        telemetry.addData(
                "Flywheel Velocity (ticks/sec)",
                "%.1f",
                shooter.getVelocity()
        );

        telemetry.addData("Samples", samples.size());

        telemetry.addLine("--------------------------");
        telemetry.addLine("UP/DOWN: CHANGE POWER");
        telemetry.addLine("A: START/STOP RECORDING");
        telemetry.addLine("B: SAVE CSV");
        telemetry.addLine("X: CLEAR DATA");

        telemetry.update();
    }

    // =========================================
    // CSV EXPORT
    // =========================================

    private void saveData() {

        StringBuilder csv = new StringBuilder();

        csv.append(
                "Time,RobotX,RobotY,OpeningX,OpeningY,Distance,FlywheelSpeed,MotorPower\n"
        );

        for (CalibrationSample sample : samples) {

            csv.append(sample.time).append(",");
            csv.append(sample.robotX).append(",");
            csv.append(sample.robotY).append(",");
            csv.append(sample.openingX).append(",");
            csv.append(sample.openingY).append(",");
            csv.append(sample.distance).append(",");
            csv.append(sample.flywheelSpeed).append(",");
            csv.append(sample.motorPower).append("\n");
        }

        File file = AppUtil.getInstance().getSettingsFile(
                "HiveFlywheelCalibration.csv"
        );

        ReadWriteFile.writeFile(file, csv.toString());

        telemetry.addData("CSV Saved", file.getAbsolutePath());
        telemetry.addData("Total Samples", samples.size());
        telemetry.update();
    }

    // =========================================
    // STOP
    // =========================================

    @Override
    public void stop() {

        recording = false;

        shooter.setPower(0);

        if (!samples.isEmpty()) {
            saveData();
        }
    }
}
