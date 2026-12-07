
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;

@TeleOp(name = "Competition TeleOp", group = "Competition")
public class KarimDrivingCode extends OpMode {

    // =========================
    // ALLIANCE CONFIGURATION
    // =========================

    private static final boolean RED_ALLIANCE = true;

    private static final int RED_PIPELINE = 2;
    private static final int BLUE_PIPELINE = 0;

    // =========================
    // DRIVE MOTORS
    // =========================

    private DcMotorEx rightFront;
    private DcMotorEx leftFront;
    private DcMotorEx rightBack;
    private DcMotorEx leftBack;

    // =========================
    // MECHANISM MOTORS
    // =========================

    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    // =========================
    // SERVOS
    // =========================

    // private Servo rightFlower;
    // private Servo leftFlower;

    private Servo turret;
    private Servo pollenHood;
    private Servo nectarHood;

    // =========================
    // LIMELIGHT
    // =========================

    private Limelight3A limelight;

    // =========================
    // FLYWHEEL SETTINGS
    // =========================

    private double pollenPower = 1.0;
    private double nectarPower = 1.0;

    private boolean pollenRunning = false;
    private boolean nectarRunning = false;

    private static final double FLYWHEEL_INCREMENT = 0.1;

    // =========================
    // TURRET SETTINGS
    // =========================

    private double turretPosition = 0.5;

    private static final double TURRET_MANUAL_INCREMENT = 0.005;
    private static final double TURRET_AIM_GAIN = 0.002;

    private static final double AUDIENCE_TARGET_TX = 0.0;
    private static final double NON_AUDIENCE_TARGET_TX = 0.0;

    // =========================
    // HOOD SETTINGS
    // =========================

    private double hoodAngle = 90.0;

    private static final double HOOD_INCREMENT = 5.0;

    private double hoodServoPosition() {
        return hoodAngle / 180.0;
    }

    // =========================
    // FLOWER SERVO SETTINGS
    // =========================

    // Not installed yet. Keep these settings for later.
    // private static final double RIGHT_FLOWER_UP = 1.0;
    // private static final double LEFT_FLOWER_UP = 1.0;

    // private static final double RIGHT_FLOWER_DOWN = 0.0;
    // private static final double LEFT_FLOWER_DOWN = 0.0;

    // =========================
    // BUTTON EDGE DETECTION
    // =========================

    private boolean previousNectarUp = false;
    private boolean previousNectarDown = false;

    private boolean previousPollenUp = false;
    private boolean previousPollenDown = false;

    private boolean previousHoodUp = false;
    private boolean previousHoodDown = false;

    private boolean previousTurretLeft = false;
    private boolean previousTurretRight = false;

    // =========================
    // INITIALIZATION
    // =========================

    @Override
    public void init() {

        // Drive motors
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");

        // Mechanism motors
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        // Servos

        // Flower servos are not installed yet, so do not map them.
        // rightFlower = hardwareMap.get(Servo.class, "rightFlower");
        // leftFlower = hardwareMap.get(Servo.class, "leftFlower");

        turret = hardwareMap.get(Servo.class, "turret");

        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // Set motors to zero power
        rightFront.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        leftBack.setPower(0);

        intake.setPower(0);
        transfer.setPower(0);

        pollenShooter.setPower(0);
        nectarShooter.setPower(0);

        // Initial servo positions
        turret.setPosition(turretPosition);

        pollenHood.setPosition(hoodServoPosition());
        nectarHood.setPosition(hoodServoPosition());

        // Flower servos are not installed yet.
        // rightFlower.setPosition(RIGHT_FLOWER_DOWN);
        // leftFlower.setPosition(LEFT_FLOWER_DOWN);

        // =========================
        // SEPARATE LIMELIGHT DEVICE
        // =========================

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(
                RED_ALLIANCE ? RED_PIPELINE : BLUE_PIPELINE
        );

        limelight.start();

        telemetry.addLine("Competition TeleOp Initialized");
        telemetry.addData("Alliance", RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Limelight Pipeline",
                RED_ALLIANCE ? RED_PIPELINE : BLUE_PIPELINE);

        telemetry.update();
    }

    // =========================
    // MAIN CONTROL LOOP
    // =========================

    @Override
    public void loop() {

        driveControl();
        intakeControl();

        // Flower control disabled until the servos are installed.
        // flowerControl();

        transferControl();
        flywheelControl();
        hoodControl();
        turretControl();

        telemetry.update();
    }

    // =========================
    // GAMEPAD 1: DRIVING
    // =========================

    private void driveControl() {

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rotation = gamepad1.right_stick_x;

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rotation),
                1.0
        );

        double frontLeftPower = (y + x + rotation) / denominator;
        double backLeftPower = (y - x + rotation) / denominator;

        double frontRightPower = (y - x - rotation) / denominator;
        double backRightPower = (y + x - rotation) / denominator;

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);

        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);
    }

    // =========================
    // GAMEPAD 1: INTAKE
    // =========================

    private void intakeControl() {

        if (gamepad1.left_bumper) {

            intake.setPower(0);

        } else {

            double forward = gamepad1.right_trigger;
            double reverse = gamepad1.left_trigger;

            intake.setPower(forward - reverse);
        }

        telemetry.addData("Intake Power", intake.getPower());
    }

    // =========================
    // GAMEPAD 1: FLOWER SERVOS
    // =========================

    // Disabled until rightFlower and leftFlower are installed.
    /*
    private void flowerControl() {

        if (gamepad1.dpad_up) {

            rightFlower.setPosition(RIGHT_FLOWER_UP);
            leftFlower.setPosition(LEFT_FLOWER_UP);

        } else if (gamepad1.dpad_down) {

            rightFlower.setPosition(RIGHT_FLOWER_DOWN);
            leftFlower.setPosition(LEFT_FLOWER_DOWN);
        }
    }
    */

    // =========================
    // GAMEPAD 2: TRANSFER
    // =========================

    private void transferControl() {

        if (gamepad2.b) {

            transfer.setPower(0);

        } else if (gamepad2.right_bumper) {

            transfer.setPower(1.0);

        } else if (gamepad2.left_bumper) {

            transfer.setPower(-1.0);

        } else {

            transfer.setPower(0);
        }

        telemetry.addData("Transfer Power", transfer.getPower());
    }

    // =========================
    // GAMEPAD 2: FLYWHEELS
    // =========================

    private void flywheelControl() {

        // Start pollen flywheel with RT
        if (gamepad2.right_trigger > 0.1) {
            pollenRunning = true;
        }

        // Start nectar flywheel with LT
        if (gamepad2.left_trigger > 0.1) {
            nectarRunning = true;
        }

        // Stop both flywheels with L3 + R3
        if (gamepad2.left_stick_button &&
                gamepad2.right_stick_button) {

            pollenRunning = false;
            nectarRunning = false;
        }

        // Nectar speed adjustment using left joystick
        boolean nectarUp = gamepad2.left_stick_y < -0.5;
        boolean nectarDown = gamepad2.left_stick_y > 0.5;

        if (nectarUp && !previousNectarUp) {
            nectarPower = Math.min(1.0,
                    nectarPower + FLYWHEEL_INCREMENT);
        }

        if (nectarDown && !previousNectarDown) {
            nectarPower = Math.max(0.0,
                    nectarPower - FLYWHEEL_INCREMENT);
        }

        previousNectarUp = nectarUp;
        previousNectarDown = nectarDown;

        // Pollen speed adjustment using right joystick
        boolean pollenUp = gamepad2.right_stick_y < -0.5;
        boolean pollenDown = gamepad2.right_stick_y > 0.5;

        if (pollenUp && !previousPollenUp) {
            pollenPower = Math.min(1.0,
                    pollenPower + FLYWHEEL_INCREMENT);
        }

        if (pollenDown && !previousPollenDown) {
            pollenPower = Math.max(0.0,
                    pollenPower - FLYWHEEL_INCREMENT);
        }

        previousPollenUp = pollenUp;
        previousPollenDown = pollenDown;

        // Apply flywheel powers
        pollenShooter.setPower(
                pollenRunning ? pollenPower : 0
        );

        nectarShooter.setPower(
                nectarRunning ? nectarPower : 0
        );

        telemetry.addData("Pollen Running", pollenRunning);
        telemetry.addData("Pollen Power", pollenPower);

        telemetry.addData("Nectar Running", nectarRunning);
        telemetry.addData("Nectar Power", nectarPower);
    }

    // =========================
    // GAMEPAD 2: HOOD CONTROL
    // =========================

    private void hoodControl() {

        boolean hoodUp = gamepad2.dpad_up;
        boolean hoodDown = gamepad2.dpad_down;

        if (hoodUp && !previousHoodUp) {

            hoodAngle = Math.min(180.0,
                    hoodAngle + HOOD_INCREMENT);
        }

        if (hoodDown && !previousHoodDown) {

            hoodAngle = Math.max(0.0,
                    hoodAngle - HOOD_INCREMENT);
        }

        previousHoodUp = hoodUp;
        previousHoodDown = hoodDown;

        double position = hoodServoPosition();

        pollenHood.setPosition(position);
        nectarHood.setPosition(position);

        telemetry.addData("Hood Angle", hoodAngle);
        telemetry.addData("Hood Servo Position", position);
    }

    // =========================
    // GAMEPAD 2: TURRET
    // =========================

    private void turretControl() {

        boolean manualLeft = gamepad2.dpad_left;
        boolean manualRight = gamepad2.dpad_right;

        // Manual aiming overrides automatic aiming.
        if (manualLeft && !previousTurretLeft) {

            turretPosition -= TURRET_MANUAL_INCREMENT;

        } else if (manualRight && !previousTurretRight) {

            turretPosition += TURRET_MANUAL_INCREMENT;

        } else {

            // Automatic aiming: X = Audience side
            // Y = Non-audience side
            if (gamepad2.x || gamepad2.y) {

                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {

                    double targetOffset;

                    if (gamepad2.x) {
                        targetOffset = AUDIENCE_TARGET_TX;
                    } else {
                        targetOffset = NON_AUDIENCE_TARGET_TX;
                    }

                    double tx = result.getTx();

                    double error = tx - targetOffset;

                    turretPosition -= error * TURRET_AIM_GAIN;

                    telemetry.addData("Auto Aim", "Tracking");
                    telemetry.addData("Target TX", tx);
                    telemetry.addData("Target Offset", targetOffset);

                } else {

                    telemetry.addData("Auto Aim", "Target Not Found");
                }

            } else {

                telemetry.addData("Auto Aim", "Inactive");
            }
        }

        previousTurretLeft = manualLeft;
        previousTurretRight = manualRight;

        // Prevent turret servo from exceeding its limits.
        turretPosition = Math.max(0.0,
                Math.min(1.0, turretPosition));

        turret.setPosition(turretPosition);

        telemetry.addData("Turret Position", turretPosition);
    }

    // =========================
    // STOP
    // =========================

    @Override
    public void stop() {

        rightFront.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        leftBack.setPower(0);

        intake.setPower(0);
        transfer.setPower(0);

        pollenShooter.setPower(0);
        nectarShooter.setPower(0);

        limelight.stop();
    }
}
