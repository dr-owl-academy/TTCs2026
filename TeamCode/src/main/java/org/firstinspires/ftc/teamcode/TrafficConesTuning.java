package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
/*
 * TRAFFIC CONES TUNING CONTROLS
 *
 * RT / LT = right / left trigger.  RB / LB = right / left bumper.
 *
 * GAMEPAD 1 — DRIVE, INTAKE, AND FLOWER
 *   Left stick up/down      Drive forward/backward relative to the robot.
 *   Left stick left/right   Strafe left/right relative to the robot.
 *   Right stick left/right  Turn left/right.
 *   RT                      Increase intake power by 0.10 per press.
 *   LT                      Decrease intake power by 0.10 per press.
 *                           Positive power pulls balls in. Negative power reverses.
 *   X                       Stop the intake motor and reset its power to zero.
 *   RB                      Raise the flower intake by 0.01 per press.
 *   LB                      Lower the flower intake by 0.01 per press.
 *
 * GAMEPAD 1 — SHOOTER GAIN TUNING
 *   A                       Select the pollen shooter for tuning.
 *   B                       Select the nectar shooter for tuning.
 *   D-pad left              Select P (proportional gain).
 *   D-pad right             Select F (feedforward gain).
 *   D-pad up                Increase the selected gain by one step per press.
 *   D-pad down              Decrease the selected gain by one step per press.
 *   Y                       Cycle step size: 0.10 -> 1.00 -> 0.01 -> 0.10.
 *
 *   Starts with pollen selected, F selected, and a step size of 0.10.
 *   Each shooter has its own P and F. Both use I = 0 and D = 0.
 *
 * GAMEPAD 2 — FLYWHEELS AND TRANSFER
 *   RT                      Start the pollen flywheel at its current target speed.
 *   LT                      Start the nectar flywheel at its current target speed.
 *   Right stick up/down     Increase/decrease pollen target by 100 ticks/sec.
 *   Left stick up/down      Increase/decrease nectar target by 100 ticks/sec.
 *                           Return the stick to center before repeating a step.
 *   A                       Stop both flywheels and keep their target speeds.
 *   RB                      Run transfer UP at full power.
 *   LB                      Run transfer DOWN at full power.
 *   B                       Stop transfer.
 *
 *   Both flywheels start OFF with targets of 1700 ticks/sec.
 *   Flywheels and transfer keep running after their start controls are released.
 *
 * GAMEPAD 2 — TURRET AND HOODS
 *   X                       Turn turret left by 0.0014 per press.
 *   Y                       Turn turret right by 0.0014 per press.
 *   D-pad up                Raise pollen hood by 0.017 per press.
 *   D-pad down              Lower pollen hood by 0.017 per press.
 *   D-pad right             Raise nectar hood by 0.017 per press.
 *   D-pad left              Lower nectar hood by 0.017 per press.
 *
 *   Servo steps are in normalized position units (0.0 to 1.0).
 *   At START, the turret, both hoods, and both flower servos are set to 0.50.
 */
@TeleOp(name = "Traffic Cones Tuning", group = "Traffic Cones")
public class TrafficConesTuning extends OpMode {
    private static final double TURRET_START = 0.50;
    private static final double POLLEN_HOOD_START = 0.50, NECTAR_HOOD_START = 0.50;
    private static final double LEFT_FLOWER_START = 0.50, RIGHT_FLOWER_START = 0.50;
    private static final double TRIGGER_THRESHOLD = 0.25, STICK_THRESHOLD = 0.60;

    private Follower follower;
    private DcMotor intake, transfer;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo leftFlower, rightFlower, turret, pollenHood, nectarHood;

    private final Gamepad driver = new Gamepad(), lastDriver = new Gamepad();
    private final Gamepad operator = new Gamepad(), lastOperator = new Gamepad();

    private static final double[] GAIN_STEPS = {0.01, 0.1, 1.0};
    private int gainStepIndex = 1;
    private boolean tunePollen = true, tuneF = true;
    private PIDFCoefficients pollenGains, nectarGains;

    private int intakeTenths;
    private int pollenTarget = 1700, nectarTarget = 1700; // ticks/sec
    private boolean pollenOn, nectarOn;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(9, 9, Math.toRadians(90)));

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setPower(0);
        transfer.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pollenShooter = initShooter("pollenShooter");
        nectarShooter = initShooter("nectarShooter");
        pollenGains = initGains(pollenShooter);
        nectarGains = initGains(nectarShooter);
        leftFlower = initServo("leftFlower", Servo.Direction.FORWARD);
        rightFlower = initServo("rightFlower", Servo.Direction.REVERSE);
        turret = initServo("turret", Servo.Direction.REVERSE);
        pollenHood = initServo("pollenHood", Servo.Direction.FORWARD);
        nectarHood = initServo("nectarHood", Servo.Direction.FORWARD);

        telemetry.addLine("Start pose: (9 in, 9 in, 90 deg)");
        telemetry.update();
    }

    private DcMotorEx initShooter(String name) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0);
        return motor;
    }

    private PIDFCoefficients initGains(DcMotorEx motor) {
        PIDFCoefficients gains = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        return applyGains(motor, gains.p, gains.f);
    }

    private PIDFCoefficients applyGains(DcMotorEx motor, double p, double f) {
        motor.setVelocityPIDFCoefficients(p, 0, 0, f);
        return motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private Servo initServo(String name, Servo.Direction direction) {
        Servo servo = hardwareMap.get(Servo.class, name);
        servo.setDirection(direction);
        return servo;
    }

    @Override
    public void start() {
        turret.setPosition(TURRET_START);
        pollenHood.setPosition(POLLEN_HOOD_START);
        nectarHood.setPosition(NECTAR_HOOD_START);
        leftFlower.setPosition(LEFT_FLOWER_START);
        rightFlower.setPosition(RIGHT_FLOWER_START);
        driver.copy(gamepad1);
        operator.copy(gamepad2);
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        lastDriver.copy(driver);
        lastOperator.copy(operator);
        driver.copy(gamepad1);
        operator.copy(gamepad2);

        follower.setTeleOpDrive(-driver.left_stick_y, -driver.left_stick_x,
                -driver.right_stick_x, true);
        follower.update();

        updateIntake();
        updateTransfer();
        updateGains();
        updateShooters();
        updateServos();
        showTelemetry();
    }

    private static int pressed(boolean now, boolean before) {
        return now && !before ? 1 : 0;
    }

    private static int triggerPress(double now, double before) {
        return pressed(now > TRIGGER_THRESHOLD, before > TRIGGER_THRESHOLD);
    }

    private static int stickStep(double y, double previousY) {
        // FTC stick Y is negative when pushed up.
        return pressed(y < -STICK_THRESHOLD, previousY < -STICK_THRESHOLD)
                - pressed(y > STICK_THRESHOLD, previousY > STICK_THRESHOLD);
    }

    private void updateIntake() {
        int change = triggerPress(driver.right_trigger, lastDriver.right_trigger)
                - triggerPress(driver.left_trigger, lastDriver.left_trigger);
        intakeTenths = driver.x ? 0 : Range.clip(intakeTenths + change, -10, 10);
        intake.setPower(intakeTenths / 10.0);
    }

    private void updateTransfer() {
        if (operator.b) {
            transfer.setPower(0);
        } else if (pressed(operator.right_bumper, lastOperator.right_bumper) == 1) {
            transfer.setPower(1);
        } else if (pressed(operator.left_bumper, lastOperator.left_bumper) == 1) {
            transfer.setPower(-1);
        }
    }

    private void updateGains() {
        if (driver.a) tunePollen = true;
        if (driver.b) tunePollen = false;
        if (driver.dpad_left) tuneF = false;
        if (driver.dpad_right) tuneF = true;
        if (pressed(driver.y, lastDriver.y) == 1) {
            gainStepIndex = (gainStepIndex + 1) % GAIN_STEPS.length;
        }

        int direction = pressed(driver.dpad_up, lastDriver.dpad_up)
                - pressed(driver.dpad_down, lastDriver.dpad_down);
        if (direction == 0) return;

        PIDFCoefficients gains = tunePollen ? pollenGains : nectarGains;
        double change = direction * GAIN_STEPS[gainStepIndex];
        double p = tuneF ? gains.p : Math.max(0, gains.p + change);
        double f = tuneF ? Math.max(0, gains.f + change) : gains.f;
        if (tunePollen) {
            pollenGains = applyGains(pollenShooter, p, f);
        } else {
            nectarGains = applyGains(nectarShooter, p, f);
        }
    }

    private void updateShooters() {
        pollenTarget = Math.max(0, pollenTarget + 100 * stickStep(
                operator.right_stick_y, lastOperator.right_stick_y));
        nectarTarget = Math.max(0, nectarTarget + 100 * stickStep(
                operator.left_stick_y, lastOperator.left_stick_y));

        if (operator.a) {
            pollenOn = false;
            nectarOn = false;
        } else {
            if (triggerPress(operator.right_trigger, lastOperator.right_trigger) == 1) {
                pollenOn = true;
            }
            if (triggerPress(operator.left_trigger, lastOperator.left_trigger) == 1) {
                nectarOn = true;
            }
        }
        pollenShooter.setVelocity(pollenOn ? pollenTarget : 0);
        nectarShooter.setVelocity(nectarOn ? nectarTarget : 0);
    }

    private void updateServos() {
        int flowerStep = pressed(driver.right_bumper, lastDriver.right_bumper)
                - pressed(driver.left_bumper, lastDriver.left_bumper);
        if (flowerStep != 0) {
            double right = rightFlower.getPosition(), left = leftFlower.getPosition();
            // Limit the paired move so both servos travel the same amount.
            double delta = Range.clip(0.01 * flowerStep,
                    Math.max(-right, left - 1), Math.min(1 - right, left));
            rightFlower.setPosition(right + delta);
            leftFlower.setPosition(left - delta);
        }

        moveServo(turret, 0.0014 * (pressed(operator.y, lastOperator.y)
                - pressed(operator.x, lastOperator.x)));
        moveServo(pollenHood, 0.017 * (pressed(operator.dpad_up, lastOperator.dpad_up)
                - pressed(operator.dpad_down, lastOperator.dpad_down)));
        moveServo(nectarHood, 0.017 * (pressed(operator.dpad_right, lastOperator.dpad_right)
                - pressed(operator.dpad_left, lastOperator.dpad_left)));
    }

    private static void moveServo(Servo servo, double delta) {
        if (delta != 0) {
            servo.setPosition(Range.clip(servo.getPosition() + delta, 0, 1));
        }
    }

    private void showTelemetry() {
        Pose pose = follower.getPose();
        telemetry.addData("Pose (X, Y, heading)", "%.2f in, %.2f in, %.1f deg",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("intake power", "%.2f", intake.getPower());
        telemetry.addData("transfer power", "%.2f", transfer.getPower());
        telemetry.addData("pollenShooter (ticks/sec)", "%.0f actual | %d target | %s",
                pollenShooter.getVelocity(), pollenTarget, pollenOn ? "ON" : "OFF");
        telemetry.addData("nectarShooter (ticks/sec)", "%.0f actual | %d target | %s",
                nectarShooter.getVelocity(), nectarTarget, nectarOn ? "ON" : "OFF");
        telemetry.addData("Gamepad 1 tuning", "%s | %s | step %.2f",
                tunePollen ? "pollen" : "nectar", tuneF ? "F" : "P", GAIN_STEPS[gainStepIndex]);
        telemetry.addData("Pollen gains", "P %.3f | F %.3f | I 0 | D 0", pollenGains.p, pollenGains.f);
        telemetry.addData("Nectar gains", "P %.3f | F %.3f | I 0 | D 0", nectarGains.p, nectarGains.f);
        telemetry.addData("pollenHood position", "%.4f", pollenHood.getPosition());
        telemetry.addData("nectarHood position", "%.4f", nectarHood.getPosition());
        telemetry.addData("leftFlower position", "%.4f", leftFlower.getPosition());
        telemetry.addData("rightFlower position", "%.4f", rightFlower.getPosition());
        telemetry.addData("turret position", "%.4f", turret.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        intake.setPower(0);
        transfer.setPower(0);
        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
    }
}