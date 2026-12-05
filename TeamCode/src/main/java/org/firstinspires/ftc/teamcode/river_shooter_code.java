package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "river_shooter_code", group = "TeleOp")
public class river_shooter_code extends OpMode {

    private DcMotorEx shooter;
    private DcMotor transfer;

    // Motor names in robot configuration
    private static final String SHOOTER_NAME = "pollenShooter";
    private static final String TRANSFER_NAME = "transfer";

    // Your PIDF coefficients
    public static PIDFCoefficients flywheelPIDFCoefficients = new PIDFCoefficients(2.5, 0, 0, 13.67);

    // Current target velocity in ticks per second
    private double targetVelocity = 0;

    // How much the speed changes each time you press D-pad up or down
    private static final double VELOCITY_STEP = 50;

    // Button edge tracking
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastA = false;

    // Transfer direction state (true = reverse, false = forward)
    private boolean transferReversed = true;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDFCoefficients);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setVelocity(0);

        transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setPower(1.0);

        telemetry.addLine("Flywheel Speed Adjust ready");
        telemetry.addLine("D-pad UP = increase speed");
        telemetry.addLine("D-pad DOWN = decrease speed");
        telemetry.addLine("A = reverse transfer");
        telemetry.update();
    }

    @Override
    public void loop() {
        // D-pad up increases speed
        if (gamepad1.dpad_up && !lastUp) {
            targetVelocity += VELOCITY_STEP;
        }

        // D-pad down decreases speed (won't go below 0)
        if (gamepad1.dpad_down && !lastDown) {
            targetVelocity = Math.max(0, targetVelocity - VELOCITY_STEP);
        }

        // A button toggles transfer direction
        if (gamepad1.a && !lastA) {
            transferReversed = !transferReversed;
            if (transferReversed) {
                transfer.setDirection(DcMotor.Direction.REVERSE);
            } else {
                transfer.setDirection(DcMotor.Direction.FORWARD);
            }
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastA = gamepad1.a;

        // Apply the target velocity
        shooter.setVelocity(targetVelocity);

        // Telemetry
        telemetry.addData("Target Velocity", "%.0f ticks/sec", targetVelocity);
        telemetry.addData("Actual Velocity", "%.0f ticks/sec", shooter.getVelocity());
        telemetry.addData("Transfer", transferReversed ? "REVERSE" : "FORWARD");
        telemetry.addLine("D-pad UP/DOWN = speed | A = reverse transfer");
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        transfer.setPower(0);
    }
}