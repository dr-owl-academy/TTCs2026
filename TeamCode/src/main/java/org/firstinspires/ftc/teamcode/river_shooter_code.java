package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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

    // Button edge tracking so it only changes once per press
    private boolean lastUp = false;
    private boolean lastDown = false;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDFCoefficients);
        shooter.setVelocity(0);

        transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setPower(1.0);   // max power while program is running

        telemetry.addLine("Flywheel Speed Adjust ready");
        telemetry.addLine("D-pad UP = increase speed");
        telemetry.addLine("D-pad DOWN = decrease speed");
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

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // Apply the target velocity
        shooter.setVelocity(targetVelocity);

        // Telemetry
        telemetry.addData("Target Velocity", "%.0f ticks/sec", targetVelocity);
        telemetry.addData("Actual Velocity", "%.0f ticks/sec", shooter.getVelocity());
        telemetry.addLine("D-pad UP = +speed | D-pad DOWN = -speed");
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        transfer.setPower(0);   // stops when program turns off
    }
}