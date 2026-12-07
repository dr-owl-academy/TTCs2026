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

    private static final String SHOOTER_NAME = "pollenShooter";
    private static final String SHOOTER2 = "nectarShooter";
    private static final String TRANSFER_NAME = "transfer";

    public static PIDFCoefficients pollenflywheelPIDFCoefficients = new PIDFCoefficients(2.5, 0, 0, 13.67);

    private double targetVelocity = 0;
    private static final double VELOCITY_STEP = 50;

    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastA = false;

    // Starts in reverse. First A press = forward, second A press = reverse again
    private boolean transferIsForward = false;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenflywheelPIDFCoefficients);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setVelocity(0);

        transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        transfer.setDirection(DcMotor.Direction.REVERSE);   // starts reversed
        transfer.setPower(1.0);

        telemetry.addLine("A = toggle transfer (forward / reverse)");
        telemetry.update();
    }

    @Override
    public void loop() {
        // D-pad speed control
        if (gamepad1.dpad_up && !lastUp) {
            targetVelocity += VELOCITY_STEP;
        }
        if (gamepad1.dpad_down && !lastDown) {
            targetVelocity = Math.max(0, targetVelocity - VELOCITY_STEP);
        }

        // Press A once = set to FORWARD
        // Press A again = set back to REVERSE
        if (gamepad1.a && !lastA) {
            transferIsForward = !transferIsForward;

            transfer.setPower(0);
            if (transferIsForward) {
                transfer.setDirection(DcMotor.Direction.FORWARD);
            } else {
                transfer.setDirection(DcMotor.Direction.REVERSE);
            }
            transfer.setPower(1.0);
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastA = gamepad1.a;

        shooter.setVelocity(targetVelocity);

        telemetry.addData("Target Velocity", "%.0f ticks/sec", targetVelocity);
        telemetry.addData("Actual Velocity", "%.0f ticks/sec", shooter.getVelocity());
        telemetry.addData("Transfer", transferIsForward ? "FORWARD" : "REVERSE");
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setVelocity(0);
        transfer.setPower(0);
    }
}