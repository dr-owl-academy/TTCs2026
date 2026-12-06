package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "transfer_shooter_code", group = "TeleOp")
public class transfer_shooter_code extends OpMode {

    private DcMotor transfer;
    private DcMotor intake;
    private DcMotorEx pollenshooter;
    private DcMotorEx nectarshooter;

    // Intake power in tenths (0 to 10), which avoids decimal rounding errors
    private int intakeLevel = 0;

    // Whether A was held on the previous loop
    private boolean lastA = false;

    @Override
    public void init() {
        // These names must match the robot configuration exactly
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenshooter = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        nectarshooter = hardwareMap.get(DcMotorEx.class, "nectarshooter");
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Add 0.1 once per press of A, up to a maximum of 1.0
        boolean currentA = gamepad1.a;
        if (currentA && !lastA && intakeLevel < 10) {
            intakeLevel++;
        }
        lastA = currentA;

        double intakePower = intakeLevel / 10.0;

        intake.setPower(-intakePower);
        transfer.setPower(-1.0);
        pollenshooter.setPower(-0.8);
        nectarshooter.setPower(-0.8);

        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Transfer Power", transfer.getPower());
        telemetry.addData("Shooter Power", pollenshooter.getPower());
    }

    @Override
    public void stop() {
        intake.setPower(0);
        transfer.setPower(0);
        pollenshooter.setPower(0);
        nectarshooter.setPower(0);
    }
}