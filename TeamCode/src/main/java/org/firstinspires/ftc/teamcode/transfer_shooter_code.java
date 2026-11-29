package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "transfer_shooter_code", group = "TeleOp")
public class transfer_shooter_code extends OpMode {

    private DcMotorEx transfer;
    private DcMotorEx shooter;

    // 1.0 is full power. Lower this to spin slower.
    private static final double POWER = 1.0;

    @Override
    public void init() {
        // These names must match your robot configuration
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        // Change FORWARD to REVERSE if a motor spins counterclockwise
        transfer.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.FORWARD);

        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Runs repeatedly from Start until Stop is pressed
        transfer.setPower(POWER);
        shooter.setPower(POWER);

        telemetry.addData("Status", "Running");
        telemetry.addData("Motor 1 Power", transfer.getPower());
        telemetry.addData("Motor 2 Power", shooter.getPower());
    }

    @Override
    public void stop() {
        transfer.setPower(0);
        shooter.setPower(0);
    }
}