package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Intake Power Test")
public class IntakePowerTeleop extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        int powerTenths = 0;
        boolean previousUp = false;
        boolean previousDown = false;

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;

            if (gamepad1.x) {
                powerTenths = 0;
            } else if (up && !previousUp && !down) {
                powerTenths = Math.min(10, powerTenths + 1);
            } else if (down && !previousDown && !up) {
                powerTenths = Math.max(-10, powerTenths - 1);
            }

            previousUp = up;
            previousDown = down;

            double power = powerTenths / 10.0;
            intake.setPower(power);
            telemetry.addData("Intake power", "%.1f", power);
            telemetry.update();
            idle();
        }

        intake.setPower(0);
    }
}