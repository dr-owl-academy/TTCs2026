package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class river_intake_0 extends LinearOpMode {
    private Servo turret;

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(Servo.class, "turret");


        turret.setPosition(0);

        waitForStart();


        while (opModeIsActive()) {
            turret.setPosition(0);
            telemetry.addData("Turret Position", turret.getPosition());
            telemetry.update();
        }
    }
}