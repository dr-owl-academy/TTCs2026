package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Eason_Turret_0")
public class Eason_Turret_0 extends LinearOpMode {

    private Servo turret;

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(Servo.class, "turret");

        // Turn the turret servo to position 0 as soon as the code starts (at INIT)
        turret.setPosition(0);

        waitForStart();

        // Command position 0 again once Play is pressed
        turret.setPosition(0);

        while (opModeIsActive()) {
            telemetry.addData("Turret position", turret.getPosition());
            telemetry.update();
        }
    }
}