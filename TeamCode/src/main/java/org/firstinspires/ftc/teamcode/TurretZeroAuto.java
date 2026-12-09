package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Turret Zero")
public class TurretZeroAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo turret = hardwareMap.get(Servo.class, "turret");

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        turret.setPosition(0.0);

        while (opModeIsActive()) {
            idle();
        }
    }
}
