package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class river_intake_0 extends LinearOpMode {
    private Servo turret;

    @Override
    public void runOpMode() {
        // Initialize the servo
        turret = hardwareMap.get(Servo.class, "turret");

        // Wait for the driver to press Play
        waitForStart();

        // Move to position 0
        turret.setPosition(0);
    }
}