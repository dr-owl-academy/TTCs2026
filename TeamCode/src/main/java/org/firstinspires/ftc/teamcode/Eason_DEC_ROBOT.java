package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Eason_DEC_ROBOT", group = "StarterBot")
//@Disabled
public class Eason_DEC_ROBOT extends OpMode {
    final double FEED_TIME_SECONDS = 0.50; //The feeder servos run this long when a shot is requested.
    final double STOP_SPEED = 0.0; //We send this power to the servos when we want them to stop.
    final double FULL_SPEED = 1.0;
    private static final double BLUE_GOAL_X = -57.0;
    private static final double BLUE_GOAL_Y = 57.0;

    private static final double RED_GOAL_X = 57.0;
    private static final double RED_GOAL_Y = 57.0;

    /*
     * When we control our launcher motor, we are using encoders. These allow the control system
     * to read the current speed of the motor and apply more or less power to keep it at a constant
     * velocity. Here we are setting the target, and minimum velocity that the launcher should run
     * at. The minimum velocity is a threshold for determining when to fire.
     */
    double kOffset = 0;
    double kTurn = 1.5;
    double driverTurn = 0;


    // Declare OpMode members.
    private DcMotor leftFront = null;
    private DcMotor rightFront = null;
    private DcMotor leftBack = null;
    private DcMotor rightBack = null;
    private DcMotorEx transfer;
    private DcMotorEx intake;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;

    // Change this to your desired starting pose: x, y in inches, heading in radians
    private static final double PINPOINT_IN_PER_TICK = 0.0019684344326;
    private double intakePower = 0.0;
    private boolean lastButtonState = false;

    ElapsedTime feederTimer = new ElapsedTime();

    /*
     * TECH TIP: State Machines
     * We use a "state machine" to control our launcher motor and feeder servos in this program.
     * The first step of a state machine is creating an enum that captures the different "states"
     * that our code can be in.
     * The core advantage of a state machine is that it allows us to continue to loop through all
     * of our code while only running specific code when it's necessary. We can continuously check
     * what "State" our machine is in, run the associated code, and when we are done with that step
     * move on to the next state.
     * This enum is called the "LaunchState". It reflects the current condition of the shooter
     * motor and we move through the enum when the user asks our code to fire a shot.
     * It starts at idle, when the user requests a launch, we enter SPIN_UP where we get the
     * motor up to speed, once it meets a minimum speed then it starts and then ends the launch process.
     * We can use higher level code to cycle through these states. But this allows us to write
     * functions and autonomous routines in a way that avoids loops within loops, and "waits".
     */
    private enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCH,
        LAUNCHING,
    }

    private LaunchState launchState;

    // Setup a variable for each drive wheel to save power level for telemetry
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        launchState = LaunchState.IDLE;

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFront.setZeroPowerBehavior(BRAKE);
        rightFront.setZeroPowerBehavior(BRAKE);
        leftBack.setZeroPowerBehavior(BRAKE);
        rightBack.setZeroPowerBehavior(BRAKE);

        // coach: Initialize PinpointLocalizer with starting pose


        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called arcadeDrive. The arcadeDrive function takes the input from
         * the joysticks, and applies power to the left and right drive motor to move the robot
         * as requested by the driver. "arcade" refers to the control style we're using here.
         * Much like a classic arcade game, when you move the left joystick forward both motors
         * work to drive the robot forward, and when you move the right joystick left and right
         * both motors work to rotate the robot. Combinations of these inputs can be used to create
         * more complex maneuvers.
         */

// hold right bumper to auto-ai

        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        double LFPower = leftFront.getPower();
        double RFPower = rightFront.getPower();
        double LBPower = leftBack.getPower();
        double RBPower = rightBack.getPower();
        // Each press of gamepad 1 button A raises intake power by 0.1 (max 1.0)
        boolean buttonState = gamepad1.a;
        if (buttonState && !lastButtonState) {
            intakePower = Math.min(1.0, intakePower - 0.1);
        }
        lastButtonState = buttonState;

        intake.setPower(intakePower);

        // These motors stay at full power
        transfer.setPower(-1.0);
        pollenShooter.setPower(-1.0);
        nectarShooter.setPower(-1.0);



        /*
        if (gamepad2.dpadUpWasPressed()) {
            LAUNCHER_TARGET_VELOCITY += 10;
        }

        if (gamepad2.dpadDownWasPressed()) {
            LAUNCHER_TARGET_VELOCITY -= 10;
        }
        */

        /*
         * Now we call our "Launch" function.
         */




// Distance to BLUE goal




        // wrap to [-pi, pi]
        //angleError = Math.atan2(Math.sin(angleError), Math.cos(angleError));

        /*
         * Show the state and motor powers
         */

        //telemetry.addData("State", launchState);
        telemetry.addData("LFPower",LFPower);
        telemetry.addData("RFPower",RFPower);
        telemetry.addData("LBPower",LBPower);
        telemetry.addData("RBPower",RBPower);
        telemetry.addData("Intake Power", "%.1f", intakePower);
        telemetry.addData("Transfer Power", 1.0);
        telemetry.addData("Pollen Shooter Power", 1.0);
        telemetry.addData("Nectar Shooter Power", 1.0);
        telemetry.update();

    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        transfer.setPower(0);
        intake.setPower(0);
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);

    }

    void mecanumDrive(double forward, double strafe, double rotate){
        double dimension = Math.max(Math.abs(forward)+Math.abs(strafe)+Math.abs(rotate),1);
        leftFrontPower = (forward+strafe+rotate)/dimension;
        rightFrontPower = (forward-strafe-rotate)/dimension;
        leftBackPower = (forward-strafe+rotate)/dimension;
        rightBackPower = (forward+strafe-rotate)/dimension;

        leftFront.setPower(leftFrontPower);
        rightFront.setPower(rightFrontPower);
        leftBack.setPower(leftBackPower);
        rightBack.setPower(rightBackPower);

        telemetry.addData("forward", forward);
        telemetry.addData("strafe", strafe);
        telemetry.addData("rotate", rotate);
    }
    double velocityFromDistance(double x) {
        // Only clamp minimum (no upper clamp)
        x = Math.max(18, x);
/*
        return  0.0000487634 * x * x * x
                - 0.0120502 * x * x
                + 6.84276 * x
                + 1021.17195;
        */
        return -0.000439386 * x * x * x
                + 0.128207 * x * x
                - 5.0367 * x
                + 1298.79524;
    }
}