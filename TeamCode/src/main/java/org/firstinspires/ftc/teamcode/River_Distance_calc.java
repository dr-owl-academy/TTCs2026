import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Data Collection - Pedro", group = "Testing")
public class DataCollectionPedro extends OpMode {

    private DcMotorEx flywheel;
    private double targetSpeed = 1000;

    // Your Pedro Pathing follower (adjust to how you initialize it)
    private Follower follower;

    // HIVE coordinates (change to match your field)
    private static final double HIVE_X = 72.0;
    private static final double HIVE_Y = 72.0;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize your Pedro Pathing follower here
        // follower = new Follower(...);
    }

    @Override
    public void loop() {
        // Update Pedro Pathing so pose stays current
        follower.update();

        // Change speed with d-pad
        if (gamepad1.dpad_up)   targetSpeed += 10;
        if (gamepad1.dpad_down) targetSpeed -= 10;
        targetSpeed = Math.max(0, Math.min(3000, targetSpeed));

        flywheel.setVelocity(targetSpeed);

        // Get current pose from Pedro Pathing
        Pose currentPose = follower.getPose();
        double dist = Math.hypot(HIVE_X - currentPose.getX(), HIVE_Y - currentPose.getY());

        telemetry.addData("Distance to HIVE", dist);
        telemetry.addData("Target Velocity", targetSpeed);
        telemetry.addData("Actual Velocity", flywheel.getVelocity());
        telemetry.addLine("When shot scores, write down Distance and Target Velocity");
        telemetry.update();
    }
}