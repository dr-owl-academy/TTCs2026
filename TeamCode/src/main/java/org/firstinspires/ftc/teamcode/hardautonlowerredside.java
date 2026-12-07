package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "lower red side auton")
public class hardautonlowerredside extends OpMode {

    private enum AutoState {
        PATH1,
        PATH2,
        PATH3,
        PATH4,
        PATH5,
        PATH6,
        PATH7,
        PATH8,
        PATH9,
        PATH10,
        PATH11,
        PATH12,
        PATH13,
        PATH14,
        PATH15,
        PATH16,
        PATH17,
        PATH18,
        COMPLETE
    }

    private Follower follower;
    private Pose debugTarget = START_POSE;
    private String debugAction = "Waiting to Start";

    private PathChain[] paths = new PathChain[18]; //sets up pathchain for multiple paths
    //start FSM state
    private AutoState autoState = AutoState.PATH1;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(52.77, 8.88, Math.toRadians(90));

    private static final Pose DRIVE_START_POSE =
            new Pose(52.89, 13.74, Math.toRadians(89)); //accidentally added extra

    private static final Pose TARGET_POSE =
            new Pose(14.85, 14.53, Math.toRadians(180));

    private static final Pose FOURTH_POSE =
            new Pose(24.23, 34.31, Math.toRadians(65));

    private static final Pose FIFTH_POSE =
            new Pose(14.39, 47.09, Math.toRadians(128));

    private static final Pose SIXTH_POSE =
            new Pose(44.75, 121.62, Math.toRadians(-112));

    private static final Pose SEVENTH_POSE =
            new Pose(45.43, 128.67, Math.toRadians(84));

    private static final Pose EIGHTH_POSE =
            new Pose(52.53, 108.94, Math.toRadians(110));

    private static final Pose NINTH_POSE =
            new Pose(12.9, 100.58, Math.toRadians(-168));



    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setStartingPose(START_POSE);

        // Reduced power for testing.
        follower.setMaxPower(0.5);

        buildPaths();

        autoState = AutoState.PATH1;

        telemetry.addLine("Autonomous ready");
        telemetry.update();
    }


    @Override
    public void start() {
        autoState = AutoState.PATH1;
    } //redundant line, only used to reset state when auton begins


    @Override
    public void loop() {

        // Update Pedro Pathing every loop.
        follower.update();

        // Run autonomous state machine.
        autonomousPathUpdate();

        Pose currentPose = follower.getPose();

        telemetry.addData("X", currentPose.getX());
        telemetry.addData("Y", currentPose.getY());

        telemetry.addData(
                "Heading (degrees)",
                Math.toDegrees(currentPose.getHeading())
        );

        telemetry.addData("State", autoState);
        telemetry.addData("Follower Busy", follower.isBusy());
//helps with debug, shows if robot is moving or not or if it is still running the path
        if (autoState == AutoState.COMPLETE) {
            telemetry.addLine("Autonomous complete");
        }

        telemetry.update();
    }


    @Override
    public void stop() {
        // No additional cleanup required.
    }


    // =========================================
    // BUILD ALL PATHS
    // Each path gets its own starting and ending
    // heading from its Pose coordinates.
    // =========================================

    private void buildPaths() {

        paths[0] = makeConstantPath(START_POSE, DRIVE_START_POSE);

        paths[1] = makeConstantPath(DRIVE_START_POSE, TARGET_POSE);

        paths[2] = makeConstantPath(TARGET_POSE, FOURTH_POSE);

        paths[3] = makeConstantPath(FOURTH_POSE, FIFTH_POSE);

        paths[4] = makeConstantPath(FIFTH_POSE, SIXTH_POSE);

        paths[5] = makeConstantPath(SIXTH_POSE, SEVENTH_POSE);

        paths[6] = makeConstantPath(SEVENTH_POSE, EIGHTH_POSE);

        paths[7] = makeConstantPath(EIGHTH_POSE, NINTH_POSE);



    } //builds all the paths in order for robot to move to correct heading while driving to next path


    // Creates a path that interpolates heading between poses.
    private PathChain makeConstantPath(Pose start, Pose end) {

        return follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setConstantHeadingInterpolation(
                        start.getHeading()
                )
                .build();
    }//designs the path builder for auton instead of writing same code for every path


    // =========================================
    // AUTONOMOUS STATE MACHINE
    // =========================================

    private void autonomousPathUpdate() {

        switch (autoState) {

            case PATH1:
                follower.followPath(paths[0], true);
                autoState = AutoState.PATH2;
                break;

            case PATH2:
                if (!follower.isBusy()) {
                    follower.followPath(paths[1], true);
                    autoState = AutoState.PATH3;
                }
                break;

            case PATH3:
                if (!follower.isBusy()) {
                    follower.followPath(paths[2], true);
                    autoState = AutoState.PATH4;
                }
                break;

            case PATH4:
                if (!follower.isBusy()) {
                    follower.followPath(paths[3], true);
                    autoState = AutoState.PATH5;
                }
                break;

            case PATH5:
                if (!follower.isBusy()) {
                    follower.followPath(paths[4], true);
                    autoState = AutoState.PATH6;
                }
                break;

            case PATH6:
                if (!follower.isBusy()) {
                    follower.followPath(paths[5], true);
                    autoState = AutoState.PATH7;
                }
                break;

            case PATH7:
                if (!follower.isBusy()) {
                    follower.followPath(paths[6], true);
                    autoState = AutoState.PATH8;
                }
                break;

            case PATH8:
                if (!follower.isBusy()) {
                    follower.followPath(paths[7], true);
                    autoState = AutoState.PATH9;
                }
                break;


            case PATH9:
                if (!follower.isBusy()) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Autonomous has finished.
                break;
        }
    }
}
