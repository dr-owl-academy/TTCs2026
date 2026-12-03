package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "lower blue side auton")
public class hardautonlowerblueside extends OpMode {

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
            new Pose(117, 9, Math.toRadians(90));

    private static final Pose DRIVE_START_POSE =
            new Pose(103, 30, Math.toRadians(-90)); //accidentally added extra

    private static final Pose TARGET_POSE =
            new Pose(94, 13, Math.toRadians(-90));

    private static final Pose FOURTH_POSE =
            new Pose(85, 29, Math.toRadians(90));

    private static final Pose FIFTH_POSE =
            new Pose(115, 19, Math.toRadians(90));

    private static final Pose SIXTH_POSE =
            new Pose(121, 131, Math.toRadians(0));

    private static final Pose SEVENTH_POSE =
            new Pose(121, 131, Math.toRadians(-125));

    private static final Pose EIGHTH_POSE =
            new Pose(107, 41, Math.toRadians(0));

    private static final Pose NINTH_POSE =
            new Pose(112, 101, Math.toRadians(0));

    private static final Pose TENTH_POSE =
            new Pose(85, 114, Math.toRadians(-90));
    private static final Pose ELEVENTH_POSE =
            new Pose(128, 94, Math.toRadians(0));
    private static final Pose TWELFTH_POSE =
            new Pose(120, 94, Math.toRadians(-90));
    private static final Pose EIGHTEENTH_POSE =
            new Pose(128, 47.484, Math.toRadians(-90));


    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setStartingPose(START_POSE);

        // Reduced power for testing.
        follower.setMaxPower(1);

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

        paths[8] = makeConstantPath(NINTH_POSE, TENTH_POSE);

        paths[9] = makeConstantPath(TENTH_POSE, ELEVENTH_POSE);

        paths[10] = makeConstantPath(ELEVENTH_POSE, TWELFTH_POSE);
        paths[11] = makeConstantPath(TWELFTH_POSE, EIGHTEENTH_POSE);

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
                    follower.turnTo(Math.toRadians(-1));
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
                    follower.turnTo(Math.toRadians(-108));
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
                    follower.turnTo(Math.toRadians(113));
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
                    follower.turnTo(Math.toRadians(116));
                    autoState = AutoState.PATH9;
                }
                break;

            case PATH9:
                if (!follower.isBusy()) {
                    follower.followPath(paths[8], true);
                    autoState = AutoState.PATH10;
                }
                break;
            case PATH10:
                if (!follower.isBusy()) {
                    follower.turnTo(Math.toRadians(70));
                    autoState = AutoState.PATH11;
                }
                break;
            case PATH11:
                if (!follower.isBusy()) {
                    follower.followPath(paths[10], true);
                    autoState = AutoState.PATH12;
                }
                break;
            case PATH12:
                if (!follower.isBusy()) {
                    follower.turnTo(Math.toRadians(104));
                    autoState = AutoState.PATH13;
                }
                break;
            case PATH13:
                if (!follower.isBusy()) {
                    follower.followPath(paths[11], true);
                    autoState = AutoState.PATH14;
                }
                break;


            case PATH14:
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
