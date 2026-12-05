package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "DanielSimpleAuton1original")
public class hardautonupperredside extends OpMode {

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
        PATH19,
        PATH20,
        PATH21,
        PATH22,
        PATH23,
        PATH24,
        PATH25,
        PATH26,
        PATH27,
        PATH28,
        COMPLETE
    }

    private Follower follower;
    private Pose debugTarget = START_POSE;
    private String debugAction = "Waiting to Start";

    private PathChain[] paths = new PathChain[28]; //sets up pathchain for multiple paths
    //start FSM state
    private AutoState autoState = AutoState.PATH1;

    // =========================================
    // ROBOT POSES for FSM
    // Pose format: X, Y, heading in radians
    // =========================================

    private static final Pose START_POSE =
            new Pose(66.51, 132.45, Math.toRadians(270));

    private static final Pose DRIVE_START_POSE =
            new Pose(57.93, 115.47, Math.toRadians(270)); //accidentally added extra

    private static final Pose TARGET_POSE =
            new Pose(53.74, 124.9, Math.toRadians(114));

    private static final Pose FOURTH_POSE =
            new Pose(50.85, 29.67, Math.toRadians(84));

    private static final Pose FIFTH_POSE =
            new Pose(38.69, 121.06, Math.toRadians(0));

    private static final Pose SIXTH_POSE =
            new Pose(30.86, 109.91, Math.toRadians(0));

    private static final Pose SEVENTH_POSE =
            new Pose(29.93, 93.83, Math.toRadians(0));

    private static final Pose EIGHTH_POSE =
            new Pose(28.93, 77.72, Math.toRadians(0));

    private static final Pose NINTH_POSE =
            new Pose(29.45, 61.57, Math.toRadians(0));

    private static final Pose TENTH_POSE =
            new Pose(31.72, 45.54, Math.toRadians(0));
    private static final Pose ELEVENTH_POSE =
            new Pose(38.5, 31.06, Math.toRadians(0));
    private static final Pose TWELFTH_POSE =
            new Pose(50.85, 29.67, Math.toRadians(270));
    private static final Pose THIRTEENTH_POSE =
            new Pose(10.48, 10.83, Math.toRadians(270));
    private static final Pose FOURTEENTH_POSE =
            new Pose(10.48, 10.83, Math.toRadians(270));
    private static final Pose FIFTEENTH_POSE =
            new Pose(47.26, 122.98, Math.toRadians(270));
    private static final Pose SIXTEENTH_POSE =
            new Pose(12.48, 27.31, Math.toRadians(0));
    private static final Pose SEVENTEENTH_POSE =
            new Pose(15.79, 43.41, Math.toRadians(0));
    private static final Pose EIGHTEENTH_POSE =
            new Pose(18.17, 59.69, Math.toRadians(0));
    private static final Pose NINETEENTH_POSE =
            new Pose(20.55, 76.04, Math.toRadians(0));
    private static final Pose TWENTY_POSE =
            new Pose(22.11, 92.51, Math.toRadians(0));
    private static final Pose TWENTYONE_POSE =
            new Pose(27.55, 107.11, Math.toRadians(0));
    private static final Pose TWENTYTWO_POSE =
            new Pose(41.24, 121.06, Math.toRadians(0));
    private static final Pose TWENTYTHREE_POSE =
            new Pose(47.26, 122.98, Math.toRadians(0));
    private static final Pose TWENTYFOUR_POSE =
            new Pose(18.55, 47.62, Math.toRadians(180));
    private static final Pose TWENTYFIVE_POSE =
            new Pose(18.55, 47.62, Math.toRadians(70));
    private static final Pose TWENTYSIX_POSE =
            new Pose(45.21, 19.03, Math.toRadians(70));
    private static final Pose TWENTYSEVEN_POSE =
            new Pose(45.21, 19.03, Math.toRadians(0));
    private static final Pose TWENTYEIGHT_POSE =
            new Pose(13.3, 105.16, Math.toRadians(180));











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

        paths[8] = makeConstantPath(NINTH_POSE, TENTH_POSE);

        paths[9] = makeConstantPath(TENTH_POSE, ELEVENTH_POSE);

        paths[10] = makeConstantPath(ELEVENTH_POSE, TWELFTH_POSE);

        paths[11] = makeConstantPath(TWELFTH_POSE, THIRTEENTH_POSE);

        paths[12] = makeConstantPath(THIRTEENTH_POSE, FOURTEENTH_POSE);

        paths[13] = makeConstantPath(FOURTEENTH_POSE, FIFTEENTH_POSE);

        paths[14] = makeConstantPath(FIFTEENTH_POSE, SIXTEENTH_POSE);

        paths[15] = makeConstantPath(SIXTEENTH_POSE, SEVENTEENTH_POSE);

        paths[16] = makeConstantPath(SEVENTEENTH_POSE, EIGHTEENTH_POSE);
        paths[17] = makeConstantPath(EIGHTEENTH_POSE, NINETEENTH_POSE);
        paths[18] = makeConstantPath(NINETEENTH_POSE, TWENTY_POSE);
        paths[19] = makeConstantPath(TWENTY_POSE, TWENTYONE_POSE);
        paths[20] = makeConstantPath(TWENTYONE_POSE, TWENTYTWO_POSE);
        paths[21] = makeConstantPath(TWENTYTWO_POSE, TWENTYTHREE_POSE);
        paths[22] = makeConstantPath(TWENTYTHREE_POSE, TWENTYFOUR_POSE);
        paths[23] = makeConstantPath(TWENTYFOUR_POSE, TWENTYFIVE_POSE);
        paths[24] = makeConstantPath(TWENTYFIVE_POSE, TWENTYSIX_POSE);
        paths[25] = makeConstantPath(TWENTYSIX_POSE, TWENTYSEVEN_POSE);
        paths[26] = makeConstantPath(TWENTYSEVEN_POSE, TWENTYEIGHT_POSE);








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
                    follower.followPath(paths[8], true);
                    autoState = AutoState.PATH10;
                }
                break;
            case PATH10:
                if (!follower.isBusy()) {
                    follower.followPath(paths[9], true);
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
                    follower.followPath(paths[11], true);
                    autoState = AutoState.PATH13;
                }
                break;
            case PATH13:
                if (!follower.isBusy()) {
                    follower.followPath(paths[12], true);
                    autoState = AutoState.PATH14;
                }
                break;
            case PATH14:
                if (!follower.isBusy()) {
                    follower.followPath(paths[13], true);
                    autoState = AutoState.PATH15;
                }
                break;
            case PATH15:
                if (!follower.isBusy()) {
                    follower.followPath(paths[14], true);
                    autoState = AutoState.PATH16;
                }
                break;
            case PATH16:
                if (!follower.isBusy()) {
                    follower.followPath(paths[15], true);
                    autoState = AutoState.PATH17;
                }
                break;
            case PATH17:
                if (!follower.isBusy()) {
                    follower.followPath(paths[16], true);
                    autoState = AutoState.PATH18;
                }
                break;
                case PATH18:
                if (!follower.isBusy()) {
                    follower.followPath(paths[17], true);
                    autoState = AutoState.PATH19;
                }
                break;
                case PATH19:
                if (!follower.isBusy()) {
                    follower.followPath(paths[18], true);
                    autoState = AutoState.PATH20;
                }
                break;
                case PATH20:
                if (!follower.isBusy()) {
                    follower.followPath(paths[19], true);
                    autoState = AutoState.PATH21;
                }
                break;
                case PATH21:
                if (!follower.isBusy()) {
                    follower.followPath(paths[20], true);
                    autoState = AutoState.PATH22;
                }
                break;
                case PATH22:
                if (!follower.isBusy()) {
                    follower.followPath(paths[21], true);
                    autoState = AutoState.PATH23;
                }
                break;
                case PATH23:
                if (!follower.isBusy()) {
                    follower.followPath(paths[22], true);
                    autoState = AutoState.PATH24;
                }
                break;
                case PATH24:
                if (!follower.isBusy()) {
                    follower.followPath(paths[23], true);
                    autoState = AutoState.PATH25;
                }
                break;
                case PATH25:
                if (!follower.isBusy()) {
                    follower.followPath(paths[24], true);
                    autoState = AutoState.PATH26;
                }
                break;
                case PATH26:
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