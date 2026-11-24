
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Top_Red_Path_NoMiss")
public class Top_Red_Path_NoMiss extends OpMode {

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
        COMPLETE
    }

    private Follower follower;

    private PathChain[] paths = new PathChain[11];

    private AutoState autoState = AutoState.PATH1;

    // =====================================
    // POSES
    // =====================================

    private static final Pose START =
            new Pose(60.486, 132.8379, Math.toRadians(270));

    private static final Pose PATH1_END =
            new Pose(55.6155, 126.4882, Math.toRadians(270));

    private static final Pose POINT2_START =
            new Pose(55.6155, 126.4882, Math.toRadians(90));

    private static final Pose POINT2 =
            new Pose(47.2927, 122.9834, Math.toRadians(90));

    private static final Pose POINT3 =
            new Pose(28.3577, 84.1438, Math.toRadians(-115.9901));

    private static final Pose POINT4 =
            new Pose(37.3937, 24.1601, Math.toRadians(-81.4333));

    private static final Pose POINT5 =
            new Pose(41.1106, 27.4925, Math.toRadians(41.8779));

    private static final Pose POINT6 =
            new Pose(16.3738, 42.6807, Math.toRadians(148.4506));

    private static final Pose POINT7 =
            new Pose(44.379, 118.2371, Math.toRadians(69.6626));

    private static final Pose POINT8 =
            new Pose(43.5458, 114.4561, Math.toRadians(-102.426));

    private static final Pose POINT9 =
            new Pose(15.9252, 19.2896, Math.toRadians(-106.1846));

    private static final Pose POINT10_START =
            new Pose(15.9252, 19.2896, Math.toRadians(40));

    private static final Pose POINT10 =
            new Pose(25.9865, 18.9051, Math.toRadians(40));

    private static final Pose POINT11_START =
            new Pose(25.9865, 18.9051, Math.toRadians(0));

    private static final Pose POINT11 =
            new Pose(10.3498, 106.1891, Math.toRadians(180));


    // =====================================
    // INITIALIZATION
    // =====================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setStartingPose(START);
        follower.setMaxPower(0.5);

        buildPaths();

        autoState = AutoState.PATH1;

        telemetry.addLine("River Auton Ready");
        telemetry.update();
    }


    // =====================================
    // START
    // =====================================

    @Override
    public void start() {

        autoState = AutoState.PATH1;

    }


    // =====================================
    // MAIN LOOP
    // =====================================

    @Override
    public void loop() {

        follower.update();

        autonomousPathUpdate();

        Pose currentPose = follower.getPose();

        telemetry.addData("X", currentPose.getX());
        telemetry.addData("Y", currentPose.getY());

        telemetry.addData(
                "Heading",
                Math.toDegrees(currentPose.getHeading())
        );

        telemetry.addData("State", autoState);
        telemetry.addData("Follower Busy", follower.isBusy());

        if (autoState == AutoState.COMPLETE) {
            telemetry.addLine("Autonomous Complete");
        }

        telemetry.update();
    }


    // =====================================
    // BUILD PATHS
    // =====================================

    private void buildPaths() {

        // PATH 1
        paths[0] = makePath(START, PATH1_END);

        // PATH 2
        paths[1] = makePath(POINT2_START, POINT2);

        // PATH 3
        paths[2] = makeTangentPath(POINT2, POINT3);

        // PATH 4
        paths[3] = makeTangentPath(POINT3, POINT4);

        // PATH 5
        paths[4] = makeTangentPath(POINT4, POINT5);

        // PATH 6
        paths[5] = makeTangentPath(POINT5, POINT6);

        // PATH 7
        paths[6] = makeTangentPath(POINT6, POINT7);

        // PATH 8
        paths[7] = makeTangentPath(POINT7, POINT8);

        // PATH 9
        paths[8] = makeTangentPath(POINT8, POINT9);

        // PATH 10
        paths[9] = makePath(POINT10_START, POINT10);

        // PATH 11
        paths[10] = makePath(POINT11_START, POINT11);
    }


    // =====================================
    // LINEAR HEADING PATH
    // =====================================

    private PathChain makePath(Pose start, Pose end) {

        return follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setLinearHeadingInterpolation(
                        start.getHeading(),
                        end.getHeading()
                )
                .build();
    }


    // =====================================
    // TANGENT PATH
    // =====================================

    private PathChain makeTangentPath(Pose start, Pose end) {

        return follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setTangentHeadingInterpolation()
                .build();
    }


    // =====================================
    // FSM
    // =====================================

    private void autonomousPathUpdate() {

        switch (autoState) {

            case PATH1:

                if (!follower.isBusy()) {
                    follower.followPath(paths[0], true);
                    autoState = AutoState.PATH2;
                }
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
                    autoState = AutoState.COMPLETE;
                }
                break;


            case COMPLETE:

                break;
        }
    }
}
