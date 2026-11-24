
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

@TeleOp(name = "Red River AI Control")
public class REDSIDEDutchThing extends OpMode {

    // =========================================================
    // ROBOT AND OBSTACLE CONSTANTS
    // =========================================================

    private static final double ROBOT_WIDTH = 17.0;
    private static final double ROBOT_LENGTH = 17.0;
    private static final double CLEARANCE = 2.0;

    private static final double HALF_ROBOT =
            Math.max(ROBOT_WIDTH, ROBOT_LENGTH) / 2.0;

    /*
     * These are approximate EXPANDED hive boundaries.
     * They already account for the robot footprint and clearance.
     * Do not expand them a second time.
     *
     * Verify these coordinates against your actual field layout.
     */
    private static final double HIVE_MIN_X = 36.77;
    private static final double HIVE_MAX_X = 107.23;
    private static final double HIVE_MIN_Y = 42.00;
    private static final double HIVE_MAX_Y = 102.00;

    // =========================================================
    // RED RIVER AUTON POINTS
    // =========================================================

    private static final Pose START =
            new Pose(46.4165, 8.3509, Math.toRadians(90));

    private static final Pose POINT1 =
            new Pose(46.3568, 23.9845, Math.toRadians(90.2191));

    private static final Pose POINT2 =
            new Pose(14.815, 12.9082, Math.toRadians(-160.6506));

    private static final Pose POINT3 =
            new Pose(26.0055, 31.3329, Math.toRadians(58.7271));

    private static final Pose POINT4 =
            new Pose(22.1045, 45.9476, Math.toRadians(104.9449));

    private static final Pose POINT5 =
            new Pose(35.0986, 31.9073, Math.toRadians(-47.2162));

    private static final Pose POINT6 =
            new Pose(28.2347, 98.8582, Math.toRadians(95.8536));

    private static final Pose POINT7 =
            new Pose(15.3938, 98.7703, Math.toRadians(-179.6077));

    /*
     * REQUIRED CHECKPOINT ORDER.
     *
     * Every point in this list must be reached.
     * POINT7 is the final checkpoint.
     */
    private final List<Pose> checkpoints = Arrays.asList(
            POINT1,
            POINT2,
            POINT3,
            POINT4,
            POINT5,
            POINT6,
            POINT7
    );

    // =========================================================
    // ROBOT SYSTEMS
    // =========================================================

    private Follower follower;
    private Limelight3A limelight;

    private static final int AI_PIPELINE = 0;

    private enum Mode {
        DRIVER_CONTROL,
        CHECKING_AI,
        RUNNING_PATH
    }

    private Mode mode = Mode.DRIVER_CONTROL;

    private boolean lastA = false;

    private String lastAIClass = "None";
    private double lastAIConfidence = 0.0;

    // =========================================================
    // PATH STORAGE
    // =========================================================

    private List<Pose> route = new ArrayList<>();
    private List<PathChain> paths = new ArrayList<>();

    private int currentPathIndex = 0;

    // Index of the mandatory checkpoint currently being visited.
    private int checkpointIndex = 0;

    // =========================================================
    // INITIALIZATION
    // =========================================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        // Initialize localization at the River Auton START pose.
        follower.setStartingPose(START);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(AI_PIPELINE);
        limelight.start();

        telemetry.addLine("Red River AI Control initialized");
        telemetry.addLine("Drive manually, then press A to classify.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    // =========================================================
    // MAIN LOOP
    // =========================================================

    @Override
    public void loop() {

        follower.update();

        boolean aPressed = gamepad1.a && !lastA;
        lastA = gamepad1.a;

        switch (mode) {

            // -------------------------------------------------
            // MANUAL DRIVER CONTROL
            // -------------------------------------------------

            case DRIVER_CONTROL:

                if (aPressed) {

                    // Stop the robot while Limelight classifies.
                    follower.setTeleOpDrive(0, 0, 0, true);

                    mode = Mode.CHECKING_AI;

                } else {

                    follower.setTeleOpDrive(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x,
                            -gamepad1.right_stick_x,
                            true
                    );
                }

                break;

            // -------------------------------------------------
            // WAIT FOR LIMELIGHT CLASSIFICATION
            // -------------------------------------------------

            case CHECKING_AI:

                follower.setTeleOpDrive(0, 0, 0, true);

                checkAI();

                break;

            // -------------------------------------------------
            // FOLLOW THE CURRENT CHECKPOINT ROUTE
            // -------------------------------------------------

            case RUNNING_PATH:

                runPath();

                break;
        }

        telemetry.addData("Mode", mode);
        telemetry.addData("AI Class", lastAIClass);
        telemetry.addData("AI Confidence", lastAIConfidence);
        telemetry.addData(
                "Checkpoint",
                (checkpointIndex + 1) + " / " + checkpoints.size()
        );
        telemetry.addData("Path Segment", currentPathIndex + 1);
        telemetry.addData("Robot X", follower.getPose().getX());
        telemetry.addData("Robot Y", follower.getPose().getY());

        telemetry.update();
    }

    // =========================================================
    // LIMELIGHT CLASSIFICATION
    // =========================================================

    private void checkAI() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.ClassifierResult> detections =
                result.getClassifierResults();

        if (detections == null || detections.isEmpty()) {
            return;
        }

        // Find the highest-confidence classification.
        LLResultTypes.ClassifierResult best = detections.get(0);

        for (LLResultTypes.ClassifierResult detection : detections) {

            if (detection.getConfidence() > best.getConfidence()) {
                best = detection;
            }
        }

        String className = best.getClassName();

        lastAIClass = className;
        lastAIConfidence = best.getConfidence();

        // Class 0: hive tilted AWAY from robot.
        // Stay where we are and return to manual driving.
        if (className.equalsIgnoreCase("0 Tilt AWAY Red")) {

            returnToDriverControl();

        }

        // Class 1: hive tilted TOWARDS robot.
        // Visit every River checkpoint in order.
        else if (className.equalsIgnoreCase("1 Tilt TOWARDS Red")) {

            checkpointIndex = 0;

            startNextCheckpointRoute();
        }
    }

    // =========================================================
    // START ROUTE TO NEXT REQUIRED CHECKPOINT
    // =========================================================

    private void startNextCheckpointRoute() {

        /*
         * If the robot is already at a checkpoint,
         * count it as reached and move to the next one.
         */
        while (checkpointIndex < checkpoints.size()
                && distance(
                follower.getPose(),
                checkpoints.get(checkpointIndex)
        ) < 0.5) {

            checkpointIndex++;
        }

        // All seven checkpoints have been reached.
        if (checkpointIndex >= checkpoints.size()) {

            returnToDriverControl();
            return;
        }

        Pose currentPose = follower.getPose();

        Pose target = checkpoints.get(checkpointIndex);

        // Calculate a Dijkstra route to THIS checkpoint.
        route = calculateDijkstraRoute(currentPose, target);

        if (route == null || route.size() < 2) {

            telemetry.addData(
                    "ROUTE ERROR",
                    "No safe route to POINT" + (checkpointIndex + 1)
            );

            returnToDriverControl();
            return;
        }

        buildPedroPaths();

        if (paths.isEmpty()) {

            checkpointIndex++;

            startNextCheckpointRoute();
            return;
        }

        currentPathIndex = 0;

        follower.setMaxPower(0.5);

        // Begin the first segment of this checkpoint's route.
        follower.followPath(paths.get(currentPathIndex), true);

        mode = Mode.RUNNING_PATH;
    }

    // =========================================================
    // DIJKSTRA ALGORITHM
    // =========================================================

    private List<Pose> calculateDijkstraRoute(
            Pose current,
            Pose goal
    ) {

        List<Pose> nodes = new ArrayList<>();

        // The robot's actual localized position.
        nodes.add(current);

        /*
         * Use only the supplied RED River Auton points
         * as possible graph waypoints.
         *
         * The destination is always the current mandatory
         * checkpoint, not POINT7 automatically.
         */
        addNodeIfDifferent(nodes, START);
        addNodeIfDifferent(nodes, POINT1);
        addNodeIfDifferent(nodes, POINT2);
        addNodeIfDifferent(nodes, POINT3);
        addNodeIfDifferent(nodes, POINT4);
        addNodeIfDifferent(nodes, POINT5);
        addNodeIfDifferent(nodes, POINT6);

        // Add the current required destination.
        int goalIndex = nodes.size();
        nodes.add(goal);

        int count = nodes.size();

        double[] distances = new double[count];
        int[] previous = new int[count];
        boolean[] visited = new boolean[count];

        Arrays.fill(distances, Double.POSITIVE_INFINITY);
        Arrays.fill(previous, -1);

        distances[0] = 0;

        // Dijkstra shortest-path search.
        for (int i = 0; i < count; i++) {

            int currentNode = -1;

            double shortestDistance = Double.POSITIVE_INFINITY;

            for (int j = 0; j < count; j++) {

                if (!visited[j] && distances[j] < shortestDistance) {

                    shortestDistance = distances[j];
                    currentNode = j;
                }
            }

            if (currentNode == -1) {
                break;
            }

            if (currentNode == goalIndex) {
                break;
            }

            visited[currentNode] = true;

            for (int neighbor = 0; neighbor < count; neighbor++) {

                if (visited[neighbor] || neighbor == currentNode) {
                    continue;
                }

                Pose a = nodes.get(currentNode);
                Pose b = nodes.get(neighbor);

                // Reject edges that cross the expanded hive area.
                if (!isPathSafe(a, b)) {
                    continue;
                }

                double edgeDistance = distance(a, b);

                double newDistance =
                        distances[currentNode] + edgeDistance;

                if (newDistance < distances[neighbor]) {

                    distances[neighbor] = newDistance;
                    previous[neighbor] = currentNode;
                }
            }
        }

        if (distances[goalIndex] == Double.POSITIVE_INFINITY) {
            return null;
        }

        // Reconstruct the shortest route.
        List<Pose> result = new ArrayList<>();

        int node = goalIndex;

        while (node != -1) {

            result.add(nodes.get(node));

            node = previous[node];
        }

        Collections.reverse(result);

        return result;
    }

    private void addNodeIfDifferent(List<Pose> nodes, Pose candidate) {

        for (Pose existing : nodes) {

            if (distance(existing, candidate) < 0.5) {
                return;
            }
        }

        nodes.add(candidate);
    }

    // =========================================================
    // COLLISION CHECKING
    // =========================================================

    private boolean isPathSafe(Pose a, Pose b) {

        double length = distance(a, b);

        // Sample the line every 0.5 inches.
        int samples = Math.max(1, (int) (length / 0.5));

        for (int i = 0; i <= samples; i++) {

            double t = (double) i / samples;

            double x = a.getX() + (b.getX() - a.getX()) * t;
            double y = a.getY() + (b.getY() - a.getY()) * t;

            if (isInsideExpandedHive(x, y)) {
                return false;
            }
        }

        return true;
    }

    private boolean isInsideExpandedHive(double x, double y) {

        // Boundaries already include robot size and clearance.
        return x >= HIVE_MIN_X && x <= HIVE_MAX_X
                && y >= HIVE_MIN_Y && y <= HIVE_MAX_Y;
    }

    // =========================================================
    // CONVERT DIJKSTRA ROUTE TO PEDRO PATHS
    // =========================================================

    private void buildPedroPaths() {

        paths.clear();

        for (int i = 0; i < route.size() - 1; i++) {

            Pose start = route.get(i);
            Pose end = route.get(i + 1);

            if (distance(start, end) < 0.5) {
                continue;
            }

            PathChain path = follower.pathBuilder()

                    .addPath(
                            new BezierLine(start, end)
                    )

                    .setLinearHeadingInterpolation(
                            start.getHeading(),
                            end.getHeading()
                    )

                    .build();

            paths.add(path);
        }
    }

    // =========================================================
    // PATH EXECUTION
    // =========================================================

    private void runPath() {

        // Continue following the current path segment.
        if (follower.isBusy()) {
            return;
        }

        // More segments remain in this checkpoint's route.
        currentPathIndex++;

        if (currentPathIndex < paths.size()) {

            follower.followPath(
                    paths.get(currentPathIndex),
                    true
            );

            return;
        }

        /*
         * The current mandatory checkpoint has been reached.
         * Advance to the next checkpoint and calculate
         * a completely new Dijkstra route.
         */
        checkpointIndex++;

        startNextCheckpointRoute();
    }

    // =========================================================
    // RETURN TO MANUAL CONTROL
    // =========================================================

    private void returnToDriverControl() {

        follower.setMaxPower(1.0);

        follower.startTeleopDrive();

        mode = Mode.DRIVER_CONTROL;
    }

    // =========================================================
    // DISTANCE CALCULATION
    // =========================================================

    private double distance(Pose a, Pose b) {

        double dx = b.getX() - a.getX();
        double dy = b.getY() - a.getY();

        return Math.sqrt(dx * dx + dy * dy);
    }
}
