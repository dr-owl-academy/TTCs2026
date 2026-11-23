package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

/**
 * Combined FTC Autonomous:
 * 1. Spins 360 degrees to detect and locate the largest ball cluster using Limelight color pipeline.
 * 2. Uses Dijkstra's algorithm to generate a safe path avoiding the Hive legs and forbidden X coordinates.
 * 3. Navigates to and collects the ball cluster with intake.
 * 4. Inspects the Hive tilt using Limelight AI classifier pipeline:
 *    - If Tilted Towards: re-routes safely via Dijkstra to the other side to shoot.
 *    - If Tilted Away: stays and shoots on the current side.
 * 5. Safely navigates to the scoring position and shoots the balls with flywheel and feeder mechanisms.
 */
@Autonomous(name = "Hive Dijkstra Autonomous", group = "Autonomous")
public class HiveDijkstraAutonomous extends OpMode {

    // =========================================================================
    // HARDWARE & PATHING
    // =========================================================================
    private Follower follower;
    private Limelight3A limelight;
    private DijkstraPathPlanner pathPlanner;

    private DcMotor intake;
    private DcMotor flywheel;
    private CRServo leftTransfer;
    private CRServo rightTransfer;
    private Servo shooterHood;

    // Field & Alliance settings
    private boolean blueAlliance = true;
    private final Pose startPose = new Pose(72.0, 72.0, Math.PI / 2.0);

    // =========================================================================
    // VISION CONSTANTS (BALL DETECTION & AI CLASSIFICATION)
    // =========================================================================
    private static final int BALL_PIPELINE = 9;       // Color pipeline for balls
    private static final int AI_HIVE_PIPELINE = 0;    // Neural network classifier for Hive tilt

    // Camera geometry for ball distance estimation
    private static final double HEIGHT_DIFFERENCE = 5.8;   // inches (camera height to ball center)
    private static final double CAMERA_DOWN_ANGLE = 19.9;  // degrees
    private static final double CAMERA_MOUNT_OFFSET = 42.0;// degrees mount offset
    private static final double BALL_STOP_DISTANCE = 2.5;  // inches

    // Driving & Turning parameters
    private static final double SEARCH_TURN_POWER = 0.20;
    private static final double FAST_FORWARD = 0.25;
    private static final double SLOW_FORWARD = 0.12;
    private static final double TURN_KP = 0.015;
    private static final double MIN_TURN_POWER = 0.20;
    private static final double MAX_TURN_POWER = 0.25;
    private static final double CORRECTION_KP = 0.015;
    private static final double MAX_CORRECTION = 0.15;

    // Shooting constants
    private static final double FLYWHEEL_SHOOT_POWER = 0.85;
    private static final double HOOD_SHOOT_POS = 0.015;
    private static final double FEEDER_FEED_POWER = 1.0;
    private static final double INTAKE_COLLECT_POWER = 1.0;

    // =========================================================================
    // STATE MACHINE
    // =========================================================================
    public enum State {
        INIT_SCAN,
        SPIN_SEARCH_BALLS,
        CALCULATE_SAFE_CLUSTER_PATH,
        FOLLOW_PATH_TO_CLUSTER,
        HOMING_COLLECT_BALLS,
        SWITCH_PIPELINE_FOR_HIVE,
        INSPECT_HIVE_TILT,
        CALCULATE_SAFE_SHOOT_PATH,
        FOLLOW_PATH_TO_SHOOT,
        ALIGN_TO_HIVE,
        SHOOT_BALLS,
        COMPLETE
    }

    private State currentState = State.INIT_SCAN;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime pipelineSwitchTimer = new ElapsedTime();

    // Scan tracking variables
    private double lastHeading = 0;
    private double accumulatedRotation = 0;
    private double bestClusterArea = 0;
    private double bestClusterDistance = Double.POSITIVE_INFINITY;
    private double bestClusterTx = 0;
    private Pose bestPoseAtDetection = null;
    private double clusterX = 0;
    private double clusterY = 0;

    // AI Classification
    private String detectedHiveClass = "None";
    private double detectedConfidence = 0.0;
    private boolean shouldSwitchSides = false;

    // Target Shoot Pose
    private Pose targetShootPose = null;
    private PathChain currentPathChain = null;

    // =========================================================================
    // INITIALIZATION
    // =========================================================================
    @Override
    public void init() {
        // 1. Initialize Pedro Pathing follower & Dijkstra planner
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        pathPlanner = new DijkstraPathPlanner();

        // 2. Initialize Limelight
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(BALL_PIPELINE);
        } catch (Exception e) {
            telemetry.addData("Limelight Warning", "Not found or error: " + e.getMessage());
        }

        // 3. Initialize Auxiliary Mechanisms with safe fallbacks
        initMechanisms();

        telemetry.addLine("Ready. Press X on Gamepad 1 for Red, Y for Blue.");
        telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Starting Pose", startPose);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Toggle Alliance in init loop
        if (gamepad1.x) blueAlliance = false;
        if (gamepad1.y) blueAlliance = true;

        telemetry.addData("Selected Alliance", blueAlliance ? "BLUE" : "RED (Press X/Y to toggle)");
        telemetry.addLine("Hive Legs Safe Avoidance: ACTIVE (Dijkstra)");
        telemetry.update();
    }

    @Override
    public void start() {
        if (limelight != null) {
            limelight.start();
        }

        follower.startTeleopDrive();
        follower.setMaxPower(0.65);

        currentState = State.SPIN_SEARCH_BALLS;
        stateTimer.reset();

        lastHeading = follower.getPose().getHeading();
        accumulatedRotation = 0;
        bestClusterArea = 0;
        bestClusterDistance = Double.POSITIVE_INFINITY;
        bestClusterTx = 0;
        bestPoseAtDetection = null;
    }

    // =========================================================================
    // MAIN LOOP
    // =========================================================================
    @Override
    public void loop() {
        // Always update Pedro localization and motors
        follower.update();
        Pose currentPose = follower.getPose();

        if (currentPose == null) {
            telemetry.addData("Error", "Follower pose is null");
            telemetry.update();
            return;
        }

        switch (currentState) {

            // -----------------------------------------------------------------
            // STEP 1: SPIN 360 TO LOCATE LARGEST BALL CLUSTER
            // -----------------------------------------------------------------
            case SPIN_SEARCH_BALLS: {
                double currentHeading = currentPose.getHeading();
                double delta = currentHeading - lastHeading;
                while (delta > Math.PI) delta -= 2 * Math.PI;
                while (delta < -Math.PI) delta += 2 * Math.PI;
                accumulatedRotation += Math.abs(delta);
                lastHeading = currentHeading;

                // Inspect Limelight color results
                if (limelight != null) {
                    LLResult result = limelight.getLatestResult();
                    if (result != null && result.isValid() && !result.getColorResults().isEmpty()) {
                        for (LLResultTypes.ColorResult color : result.getColorResults()) {
                            double area = color.getTargetArea();
                            double distance = calculateHorizontalDistance(color.getTargetYDegrees());

                            // Find the largest area cluster with valid distance
                            if (area > bestClusterArea && distance != Double.POSITIVE_INFINITY) {
                                bestClusterArea = area;
                                bestClusterDistance = distance;
                                bestClusterTx = color.getTargetXDegrees();
                                bestPoseAtDetection = new Pose(
                                        currentPose.getX(),
                                        currentPose.getY(),
                                        currentPose.getHeading()
                                );
                            }
                        }
                    }
                }

                // Continue spinning
                follower.setTeleOpDrive(0, 0, SEARCH_TURN_POWER, true);

                // Check if full 360 spin is completed or timeout reached
                if (accumulatedRotation >= (2 * Math.PI * 0.95) || stateTimer.seconds() > 6.0) {
                    follower.setTeleOpDrive(0, 0, 0, true);

                    if (bestPoseAtDetection != null && bestClusterDistance < Double.POSITIVE_INFINITY) {
                        calculateClusterPosition();
                        currentState = State.CALCULATE_SAFE_CLUSTER_PATH;
                    } else {
                        // Fallback: If no cluster seen, use standard default ball coordinates
                        clusterX = blueAlliance ? 78.0 : 66.0;
                        clusterY = (currentPose.getY() > 72.0) ? 100.0 : 44.0;
                        currentState = State.CALCULATE_SAFE_CLUSTER_PATH;
                    }
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 2: PLAN SAFE PATH TO CLUSTER USING DIJKSTRA
            // -----------------------------------------------------------------
            case CALCULATE_SAFE_CLUSTER_PATH: {
                // Ensure target cluster is within field boundaries and safe
                double targetX = Math.max(12.0, Math.min(132.0, clusterX));
                double targetY = Math.max(12.0, Math.min(132.0, clusterY));

                // If target happens to fall inside Hive leg keepout, nudge it outside
                if (!pathPlanner.isPointSafe(targetX, targetY)) {
                    if (targetX < 72.0) targetX = DijkstraPathPlanner.HIVE_LEG_MIN_X - DijkstraPathPlanner.ROBOT_SAFETY_MARGIN - 2.0;
                    else targetX = DijkstraPathPlanner.HIVE_LEG_MAX_X + DijkstraPathPlanner.ROBOT_SAFETY_MARGIN + 2.0;
                }

                double targetHeading = Math.atan2(targetY - currentPose.getY(), targetX - currentPose.getX());
                Pose goalPose = new Pose(targetX, targetY, targetHeading);

                // Run Dijkstra's algorithm to guarantee robot doesn't pass forbidden Hive leg X-coordinates
                List<Pose> safeWaypoints = pathPlanner.findShortestPath(currentPose, goalPose);
                currentPathChain = pathPlanner.buildPathChain(follower, safeWaypoints, targetHeading);

                if (currentPathChain != null) {
                    follower.setMaxPower(0.55);
                    follower.followPath(currentPathChain, true);
                    currentState = State.FOLLOW_PATH_TO_CLUSTER;
                } else {
                    currentState = State.HOMING_COLLECT_BALLS;
                }
                stateTimer.reset();
                break;
            }

            // -----------------------------------------------------------------
            // STEP 3: FOLLOW SAFE PATH TOWARDS CLUSTER
            // -----------------------------------------------------------------
            case FOLLOW_PATH_TO_CLUSTER: {
                // Check if path follower is finished or close enough
                if (!follower.isBusy() || stateTimer.seconds() > 7.0) {
                    follower.startTeleopDrive();
                    follower.setTeleOpDrive(0, 0, 0, true);
                    currentState = State.HOMING_COLLECT_BALLS;
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 4: HOMING IN & RUN INTAKE TO COLLECT BALLS
            // -----------------------------------------------------------------
            case HOMING_COLLECT_BALLS: {
                startIntake(INTAKE_COLLECT_POWER);

                double dx = clusterX - currentPose.getX();
                double dy = clusterY - currentPose.getY();
                double dist = Math.hypot(dx, dy);

                // Stop condition: collected balls or close enough
                if (dist <= BALL_STOP_DISTANCE || stateTimer.seconds() > 2.5) {
                    follower.setTeleOpDrive(0, 0, 0, true);
                    stopIntake();
                    currentState = State.SWITCH_PIPELINE_FOR_HIVE;
                    pipelineSwitchTimer.reset();
                    stateTimer.reset();
                    break;
                }

                // Steer into ball cluster
                double targetBearing = Math.atan2(dy, dx);
                double headingError = targetBearing - currentPose.getHeading();
                while (headingError > Math.PI) headingError -= 2 * Math.PI;
                while (headingError < -Math.PI) headingError += 2 * Math.PI;

                double forward = (dist > 12.0) ? FAST_FORWARD : SLOW_FORWARD;
                double turn = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, TURN_KP * Math.toDegrees(headingError)));

                follower.setTeleOpDrive(forward, 0, turn, false);
                break;
            }

            // -----------------------------------------------------------------
            // STEP 5: SWITCH LIMELIGHT TO AI CLASSIFIER FOR HIVE TILT
            // -----------------------------------------------------------------
            case SWITCH_PIPELINE_FOR_HIVE: {
                if (limelight != null) {
                    limelight.pipelineSwitch(AI_HIVE_PIPELINE);
                }
                // Allow Limelight 250ms to switch pipeline and capture new frames
                if (pipelineSwitchTimer.seconds() > 0.25) {
                    currentState = State.INSPECT_HIVE_TILT;
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 6: AI VISION INSPECTION: TILTED TOWARDS OR AWAY
            // -----------------------------------------------------------------
            case INSPECT_HIVE_TILT: {
                if (limelight != null) {
                    LLResult result = limelight.getLatestResult();
                    if (result != null && result.isValid()) {
                        List<LLResultTypes.ClassifierResult> detections = result.getClassifierResults();
                        if (detections != null && !detections.isEmpty()) {
                            LLResultTypes.ClassifierResult best = detections.get(0);
                            for (LLResultTypes.ClassifierResult det : detections) {
                                if (det.getConfidence() > best.getConfidence()) {
                                    best = det;
                                }
                            }

                            detectedHiveClass = best.getClassName();
                            detectedConfidence = best.getConfidence();

                            // Decision logic:
                            // "0 Tilt Towards Blue" / contains "Towards" -> Hive tilts towards this side -> GO TO OTHER SIDE TO SHOOT
                            // "1 Tilt Away Blue" / contains "Away" -> Hive tilts away -> SHOOT ON THIS SIDE
                            String lower = detectedHiveClass.toLowerCase();
                            if (lower.contains("towards")) {
                                shouldSwitchSides = true;
                            } else if (lower.contains("away")) {
                                shouldSwitchSides = false;
                            }
                        }
                    }
                }

                // Settle on decision after 0.8s detection period
                if (stateTimer.seconds() > 0.8) {
                    currentState = State.CALCULATE_SAFE_SHOOT_PATH;
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 7: COMPUTE SAFE DIJKSTRA PATH TO CORRECT SHOOTING SIDE
            // -----------------------------------------------------------------
            case CALCULATE_SAFE_SHOOT_PATH: {
                double currentY = currentPose.getY();

                // Select target shooting position based on tilt inspection decision
                if (blueAlliance) {
                    if (shouldSwitchSides) {
                        // Switch sides: If currently Upper (Y > 72), go to Lower. If Lower, go to Upper!
                        targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.BLUE_LOWER_SHOOT : DijkstraPathPlanner.BLUE_UPPER_SHOOT;
                    } else {
                        // Stay on current side to shoot
                        targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.BLUE_UPPER_SHOOT : DijkstraPathPlanner.BLUE_LOWER_SHOOT;
                    }
                } else {
                    // Red Alliance
                    if (shouldSwitchSides) {
                        targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.RED_LOWER_SHOOT : DijkstraPathPlanner.RED_UPPER_SHOOT;
                    } else {
                        targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.RED_UPPER_SHOOT : DijkstraPathPlanner.RED_LOWER_SHOOT;
                    }
                }

                // Run Dijkstra's algorithm to route safely around Hive legs
                List<Pose> safeShootWaypoints = pathPlanner.findShortestPath(currentPose, targetShootPose);
                currentPathChain = pathPlanner.buildPathChain(follower, safeShootWaypoints, targetShootPose.getHeading());

                if (currentPathChain != null) {
                    follower.setMaxPower(0.60);
                    follower.followPath(currentPathChain, true);
                    currentState = State.FOLLOW_PATH_TO_SHOOT;
                } else {
                    currentState = State.SHOOT_BALLS;
                }
                stateTimer.reset();
                break;
            }

            // -----------------------------------------------------------------
            // STEP 8: FOLLOW SAFE PATH TO SHOOT POSITION
            // -----------------------------------------------------------------
            case FOLLOW_PATH_TO_SHOOT: {
                // Wait for Pedro Pathing follower to reach shoot location
                if (!follower.isBusy() || stateTimer.seconds() > 9.0) {
                    follower.startTeleopDrive();
                    follower.setTeleOpDrive(0, 0, 0, true);
                    currentState = State.ALIGN_TO_HIVE;
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 9: ALIGN HEADING TO HIVE GOAL
            // -----------------------------------------------------------------
            case ALIGN_TO_HIVE: {
                double targetH = targetShootPose != null ? targetShootPose.getHeading() : currentPose.getHeading();
                double error = targetH - currentPose.getHeading();
                while (error > Math.PI) error -= 2 * Math.PI;
                while (error < -Math.PI) error += 2 * Math.PI;

                if (Math.abs(Math.toDegrees(error)) < 2.0 || stateTimer.seconds() > 1.5) {
                    follower.setTeleOpDrive(0, 0, 0, true);
                    currentState = State.SHOOT_BALLS;
                    stateTimer.reset();
                } else {
                    double turnPower = Math.max(-0.3, Math.min(0.3, TURN_KP * Math.toDegrees(error)));
                    follower.setTeleOpDrive(0, 0, turnPower, true);
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 10: SPIN UP FLYWHEEL & SHOOT BALLS
            // -----------------------------------------------------------------
            case SHOOT_BALLS: {
                follower.setTeleOpDrive(0, 0, 0, true);
                startFlywheel(FLYWHEEL_SHOOT_POWER);
                setHoodPosition(HOOD_SHOOT_POS);

                // Spin up flywheel for 1.0s, then activate transfer feeder servos
                if (stateTimer.seconds() > 1.0) {
                    startTransfer(FEEDER_FEED_POWER);
                }

                // After 3.5s total shooting time, shutdown
                if (stateTimer.seconds() > 3.5) {
                    stopTransfer();
                    stopFlywheel();
                    currentState = State.COMPLETE;
                    stateTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // STEP 11: COMPLETE & PARK
            // -----------------------------------------------------------------
            case COMPLETE: {
                follower.setTeleOpDrive(0, 0, 0, true);
                stopAllMechanisms();
                break;
            }
        }

        // =====================================================================
        // TELEMETRY
        // =====================================================================
        telemetry.addData("State", currentState);
        telemetry.addData("Timer", String.format("%.1f s", stateTimer.seconds()));
        telemetry.addData("Robot Pose", String.format("X: %.1f, Y: %.1f, H: %.1f deg",
                currentPose.getX(), currentPose.getY(), Math.toDegrees(currentPose.getHeading())));
        telemetry.addData("Cluster Detected", String.format("Area: %.1f, X: %.1f, Y: %.1f",
                bestClusterArea, clusterX, clusterY));
        telemetry.addData("AI Hive Tilt", String.format("%s (%.1f%%)",
                detectedHiveClass, detectedConfidence * 100.0));
        telemetry.addData("Decision", shouldSwitchSides ? "SWITCH TO OTHER SIDE (Dijkstra)" : "STAY THIS SIDE (Shoot)");
        if (targetShootPose != null) {
            telemetry.addData("Target Shoot Pose", String.format("(%.1f, %.1f)", targetShootPose.getX(), targetShootPose.getY()));
        }
        telemetry.update();
    }

    // =========================================================================
    // HELPER METHODS: VISION GEOMETRY & MECHANISMS
    // =========================================================================

    private void calculateClusterPosition() {
        if (bestPoseAtDetection == null) return;
        double robotX = bestPoseAtDetection.getX();
        double robotY = bestPoseAtDetection.getY();
        double robotHeading = bestPoseAtDetection.getHeading();

        double targetBearing = robotHeading + Math.toRadians(bestClusterTx) - Math.toRadians(CAMERA_MOUNT_OFFSET);
        clusterX = robotX + bestClusterDistance * Math.cos(targetBearing);
        clusterY = robotY + bestClusterDistance * Math.sin(targetBearing);
    }

    private double calculateHorizontalDistance(double tyDegrees) {
        double downwardAngle = CAMERA_DOWN_ANGLE - tyDegrees;
        if (downwardAngle <= 0 || downwardAngle >= 90) {
            return Double.POSITIVE_INFINITY;
        }
        return HEIGHT_DIFFERENCE / Math.tan(Math.toRadians(downwardAngle));
    }

    private void initMechanisms() {
        // Intake
        try {
            intake = hardwareMap.get(DcMotor.class, "intake");
        } catch (Exception e1) {
            try { intake = hardwareMap.get(DcMotor.class, "Intake"); } catch (Exception ignored) {}
        }

        // Flywheel / Shooter
        try {
            flywheel = hardwareMap.get(DcMotor.class, "shooter");
        } catch (Exception e0) {
            try {
                flywheel = hardwareMap.get(DcMotor.class, "flywheel");
            } catch (Exception e1) {
                try { flywheel = hardwareMap.get(DcMotor.class, "Flywheel"); }
                catch (Exception e2) {
                    try { flywheel = hardwareMap.get(DcMotor.class, "motor"); } catch (Exception ignored) {}
                }
            }
        }
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Hood Servo
        try {
            shooterHood = hardwareMap.get(Servo.class, "Servo");
        } catch (Exception e1) {
            try { shooterHood = hardwareMap.get(Servo.class, "ShooterHood"); } catch (Exception ignored) {}
        }

        // Feeder Transfer Servos
        try {
            leftTransfer = hardwareMap.get(CRServo.class, "leftTransfer");
            rightTransfer = hardwareMap.get(CRServo.class, "rightTransfer");
            if (rightTransfer != null) {
                rightTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
            }
        } catch (Exception ignored) {}
    }

    private void startIntake(double power) {
        if (intake != null) intake.setPower(power);
    }

    private void stopIntake() {
        if (intake != null) intake.setPower(0);
    }

    private void startFlywheel(double power) {
        if (flywheel != null) flywheel.setPower(power);
    }

    private void stopFlywheel() {
        if (flywheel != null) flywheel.setPower(0);
    }

    private void startTransfer(double power) {
        if (leftTransfer != null) leftTransfer.setPower(power);
        if (rightTransfer != null) rightTransfer.setPower(power);
    }

    private void stopTransfer() {
        if (leftTransfer != null) leftTransfer.setPower(0);
        if (rightTransfer != null) rightTransfer.setPower(0);
    }

    private void setHoodPosition(double pos) {
        if (shooterHood != null) shooterHood.setPosition(pos);
    }

    private void stopAllMechanisms() {
        stopIntake();
        stopFlywheel();
        stopTransfer();
    }

    @Override
    public void stop() {
        follower.setTeleOpDrive(0, 0, 0, true);
        stopAllMechanisms();
        if (limelight != null) {
            limelight.stop();
        }
    }
}
