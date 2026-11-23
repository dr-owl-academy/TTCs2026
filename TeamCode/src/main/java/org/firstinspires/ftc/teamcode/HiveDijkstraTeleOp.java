package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

/**
 * Combined TeleOp with Intelligent Autonomous Assist:
 * - Full manual Mecanum drive with Gamepad sticks and D-pad.
 * - Button A: Evaluates Hive tilt via Limelight AI classifier and uses Dijkstra
 *             to safely navigate around Hive legs to the correct shooting side.
 * - Button X: Performs 360-degree scan for largest ball cluster and navigates
 *             safely via Dijkstra to collect balls.
 * - Button B: Emergency abort of any automated path to instantly regain manual control.
 * - Right Trigger / Bumpers: Manual shooter, intake, and transfer control.
 */
@TeleOp(name = "Hive Dijkstra TeleOp Assist", group = "TeleOp")
public class HiveDijkstraTeleOp extends OpMode {

    // Follower and Path Planner
    private Follower follower;
    private Limelight3A limelight;
    private DijkstraPathPlanner pathPlanner;

    // Mechanisms
    private DcMotor intake;
    private DcMotor flywheel;
    private CRServo leftTransfer;
    private CRServo rightTransfer;
    private Servo shooterHood;

    // Pipelines
    private static final int BALL_PIPELINE = 9;
    private static final int AI_HIVE_PIPELINE = 0;

    // Shooting parameters
    private double flywheelPower = 0.80;
    private double hoodPos = 0.015;
    private final double HOOD_STEP = 0.002;

    // TeleOp Assist State
    public enum AssistMode {
        MANUAL,
        SCANNING_FOR_BALLS,
        AUTO_NAV_TO_CLUSTER,
        INSPECTING_HIVE_TILT,
        AUTO_NAV_TO_SHOOT,
        AUTO_SHOOT
    }

    private AssistMode currentAssistMode = AssistMode.MANUAL;
    private final ElapsedTime assistTimer = new ElapsedTime();

    // Scan data
    private double lastHeading = 0;
    private double accumulatedRotation = 0;
    private double bestArea = 0;
    private double bestDistance = Double.POSITIVE_INFINITY;
    private double bestTx = 0;
    private Pose bestPose = null;
    private double clusterX = 0;
    private double clusterY = 0;

    // AI Classification
    private String lastAIClass = "None";
    private double lastAIConfidence = 0.0;
    private boolean blueAlliance = true;

    // Button debouncing
    private boolean lastA = false;
    private boolean lastX = false;
    private boolean lastB = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72.0, 72.0, Math.PI / 2.0));
        pathPlanner = new DijkstraPathPlanner();

        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(BALL_PIPELINE);
        } catch (Exception ignored) {}

        initMechanisms();

        telemetry.addLine("TeleOp Assist Initialized");
        telemetry.addLine("Controls: Stick = Drive | A = AI Hive Nav | X = Ball Cluster Nav | B = Abort");
        telemetry.update();
    }

    @Override
    public void start() {
        if (limelight != null) limelight.start();
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.update();
        Pose currentPose = follower.getPose();

        if (currentPose == null) {
            telemetry.addData("Error", "Follower pose is null");
            telemetry.update();
            return;
        }

        // =====================================================================
        // CONTROLLER BUTTON TRIGGERS
        // =====================================================================
        boolean btnA = gamepad1.a;
        boolean btnX = gamepad1.x;
        boolean btnB = gamepad1.b;

        // Emergency Cancel: Press B to cancel any autonomous assist immediately
        if (btnB && !lastB) {
            currentAssistMode = AssistMode.MANUAL;
            follower.startTeleopDrive();
            stopIntake();
            stopFlywheel();
            stopTransfer();
        }

        // Trigger AI Hive Tilt Evaluation & Dijkstra Re-Route: Press A
        if (btnA && !lastA && currentAssistMode == AssistMode.MANUAL) {
            currentAssistMode = AssistMode.INSPECTING_HIVE_TILT;
            assistTimer.reset();
            if (limelight != null) limelight.pipelineSwitch(AI_HIVE_PIPELINE);
        }

        // Trigger 360 Ball Cluster Scan & Collect: Press X
        if (btnX && !lastX && currentAssistMode == AssistMode.MANUAL) {
            currentAssistMode = AssistMode.SCANNING_FOR_BALLS;
            assistTimer.reset();
            lastHeading = currentPose.getHeading();
            accumulatedRotation = 0;
            bestArea = 0;
            bestDistance = Double.POSITIVE_INFINITY;
            bestPose = null;
            if (limelight != null) limelight.pipelineSwitch(BALL_PIPELINE);
        }

        lastA = btnA;
        lastX = btnX;
        lastB = btnB;

        // =====================================================================
        // ASSIST STATE MACHINE
        // =====================================================================
        switch (currentAssistMode) {

            // -----------------------------------------------------------------
            // MANUAL DRIVING MODE
            // -----------------------------------------------------------------
            case MANUAL: {
                // Stick drive inputs
                double forward = -gamepad1.left_stick_y;
                double strafe = -gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;

                // D-pad micro-adjustments
                if (gamepad1.dpad_up) forward = 0.35;
                else if (gamepad1.dpad_down) forward = -0.35;
                if (gamepad1.dpad_left) strafe = -0.35;
                else if (gamepad1.dpad_right) strafe = 0.35;

                // Active keepout safeguard: Check if projected movement enters Hive leg zone
                double nextX = currentPose.getX() + (strafe * 4.0);
                double nextY = currentPose.getY() + (forward * 4.0);
                if (!pathPlanner.isPointSafe(nextX, nextY)) {
                    // Reduce drive power and display warning to prevent collision with Hive legs
                    forward *= 0.2;
                    strafe *= 0.2;
                    telemetry.addLine("CAUTION: Approaching Hive Legs Keep-out Zone!");
                }

                follower.setTeleOpDrive(forward, strafe, turn, true);

                // Manual Mechanism Controls
                handleManualMechanisms();
                break;
            }

            // -----------------------------------------------------------------
            // ASSIST: 360 SCAN FOR BALL CLUSTER
            // -----------------------------------------------------------------
            case SCANNING_FOR_BALLS: {
                double currentH = currentPose.getHeading();
                double delta = currentH - lastHeading;
                while (delta > Math.PI) delta -= 2 * Math.PI;
                while (delta < -Math.PI) delta += 2 * Math.PI;
                accumulatedRotation += Math.abs(delta);
                lastHeading = currentH;

                if (limelight != null) {
                    LLResult res = limelight.getLatestResult();
                    if (res != null && res.isValid() && !res.getColorResults().isEmpty()) {
                        for (LLResultTypes.ColorResult color : res.getColorResults()) {
                            double area = color.getTargetArea();
                            double dist = calculateHorizontalDistance(color.getTargetYDegrees());
                            if (area > bestArea && dist != Double.POSITIVE_INFINITY) {
                                bestArea = area;
                                bestDistance = dist;
                                bestTx = color.getTargetXDegrees();
                                bestPose = new Pose(currentPose.getX(), currentPose.getY(), currentPose.getHeading());
                            }
                        }
                    }
                }

                follower.setTeleOpDrive(0, 0, 0.22, true);

                if (accumulatedRotation >= 2 * Math.PI || assistTimer.seconds() > 6.0) {
                    follower.setTeleOpDrive(0, 0, 0, true);
                    if (bestPose != null && bestDistance < Double.POSITIVE_INFINITY) {
                        double bearing = bestPose.getHeading() + Math.toRadians(bestTx) - Math.toRadians(42.0);
                        clusterX = bestPose.getX() + bestDistance * Math.cos(bearing);
                        clusterY = bestPose.getY() + bestDistance * Math.sin(bearing);

                        // Calculate Dijkstra safe path to cluster
                        Pose goalPose = new Pose(clusterX, clusterY, bearing);
                        List<Pose> safeWaypoints = pathPlanner.findShortestPath(currentPose, goalPose);
                        PathChain chain = pathPlanner.buildPathChain(follower, safeWaypoints, bearing);

                        if (chain != null) {
                            follower.setMaxPower(0.55);
                            follower.followPath(chain, true);
                            currentAssistMode = AssistMode.AUTO_NAV_TO_CLUSTER;
                        } else {
                            currentAssistMode = AssistMode.MANUAL;
                            follower.startTeleopDrive();
                        }
                    } else {
                        currentAssistMode = AssistMode.MANUAL;
                        follower.startTeleopDrive();
                    }
                    assistTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // ASSIST: NAVIGATE SAFELY TO CLUSTER & INTAKE
            // -----------------------------------------------------------------
            case AUTO_NAV_TO_CLUSTER: {
                startIntake(1.0);
                if (!follower.isBusy() || assistTimer.seconds() > 8.0) {
                    currentAssistMode = AssistMode.MANUAL;
                    follower.startTeleopDrive();
                    stopIntake();
                }
                break;
            }

            // -----------------------------------------------------------------
            // ASSIST: INSPECT HIVE TILT (AI CLASSIFIER)
            // -----------------------------------------------------------------
            case INSPECTING_HIVE_TILT: {
                follower.setTeleOpDrive(0, 0, 0, true);

                if (limelight != null) {
                    LLResult res = limelight.getLatestResult();
                    if (res != null && res.isValid()) {
                        List<LLResultTypes.ClassifierResult> detections = res.getClassifierResults();
                        if (detections != null && !detections.isEmpty()) {
                            LLResultTypes.ClassifierResult best = detections.get(0);
                            for (LLResultTypes.ClassifierResult det : detections) {
                                if (det.getConfidence() > best.getConfidence()) best = det;
                            }
                            lastAIClass = best.getClassName();
                            lastAIConfidence = best.getConfidence();
                        }
                    }
                }

                if (assistTimer.seconds() > 0.6) {
                    // Decision logic:
                    boolean switchSides = lastAIClass.toLowerCase().contains("towards");
                    double currentY = currentPose.getY();

                    Pose targetShootPose;
                    if (blueAlliance) {
                        if (switchSides) {
                            targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.BLUE_LOWER_SHOOT : DijkstraPathPlanner.BLUE_UPPER_SHOOT;
                        } else {
                            targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.BLUE_UPPER_SHOOT : DijkstraPathPlanner.BLUE_LOWER_SHOOT;
                        }
                    } else {
                        if (switchSides) {
                            targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.RED_LOWER_SHOOT : DijkstraPathPlanner.RED_UPPER_SHOOT;
                        } else {
                            targetShootPose = (currentY > 72.0) ? DijkstraPathPlanner.RED_UPPER_SHOOT : DijkstraPathPlanner.RED_LOWER_SHOOT;
                        }
                    }

                    // Dijkstra path planning avoiding Hive legs
                    List<Pose> safeShootWaypoints = pathPlanner.findShortestPath(currentPose, targetShootPose);
                    PathChain chain = pathPlanner.buildPathChain(follower, safeShootWaypoints, targetShootPose.getHeading());

                    if (chain != null) {
                        follower.setMaxPower(0.60);
                        follower.followPath(chain, true);
                        currentAssistMode = AssistMode.AUTO_NAV_TO_SHOOT;
                    } else {
                        currentAssistMode = AssistMode.MANUAL;
                        follower.startTeleopDrive();
                    }
                    assistTimer.reset();
                }
                break;
            }

            // -----------------------------------------------------------------
            // ASSIST: FOLLOW DIJKSTRA PATH TO SHOOT POSITION
            // -----------------------------------------------------------------
            case AUTO_NAV_TO_SHOOT: {
                if (!follower.isBusy() || assistTimer.seconds() > 9.0) {
                    currentAssistMode = AssistMode.MANUAL;
                    follower.startTeleopDrive();
                }
                break;
            }

            default:
                currentAssistMode = AssistMode.MANUAL;
                follower.startTeleopDrive();
                break;
        }

        // =====================================================================
        // TELEMETRY
        // =====================================================================
        telemetry.addData("Assist Mode", currentAssistMode);
        telemetry.addData("Robot Pose", String.format("X: %.1f, Y: %.1f, H: %.1f deg",
                currentPose.getX(), currentPose.getY(), Math.toDegrees(currentPose.getHeading())));
        telemetry.addData("AI Classification", String.format("%s (%.1f%%)", lastAIClass, lastAIConfidence * 100));
        telemetry.addData("Flywheel Power", String.format("%.2f", flywheelPower));
        telemetry.addData("Hood Position", String.format("%.4f", hoodPos));
        telemetry.update();
    }

    private void handleManualMechanisms() {
        // Intake control: Right bumper = forward, Left bumper = reverse
        if (gamepad1.right_bumper) {
            startIntake(1.0);
        } else if (gamepad1.left_bumper) {
            startIntake(-1.0);
        } else {
            stopIntake();
        }

        // Shooter flywheel: Right trigger = spin up
        double trigger = gamepad1.right_trigger;
        if (trigger > 0.1) {
            startFlywheel(flywheelPower);
        } else {
            stopFlywheel();
        }

        // Transfer / Feeder: Left trigger = feed balls into flywheel
        if (gamepad1.left_trigger > 0.1) {
            startTransfer(1.0);
        } else {
            stopTransfer();
        }

        // Hood adjustments: Gamepad 2 D-pad up/down (or Gamepad 1 with modifier)
        if (gamepad1.dpad_up && gamepad1.y) {
            hoodPos = Math.min(0.028, hoodPos + HOOD_STEP);
            setHoodPosition(hoodPos);
        } else if (gamepad1.dpad_down && gamepad1.y) {
            hoodPos = Math.max(0.002, hoodPos - HOOD_STEP);
            setHoodPosition(hoodPos);
        }
    }

    private double calculateHorizontalDistance(double tyDegrees) {
        double downwardAngle = 19.9 - tyDegrees;
        if (downwardAngle <= 0 || downwardAngle >= 90) return Double.POSITIVE_INFINITY;
        return 5.8 / Math.tan(Math.toRadians(downwardAngle));
    }

    private void initMechanisms() {
        try { intake = hardwareMap.get(DcMotor.class, "intake"); }
        catch (Exception e) { try { intake = hardwareMap.get(DcMotor.class, "Intake"); } catch (Exception ignored) {} }

        try { flywheel = hardwareMap.get(DcMotor.class, "shooter"); }
        catch (Exception e0) {
            try { flywheel = hardwareMap.get(DcMotor.class, "flywheel"); }
            catch (Exception e) {
                try { flywheel = hardwareMap.get(DcMotor.class, "Flywheel"); }
                catch (Exception ex) { try { flywheel = hardwareMap.get(DcMotor.class, "motor"); } catch (Exception ignored) {} }
            }
        }
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        try { shooterHood = hardwareMap.get(Servo.class, "Servo"); }
        catch (Exception e) { try { shooterHood = hardwareMap.get(Servo.class, "ShooterHood"); } catch (Exception ignored) {} }

        try {
            leftTransfer = hardwareMap.get(CRServo.class, "leftTransfer");
            rightTransfer = hardwareMap.get(CRServo.class, "rightTransfer");
            if (rightTransfer != null) rightTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        } catch (Exception ignored) {}
    }

    private void startIntake(double power) { if (intake != null) intake.setPower(power); }
    private void stopIntake() { if (intake != null) intake.setPower(0); }
    private void startFlywheel(double power) { if (flywheel != null) flywheel.setPower(power); }
    private void stopFlywheel() { if (flywheel != null) flywheel.setPower(0); }
    private void startTransfer(double power) {
        if (leftTransfer != null) leftTransfer.setPower(power);
        if (rightTransfer != null) rightTransfer.setPower(power);
    }
    private void stopTransfer() {
        if (leftTransfer != null) leftTransfer.setPower(0);
        if (rightTransfer != null) rightTransfer.setPower(0);
    }
    private void setHoodPosition(double pos) { if (shooterHood != null) shooterHood.setPosition(pos); }

    @Override
    public void stop() {
        follower.setTeleOpDrive(0, 0, 0, true);
        stopIntake();
        stopFlywheel();
        stopTransfer();
        if (limelight != null) limelight.stop();
    }
}
