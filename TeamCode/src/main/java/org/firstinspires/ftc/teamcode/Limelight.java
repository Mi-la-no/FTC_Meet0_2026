package org.firstinspires.ftc.teamcode;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
@Configurable
@Autonomous(name = "Pollen Search Auto Sequel", group = "Autonomous")
public class Limelight extends OpMode {
    // =========================================
    // HARDWARE
    // =========================================
    private Follower follower;
    private Limelight3A limelight;
    private DcMotor intakeFront;
    private TelemetryManager telemetryM;
    public static Pose startingPose = new Pose(0,0,0);
    // =========================================
    // SEARCH SETTINGS
    // =========================================
    // Used only when no pollen target is currently detected.
    // The robot checks Limelight first; there is no separate startup spin.
    public static double SEARCH_TURN = 0.20;
    // =========================================
    // LIMELIGHT CLUSTERING SETTINGS
    // =========================================
    // Two pollen detections belong to the same cluster when they are
    // within this many image pixels of one another.
    public static double CLUSTER_RADIUS_PIXELS = 70.0;
    // Ignore detections below this confidence score.
    public static double CONFIDENCE_THRESHOLD = 0.25;
    // =========================================
    // ALIGNMENT SETTINGS
    // =========================================
    public static double TURN_KP = 0.015;
    public static double MAX_TURN = 0.28;
    public static double ALIGN_TURN_POWER = 0.12;
    public static double CENTER_TOLERANCE = 5.0;
    public static double MAJOR_TURN_THRESHOLD = 18.0;
    // =========================================
    // MOVEMENT SETTINGS
    // =========================================
    public static double FORWARD_POWER = 0.34;
    // =========================================
    // INTAKE SETTINGS
    // =========================================
    public static double INTAKE_POWER = -0.75;
    // =========================================
    // TIMING SETTINGS
    // =========================================
    public static double CONFIRM_SECONDS = 0.15;
    public static double LOST_SECONDS = 0.80;
    public static double AUTO_LIMIT_SECONDS = 29.0;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime lostTimer = new ElapsedTime();
    // =========================================
    // STATES
    // =========================================
    private enum SearchState {
        SEARCHING,
        CONFIRMING,
        TRACKING,
        FINISHED
    }
    private SearchState state = SearchState.SEARCHING;
    // =========================================
    // VISION DATA
    // =========================================
    private int pollenVisible = 0;
    private int rawDetectionCount = 0;
    private int selectedClusterCount = 0;
    private double targetAngle = 0.0;
    private boolean targetFound = false;
    private boolean confirmingHadGap = false;
    private String selectedCluster = "NONE";
    private String behavior = "Initializing";
    // Drive command telemetry
    private double lastForward = 0.0;
    private double lastStrafe = 0.0;
    private double lastTurn = 0.0;
    // =========================================
    // INITIALIZATION
    // =========================================
    @Override
    public void init() {
        // Uses your existing Constants.java.
        // Both left motors remain REVERSE, as configured there.
        follower = Constants.create(hardwareMap);
        follower.setPose(startingPose);
        follower.update();
        intakeFront = hardwareMap.get(
                DcMotor.class,
                "IntakeFront"
        );
        intakeFront.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        intakeFront.setPower(0.0);
        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
        limelight.pipelineSwitch(0);
        limelight.start();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addLine("Pollen Search Auto Ready");
        telemetry.addLine("Limelight Pipeline 0 Ready");
        telemetry.addLine("No startup spin sequence");
        telemetry.addLine("Strafe Command Locked at Zero");
        telemetry.addData(
                "Limelight Connected",
                limelight.isConnected()
        );
        telemetry.update();
    }
    // =========================================
    // START
    // =========================================
    @Override
    public void start() {
        autoTimer.reset();
        stateTimer.reset();
        lostTimer.reset();
        state = SearchState.SEARCHING;
        confirmingHadGap = false;
        // Intake runs continuously during autonomous.
        intakeFront.setPower(INTAKE_POWER);
    }
    // =========================================
    // MAIN LOOP
    // =========================================
    @Override
    public void loop() {
        follower.update();
        // Autonomous safety cutoff.
        if (autoTimer.seconds() >= AUTO_LIMIT_SECONDS) {
            behavior = "Autonomous time limit reached";
            stopRobot();
            updateTelemetry();
            return;
        }
        if (state == SearchState.FINISHED) {
            updateTelemetry();
            return;
        }
        // Always inspect the latest Limelight frame before deciding to turn.
        readVision();
        // Only forward and turn are controlled here.
        // Strafe is ALWAYS commanded as zero.
        double forward = 0.0;
        double turn = 0.0;
        switch (state) {
            // =================================
            // SEARCHING
            // =================================
            case SEARCHING:
                if (targetFound) {
                    state = SearchState.CONFIRMING;
                    stateTimer.reset();
                    lostTimer.reset();
                    confirmingHadGap = false;
                    behavior = "Pollen cluster found - confirming";
                } else {
                    // Rotate only because no pollen cluster was found.
                    forward = 0.0;
                    turn = SEARCH_TURN;
                    behavior = "Searching for pollen";
                }
                break;
            // =================================
            // CONFIRMING
            // =================================
            case CONFIRMING:
                if (targetFound) {
                    lostTimer.reset();
                    // Require continuous detection for CONFIRM_SECONDS.
                    if (confirmingHadGap) {
                        stateTimer.reset();
                        confirmingHadGap = false;
                    }
                    if (stateTimer.seconds() >= CONFIRM_SECONDS) {
                        state = SearchState.TRACKING;
                        behavior = "Pollen cluster confirmed - aligning";
                    } else {
                        behavior = "Confirming pollen cluster";
                    }
                } else {
                    confirmingHadGap = true;
                    if (lostTimer.seconds() >= LOST_SECONDS) {
                        state = SearchState.SEARCHING;
                        behavior = "Pollen lost - searching again";
                    } else {
                        behavior = "Waiting for pollen detection";
                    }
                }
                break;
            // =================================
            // ALIGNMENT AND APPROACH
            // =================================
            case TRACKING:
                if (targetFound) {
                    lostTimer.reset();
                    double angleError = Math.abs(targetAngle);
                    // CASE 1: Selected cluster is far off-center.
                    // Rotate in place to point toward the cluster.
                    if (angleError > MAJOR_TURN_THRESHOLD) {
                        forward = 0.0;
                        turn = -Range.clip(
                                targetAngle * TURN_KP,
                                -MAX_TURN,
                                MAX_TURN
                        );
                        behavior = "Major alignment - rotating toward cluster";
                    }
                    // CASE 2: Selected cluster is slightly off-center.
                    // Make a smaller correction.
                    else if (angleError > CENTER_TOLERANCE) {
                        forward = 0.0;
                        turn = -Math.copySign(
                                Math.min(
                                        ALIGN_TURN_POWER,
                                        Math.abs(targetAngle * TURN_KP)
                                ),
                                targetAngle
                        );
                        behavior = "Fine alignment - centering cluster";
                    }
                    // CASE 3: Cluster is centered.
                    // Drive straight forward to collect pollen.
                    else {
                        forward = FORWARD_POWER;
                        turn = 0.0;
                        behavior = "Cluster centered - collecting pollen";
                    }
                } else {
                    // Do not keep driving forward when Limelight loses the cluster.
                    forward = 0.0;
                    turn = 0.0;
                    if (lostTimer.seconds() >= LOST_SECONDS) {
                        state = SearchState.SEARCHING;
                        behavior = "Pollen cluster lost - searching again";
                    } else {
                        behavior = "Stopped - trying to reacquire cluster";
                    }
                }
                break;
            // =================================
            // FINISHED
            // =================================
            case FINISHED:
                stopRobot();
                updateTelemetry();
                return;
        }
        // =====================================
        // CONTINUOUS INTAKE
        // =====================================
        intakeFront.setPower(INTAKE_POWER);
        // =====================================
        // DRIVE COMMAND
        // =====================================
        // Preserve your working drive setup:
        // - no position-hold correction
        // - no strafe calculation
        // - literal 0.0 strafe in every state
        // - same false drive-mode argument from your uploaded code
        lastForward = forward;
        lastStrafe = 0.0;
        lastTurn = turn;
        follower.manual(
                forward,
                0.0,
                turn
        );
        updateTelemetry();
    }
    // =========================================
    // LIMELIGHT NEURAL DETECTOR + CLUSTERING
    // =========================================
    private void readVision() {
        pollenVisible = 0;
        rawDetectionCount = 0;
        selectedClusterCount = 0;
        targetAngle = 0.0;
        selectedCluster = "NONE";
        targetFound = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        List<LLResultTypes.DetectorResult> detections =
                result.getDetectorResults();
        if (detections == null || detections.isEmpty()) {
            return;
        }
        rawDetectionCount = detections.size();
        // Keep only confident pollen detections. Nectar and all other
        // classes are intentionally ignored.
        ArrayList<LLResultTypes.DetectorResult> pollen =
                new ArrayList<>();
        for (LLResultTypes.DetectorResult detection : detections) {
            String className = detection.getClassName();
            if (className == null) {
                continue;
            }
            className = className.trim().toLowerCase(Locale.US);
            if (!className.equals("pollen")) {
                continue;
            }
            if (detection.getConfidence() < CONFIDENCE_THRESHOLD) {
                continue;
            }
            double x = detection.getTargetXPixels();
            double y = detection.getTargetYPixels();
            double angle = detection.getTargetXDegreesNoCrosshair();
            // Skip invalid coordinates so they cannot corrupt clustering.
            if (Double.isNaN(x) || Double.isInfinite(x)
                    || Double.isNaN(y) || Double.isInfinite(y)
                    || Double.isNaN(angle) || Double.isInfinite(angle)) {
                continue;
            }
            pollen.add(detection);
        }
        pollenVisible = pollen.size();
        if (pollen.isEmpty()) {
            return;
        }
        // Find connected clusters. If A is close to B and B is close to C,
        // all three detections belong to the same cluster.
        boolean[] visited = new boolean[pollen.size()];
        int bestClusterSize = 0;
        double bestAngleSum = 0.0;
        for (int i = 0; i < pollen.size(); i++) {
            if (visited[i]) {
                continue;
            }
            ArrayList<Integer> queue = new ArrayList<>();
            queue.add(i);
            visited[i] = true;
            int clusterSize = 0;
            double angleSum = 0.0;
            // Breadth-first search through detections connected by proximity.
            for (int q = 0; q < queue.size(); q++) {
                int currentIndex = queue.get(q);
                LLResultTypes.DetectorResult current =
                        pollen.get(currentIndex);
                clusterSize++;
                angleSum += current.getTargetXDegreesNoCrosshair();
                double currentX = current.getTargetXPixels();
                double currentY = current.getTargetYPixels();
                for (int j = 0; j < pollen.size(); j++) {
                    if (visited[j]) {
                        continue;
                    }
                    LLResultTypes.DetectorResult candidate =
                            pollen.get(j);
                    double candidateX = candidate.getTargetXPixels();
                    double candidateY = candidate.getTargetYPixels();
                    double distance = Math.hypot(
                            currentX - candidateX,
                            currentY - candidateY
                    );
                    if (distance <= CLUSTER_RADIUS_PIXELS) {
                        visited[j] = true;
                        queue.add(j);
                    }
                }
            }
            // Select the cluster containing the most pollen detections.
            // If two clusters tie, prefer the one closer to the camera center.
            double clusterAverageAngle = angleSum / clusterSize;
            double bestAverageAngle = bestClusterSize > 0
                    ? bestAngleSum / bestClusterSize
                    : Double.POSITIVE_INFINITY;
            if (clusterSize > bestClusterSize
                    || (clusterSize == bestClusterSize
                    && Math.abs(clusterAverageAngle) < Math.abs(bestAverageAngle))) {
                bestClusterSize = clusterSize;
                bestAngleSum = angleSum;
            }
        }
        // Aim toward the average horizontal angle of the largest cluster.
        if (bestClusterSize > 0) {
            selectedClusterCount = bestClusterSize;
            targetAngle = bestAngleSum / bestClusterSize;
            targetFound = true;
            selectedCluster = "Largest pollen cluster";
        }
    }
    // =========================================
    // TELEMETRY
    // =========================================
    private void updateTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("Behavior", behavior);
        telemetry.addData(
                "Limelight Connected",
                limelight != null && limelight.isConnected()
        );
        telemetry.addData("Raw Detections", rawDetectionCount);
        telemetry.addData("Pollen Detections", pollenVisible);
        telemetry.addData("Selected Cluster", selectedCluster);
        telemetry.addData("Selected Cluster Size", selectedClusterCount);
        telemetry.addData(
                "Cluster Average Angle",
                "%.2f degrees",
                targetAngle
        );
        telemetry.addData(
                "Forward Command",
                "%.2f",
                lastForward
        );
        telemetry.addData(
                "Strafe Command",
                "%.2f",
                lastStrafe
        );
        telemetry.addData(
                "Turn Command",
                "%.2f",
                lastTurn
        );
        telemetry.addData(
                "Elapsed Time",
                "%.1f seconds",
                autoTimer.seconds()
        );
        telemetry.addData(
                "Intake Power",
                "%.2f",
                intakeFront.getPower()
        );
        telemetry.addData("Robot Position", follower.pose());
        telemetry.update();
        telemetryM.debug("State", state);
        telemetryM.debug("Behavior", behavior);
        telemetryM.debug("Pollen Detections", pollenVisible);
        telemetryM.debug("Cluster Size", selectedClusterCount);
        telemetryM.debug("Target Angle", targetAngle);
        telemetryM.debug("Forward", lastForward);
        telemetryM.debug("Strafe", lastStrafe);
        telemetryM.debug("Turn", lastTurn);
        telemetryM.debug("Position", follower.pose());
        telemetryM.update();
    }
    // =========================================
    // SAFETY SHUTDOWN
    // =========================================
    private void stopRobot() {
        if (follower != null) {
            follower.manual(
                    0.0,
                    0.0,
                    0.0
            );
        }
        if (intakeFront != null) {
            intakeFront.setPower(0.0);
        }
        lastForward = 0.0;
        lastStrafe = 0.0;
        lastTurn = 0.0;
        state = SearchState.FINISHED;
    }
    @Override
    public void stop() {
        stopRobot();
        if (limelight != null) {
            limelight.stop();
        }
    }
}