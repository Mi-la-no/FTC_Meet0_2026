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

@Autonomous(name = "Pollen Search Only", group = "Autonomous")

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

    // SCANNING SETTINGS

    // =========================================

    public static double SCAN_TURN_POWER = 0.16;

    public static double SCAN_TIMEOUT_SECONDS = 12.0;

    public static double SCAN_REQUIRED_DEGREES = 360.0;

    // =========================================

    // TARGET ROTATION SETTINGS

    // =========================================

    public static double ROTATE_TO_TARGET_KP = 0.012;

    public static double MIN_ROTATE_POWER = 0.07;

    public static double TARGET_HEADING_DEADBAND = 3.0;

    public static double TARGET_ACQUIRE_TIMEOUT_SECONDS = 4.5;

    public static double TARGET_MATCH_TOLERANCE_DEG = 20.0;

    // =========================================

    // ALIGNMENT SETTINGS

    // =========================================

    public static double TURN_KP = 0.015;

    public static double MAX_TURN = 0.28;

    public static double ALIGN_TURN_POWER = 0.12;

    public static double CENTER_TOLERANCE = 5.0;

    public static double MAJOR_TURN_THRESHOLD = 18.0;

    // =========================================

    // CAMERA SETTINGS

    // =========================================

    public static double CAMERA_YAW_OFFSET_DEG = 0.0;

    public static double CAMERA_ANGLE_SIGN = -1.0;

    // =========================================

    // CLUSTER SETTINGS

    // =========================================

    public static double CLUSTER_RADIUS_PIXELS = 70.0;

    public static double CLUSTER_BEARING_MERGE_DEG = 12.0;

    // =========================================

    // VISION SETTINGS

    // =========================================

    public static double MIN_CONFIDENCE = 0.25;

    public static long MAX_VISION_STALENESS_MS = 250;

    // =========================================

    // MOVEMENT SETTINGS

    // =========================================

    public static double FORWARD_POWER = 0.34;

    public static double CAPTURE_DISTANCE = 1.5;

    public static double CAPTURE_POWER = 0.18;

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

    // =========================================

    // TIMERS

    // =========================================

    private final ElapsedTime autoTimer = new ElapsedTime();

    private final ElapsedTime scanTimer = new ElapsedTime();

    private final ElapsedTime stateTimer = new ElapsedTime();

    private final ElapsedTime lostTimer = new ElapsedTime();

    private final ElapsedTime targetAcquireTimer = new ElapsedTime();

    // =========================================

    // AUTONOMOUS STATES

    // =========================================

    private enum SearchState {

        SCANNING,

        ROTATING_TO_TARGET,

        CONFIRMING_TARGET,

        TRACKING,

        CAPTURE_NUDGE,

        FINISHED

    }

    private SearchState state = SearchState.SCANNING;

    // =========================================

    // SCAN DATA

    // =========================================

    private double previousScanHeadingRadians = 0.0;

    private double scanAccumulatedRadians = 0.0;

    private int scanNumber = 0;

    private boolean scanTimedOut = false;

    private final List<ScanTarget> scanTargets =

            new ArrayList<>();

    private ScanTarget activeTarget = null;

    // =========================================

    // VISION DATA

    // =========================================

    private int pollenVisible = 0;

    private int rawDetectionCount = 0;

    private int visibleClusterCount = 0;

    private double targetAngle = 0.0;

    private boolean targetFound = false;

    private boolean wasDrivingToTarget = false;

    private boolean confirmingHadGap = false;

    private boolean lastFrameWasNew = false;

    private double lastVisionTimestamp = Double.NaN;

    private Pose captureStartPose = null;

    private String behavior = "Initializing";

    // =========================================

    // DRIVE TELEMETRY

    // =========================================

    private double lastForward = 0.0;

    private double lastStrafe = 0.0;

    private double lastTurn = 0.0;

    // =========================================

    // DETECTED POLLEN

    // =========================================

    private static class BallDetection {

        final double xPixels;

        final double yPixels;

        final double xDegrees;

        BallDetection(

                double xPixels,

                double yPixels,

                double xDegrees

        ) {

            this.xPixels = xPixels;

            this.yPixels = yPixels;

            this.xDegrees = xDegrees;

        }

    }

    // =========================================

    // CURRENT CAMERA CLUSTER

    // =========================================

    private static class FrameCluster {

        int pollenCount = 0;

        int ballCount = 0;

        double angleSum = 0.0;

        double xPixelSum = 0.0;

        double yPixelSum = 0.0;

        void add(BallDetection ball) {

            pollenCount++;

            ballCount++;

            angleSum += ball.xDegrees;

            xPixelSum += ball.xPixels;

            yPixelSum += ball.yPixels;

        }

        int getScore() {

            return pollenCount;

        }

        double getTargetAngle() {

            if (ballCount == 0) {

                return 0.0;

            }

            return angleSum / ballCount;

        }

        double getCenterX() {

            return ballCount == 0 ? 0.0 : xPixelSum / ballCount;

        }

        double getCenterY() {

            return ballCount == 0 ? 0.0 : yPixelSum / ballCount;

        }

    }

    // =========================================

    // RECORDED FIELD DIRECTION CLUSTER

    // =========================================

    private static class ScanTarget {

        double bearingDeg = 0.0;

        double bearingSinSum = 0.0;

        double bearingCosSum = 0.0;

        int bestPollen = 0;

        int bestScore = 0;

        int sightings = 0;

        boolean attempted = false;

        void observe(

                FrameCluster cluster,

                double bearing

        ) {

            double radians = Math.toRadians(bearing);

            bearingSinSum += Math.sin(radians);

            bearingCosSum += Math.cos(radians);

            bearingDeg = normalizeDegrees(

                    Math.toDegrees(

                            Math.atan2(

                                    bearingSinSum,

                                    bearingCosSum

                            )

                    )

            );

            sightings++;

            int score = cluster.getScore();

            if (score > bestScore) {

                bestScore = score;

                bestPollen = cluster.pollenCount;

            }

        }

    }

    // =========================================

    // INITIALIZATION

    // =========================================

    @Override

    public void init() {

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

        telemetry.addLine("Pollen-only detection enabled");

        telemetry.addLine("360 Degree Scan Ready");

        telemetry.addLine("Continuous Intake Ready");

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

        targetAcquireTimer.reset();

        wasDrivingToTarget = false;

        confirmingHadGap = false;

        // Intake starts immediately.

        intakeFront.setPower(INTAKE_POWER);

        // Start the first 360-degree scan.

        beginScan();

    }

    // =========================================

    // MAIN LOOP

    // =========================================

    @Override

    public void loop() {

        follower.update();

        // =====================================

        // AUTONOMOUS TIME LIMIT

        // =====================================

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

        // Intake stays on in every active state.

        intakeFront.setPower(INTAKE_POWER);

        // Read the latest camera frame.

        List<FrameCluster> frameClusters =

                readFrameClusters();

        double currentHeadingDeg =

                Math.toDegrees(

                        follower.pose().heading()

                );

        double forward = 0.0;

        double turn = 0.0;

        switch (state) {

            // =================================

            // STATE 1: SCAN 360 DEGREES

            // =================================

            case SCANNING:

                updateScanProgress(

                        follower.pose().heading()

                );

                if (lastFrameWasNew) {

                    recordScanObservations(

                            frameClusters,

                            currentHeadingDeg

                    );

                }

                if (

                        Math.toDegrees(scanAccumulatedRadians)
                                >= SCAN_REQUIRED_DEGREES

                                || scanTimer.seconds() >= SCAN_TIMEOUT_SECONDS

                ) {

                    scanTimedOut =

                            scanTimer.seconds() >= SCAN_TIMEOUT_SECONDS
                                    && Math.toDegrees(scanAccumulatedRadians)
                                    < SCAN_REQUIRED_DEGREES;

                    behavior = scanTimedOut

                            ? "Partial scan - ranking pollen clusters"

                            : "360 scan complete - ranking pollen clusters";

                    if (selectBestUnattemptedTarget()) {

                        state = SearchState.ROTATING_TO_TARGET;

                        targetAcquireTimer.reset();

                        lostTimer.reset();

                        behavior = "Best pollen cluster selected";

                    } else {

                        // No pollen found. Start another scan.

                        behavior = "No pollen found - scanning again";

                        beginScan();

                    }

                } else {

                    forward = 0.0;

                    turn = SCAN_TURN_POWER;

                    behavior = "Scanning for pollen";

                }

                break;

            // =================================

            // STATE 2: ROTATE TO BEST CLUSTER

            // =================================

            case ROTATING_TO_TARGET:

                if (activeTarget == null) {

                    beginScan();

                    break;

                }

                FrameCluster matchingCluster =

                        findMatchingCluster(

                                frameClusters,

                                currentHeadingDeg,

                                activeTarget

                        );

                if (matchingCluster != null) {

                    targetAngle =

                            matchingCluster.getTargetAngle();

                    targetFound = true;

                    state = SearchState.CONFIRMING_TARGET;

                    stateTimer.reset();

                    lostTimer.reset();

                    confirmingHadGap = false;

                    behavior = "Pollen cluster reacquired";

                } else {

                    double headingError =

                            angleDifference(

                                    activeTarget.bearingDeg,

                                    currentHeadingDeg

                            );

                    if (

                            Math.abs(headingError)
                                    > TARGET_HEADING_DEADBAND

                    ) {

                        double rotationPower = Range.clip(

                                Math.abs(headingError)

                                        * ROTATE_TO_TARGET_KP,

                                MIN_ROTATE_POWER,

                                MAX_TURN

                        );

                        turn = Math.copySign(

                                rotationPower,

                                headingError

                        );

                    } else {

                        turn = 0.0;

                    }

                    forward = 0.0;

                    if (

                            targetAcquireTimer.seconds()
                                    >= TARGET_ACQUIRE_TIMEOUT_SECONDS

                    ) {

                        behavior = "Pollen target not reacquired";

                        selectNextTargetOrRescan();

                        forward = 0.0;

                        turn = 0.0;

                    } else {

                        behavior = "Rotating toward pollen cluster";

                    }

                }

                break;

            // =================================

            // STATE 3: CONFIRM TARGET

            // =================================

            case CONFIRMING_TARGET:

                matchingCluster =

                        findMatchingCluster(

                                frameClusters,

                                currentHeadingDeg,

                                activeTarget

                        );

                if (matchingCluster != null) {

                    targetAngle =

                            matchingCluster.getTargetAngle();

                    targetFound = true;

                    lostTimer.reset();

                    if (confirmingHadGap) {

                        stateTimer.reset();

                        confirmingHadGap = false;

                    }

                    if (

                            stateTimer.seconds()
                                    >= CONFIRM_SECONDS

                    ) {

                        state = SearchState.TRACKING;

                        behavior = "Pollen confirmed - aligning";

                    } else {

                        behavior = "Confirming pollen detection";

                    }

                } else {

                    confirmingHadGap = true;

                    if (lostTimer.seconds() >= LOST_SECONDS) {

                        behavior = "Pollen confirmation failed";

                        selectNextTargetOrRescan();

                    } else {

                        behavior = "Waiting for pollen detection";

                    }

                }

                break;

            // =================================

            // STATE 4: ALIGN AND COLLECT

            // =================================

            case TRACKING:

                matchingCluster =

                        findMatchingCluster(

                                frameClusters,

                                currentHeadingDeg,

                                activeTarget

                        );

                if (matchingCluster != null) {

                    targetAngle =

                            matchingCluster.getTargetAngle();

                    targetFound = true;

                    lostTimer.reset();

                    double angleError = Math.abs(targetAngle);

                    // Major alignment: rotate in place.

                    if (

                            angleError > MAJOR_TURN_THRESHOLD

                    ) {

                        forward = 0.0;

                        turn = -Range.clip(

                                targetAngle * TURN_KP,

                                -MAX_TURN,

                                MAX_TURN

                        );

                        wasDrivingToTarget = false;

                        behavior = "Major alignment - rotating";

                    }

                    // Fine alignment: rotate in place.

                    else if (

                            angleError > CENTER_TOLERANCE

                    ) {

                        forward = 0.0;

                        turn = -Math.copySign(

                                Math.min(

                                        ALIGN_TURN_POWER,

                                        Math.abs(

                                                targetAngle * TURN_KP

                                        )

                                ),

                                targetAngle

                        );

                        wasDrivingToTarget = false;

                        behavior = "Fine alignment - centering";

                    }

                    // Centered: drive forward.

                    else {

                        forward = FORWARD_POWER;

                        turn = 0.0;

                        wasDrivingToTarget = true;

                        behavior = "Pollen centered - collecting";

                    }

                } else {

                    forward = 0.0;

                    turn = 0.0;

                    if (lostTimer.seconds() >= LOST_SECONDS) {

                        if (wasDrivingToTarget) {

                            captureStartPose =

                                    follower.pose();

                            state = SearchState.CAPTURE_NUDGE;

                            behavior = "Capture movement started";

                        } else {

                            behavior = "Pollen target lost";

                            selectNextTargetOrRescan();

                        }

                    } else {

                        behavior = "Waiting to reacquire pollen";

                    }

                }

                break;

            // =================================

            // STATE 5: FINISH COLLECTION ATTEMPT

            // =================================

            case CAPTURE_NUDGE:

                double distanceMoved =

                        getDistanceFrom(captureStartPose);

                if (distanceMoved >= CAPTURE_DISTANCE) {

                    forward = 0.0;

                    turn = 0.0;

                    wasDrivingToTarget = false;

                    behavior = "Collection attempt complete - rescanning";

                    beginScan();

                } else {

                    forward = CAPTURE_POWER;

                    turn = 0.0;

                    behavior = "Capture movement - intake running";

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

    // BEGIN A NEW SCAN

    // =========================================

    private void beginScan() {

        scanTargets.clear();

        activeTarget = null;

        scanAccumulatedRadians = 0.0;

        scanTimedOut = false;

        previousScanHeadingRadians =

                follower.pose().heading();

        scanTimer.reset();

        scanNumber++;

        state = SearchState.SCANNING;

        targetFound = false;

        targetAngle = 0.0;

        wasDrivingToTarget = false;

        behavior = "Starting new pollen scan";

        stateTimer.reset();

        lostTimer.reset();

        targetAcquireTimer.reset();

    }

    // =========================================

    // UPDATE 360 DEGREE SCAN PROGRESS

    // =========================================

    private void updateScanProgress(

            double currentHeadingRadians

    ) {

        double delta =

                currentHeadingRadians

                        - previousScanHeadingRadians;

        while (delta > Math.PI) {

            delta -= 2.0 * Math.PI;

        }

        while (delta < -Math.PI) {

            delta += 2.0 * Math.PI;

        }

        scanAccumulatedRadians += Math.abs(delta);

        previousScanHeadingRadians =

                currentHeadingRadians;

    }

    // =========================================

    // READ CURRENT LIMELIGHT FRAME

    // POLLEN ONLY

    // =========================================

    private List<FrameCluster> readFrameClusters() {

        pollenVisible = 0;

        rawDetectionCount = 0;

        visibleClusterCount = 0;

        lastFrameWasNew = false;

        ArrayList<BallDetection> balls =

                new ArrayList<>();

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {

            return new ArrayList<>();

        }

        if (

                result.getStaleness()
                        > MAX_VISION_STALENESS_MS

        ) {

            return new ArrayList<>();

        }

        // Only process each camera frame once.

        double timestamp = result.getTimestamp();

        if (

                Double.isNaN(lastVisionTimestamp)

                        || timestamp != lastVisionTimestamp

        ) {

            lastVisionTimestamp = timestamp;

            lastFrameWasNew = true;

        }

        List<LLResultTypes.DetectorResult> detections =

                result.getDetectorResults();

        if (detections == null || detections.isEmpty()) {

            return new ArrayList<>();

        }

        rawDetectionCount = detections.size();

        for (

                LLResultTypes.DetectorResult detection

                : detections

        ) {

            String className = detection.getClassName();

            if (className == null) {

                continue;

            }

            className =

                    className.trim().toLowerCase(Locale.US);

            // Ignore nectar and every other class.

            if (!className.contains("pollen")) {

                continue;

            }

            if (

                    detection.getConfidence()
                            < MIN_CONFIDENCE

            ) {

                continue;

            }

            double xPixels =

                    detection.getTargetXPixels();

            double yPixels =

                    detection.getTargetYPixels();

            double xDegrees =

                    detection.getTargetXDegreesNoCrosshair();

            balls.add(

                    new BallDetection(

                            xPixels,

                            yPixels,

                            xDegrees

                    )

            );

            pollenVisible++;

        }

        if (balls.isEmpty()) {

            return new ArrayList<>();

        }

        List<FrameCluster> clusters =

                buildFrameClusters(balls);

        visibleClusterCount = clusters.size();

        return clusters;

    }

    // =========================================

    // BUILD CAMERA CLUSTERS

    // =========================================

    private List<FrameCluster> buildFrameClusters(

            List<BallDetection> balls

    ) {

        ArrayList<FrameCluster> clusters =

                new ArrayList<>();

        boolean[] assigned =

                new boolean[balls.size()];

        double radiusSquared =

                CLUSTER_RADIUS_PIXELS

                        * CLUSTER_RADIUS_PIXELS;

        for (int i = 0; i < balls.size(); i++) {

            if (assigned[i]) {

                continue;

            }

            FrameCluster cluster = new FrameCluster();

            ArrayList<Integer> queue =

                    new ArrayList<>();

            queue.add(i);

            assigned[i] = true;

            for (

                    int queueIndex = 0;

                    queueIndex < queue.size();

                    queueIndex++

            ) {

                BallDetection current =

                        balls.get(queue.get(queueIndex));

                cluster.add(current);

                for (

                        int candidateIndex = 0;

                        candidateIndex < balls.size();

                        candidateIndex++

                ) {

                    if (assigned[candidateIndex]) {

                        continue;

                    }

                    BallDetection candidate =

                            balls.get(candidateIndex);

                    double dx =

                            current.xPixels

                                    - candidate.xPixels;

                    double dy =

                            current.yPixels

                                    - candidate.yPixels;

                    double distanceSquared =

                            dx * dx + dy * dy;

                    if (distanceSquared <= radiusSquared) {

                        assigned[candidateIndex] = true;

                        queue.add(candidateIndex);

                    }

                }

            }

            clusters.add(cluster);

        }

        return clusters;

    }

    // =========================================

    // RECORD CLUSTERS DURING 360 SCAN

    // =========================================

    private void recordScanObservations(

            List<FrameCluster> clusters,

            double robotHeadingDeg

    ) {

        for (FrameCluster cluster : clusters) {

            double bearing =

                    getFieldBearing(

                            robotHeadingDeg,

                            cluster.getTargetAngle()

                    );

            ScanTarget matchingTarget = null;

            double closestDifference =

                    Double.MAX_VALUE;

            for (ScanTarget candidate : scanTargets) {

                double difference =

                        Math.abs(

                                angleDifference(

                                        bearing,

                                        candidate.bearingDeg

                                )

                        );

                if (

                        difference <= CLUSTER_BEARING_MERGE_DEG
                                && difference < closestDifference

                ) {

                    closestDifference = difference;

                    matchingTarget = candidate;

                }

            }

            if (matchingTarget == null) {

                matchingTarget = new ScanTarget();

                scanTargets.add(matchingTarget);

            }

            matchingTarget.observe(cluster, bearing);

        }

    }

    // =========================================

    // SELECT LARGEST POLLEN CLUSTER

    // =========================================

    private boolean selectBestUnattemptedTarget() {

        ScanTarget best = null;

        for (ScanTarget candidate : scanTargets) {

            if (candidate.attempted) {

                continue;

            }

            boolean better =

                    best == null

                            || candidate.bestScore > best.bestScore

                            || (

                            candidate.bestScore == best.bestScore
                                    && candidate.sightings > best.sightings

                    );

            if (better) {

                best = candidate;

            }

        }

        if (best == null) {

            return false;

        }

        activeTarget = best;

        // Do not repeatedly select the same target.

        activeTarget.attempted = true;

        targetAcquireTimer.reset();

        lostTimer.reset();

        targetFound = false;

        targetAngle = 0.0;

        behavior = "Selected largest pollen cluster";

        return true;

    }

    // =========================================

    // TRY NEXT CLUSTER OR RESCAN

    // =========================================

    private void selectNextTargetOrRescan() {

        if (selectBestUnattemptedTarget()) {

            state = SearchState.ROTATING_TO_TARGET;

            targetAcquireTimer.reset();

            lostTimer.reset();

            confirmingHadGap = false;

            wasDrivingToTarget = false;

            behavior = "Moving to next pollen cluster";

        } else {

            beginScan();

        }

    }

    // =========================================

    // FIND LIVE DETECTION MATCHING ACTIVE TARGET

    // =========================================

    private FrameCluster findMatchingCluster(

            List<FrameCluster> visibleClusters,

            double robotHeadingDeg,

            ScanTarget target

    ) {

        if (target == null) {

            return null;

        }

        FrameCluster bestMatch = null;

        double smallestDifference =

                Double.MAX_VALUE;

        for (FrameCluster cluster : visibleClusters) {

            double bearing =

                    getFieldBearing(

                            robotHeadingDeg,

                            cluster.getTargetAngle()

                    );

            double difference =

                    Math.abs(

                            angleDifference(

                                    bearing,

                                    target.bearingDeg

                            )

                    );

            if (

                    difference <= TARGET_MATCH_TOLERANCE_DEG
                            && (

                            difference < smallestDifference

                                    || (

                                    Math.abs(

                                            difference - smallestDifference

                                    ) < 0.001
                                            && bestMatch != null
                                            && cluster.getScore()
                                            > bestMatch.getScore()

                            )

                    )

            ) {

                smallestDifference = difference;

                bestMatch = cluster;

            }

        }

        return bestMatch;

    }

    // =========================================

    // CAMERA ANGLE TO FIELD BEARING

    // =========================================

    private double getFieldBearing(

            double robotHeadingDeg,

            double cameraAngleDeg

    ) {

        return normalizeDegrees(

                robotHeadingDeg

                        + CAMERA_ANGLE_SIGN * cameraAngleDeg

                        + CAMERA_YAW_OFFSET_DEG

        );

    }

    // =========================================

    // ANGLE HELPERS

    // =========================================

    private static double normalizeDegrees(double angle) {

        angle %= 360.0;

        if (angle < 0.0) {

            angle += 360.0;

        }

        return angle;

    }

    private static double angleDifference(

            double target,

            double current

    ) {

        double difference =

                normalizeDegrees(target - current);

        if (difference > 180.0) {

            difference -= 360.0;

        }

        return difference;

    }

    // =========================================

    // ODOMETRY DISTANCE

    // =========================================

    private double getDistanceFrom(Pose startPose) {

        if (startPose == null) {

            return 0.0;

        }

        Pose currentPose = follower.pose();

        return Math.hypot(

                currentPose.x() - startPose.x(),

                currentPose.y() - startPose.y()

        );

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

        telemetry.addData("Scan Number", scanNumber);

        telemetry.addData(

                "Scan Coverage",

                "%.1f / %.1f degrees",

                Math.toDegrees(scanAccumulatedRadians),

                SCAN_REQUIRED_DEGREES

        );

        telemetry.addData("Scan Timed Out", scanTimedOut);

        telemetry.addData("New Vision Frame", lastFrameWasNew);

        telemetry.addData("Raw Detections", rawDetectionCount);

        telemetry.addData("Pollen Detected", pollenVisible);

        telemetry.addData(

                "Visible Pollen Clusters",

                visibleClusterCount

        );

        telemetry.addData(

                "Recorded Direction Clusters",

                scanTargets.size()

        );

        if (activeTarget != null) {

            telemetry.addData(

                    "Selected Bearing",

                    "%.1f degrees",

                    activeTarget.bearingDeg

            );

            telemetry.addData(

                    "Selected Pollen Count",

                    activeTarget.bestPollen

            );

            telemetry.addData(

                    "Cluster Sightings",

                    activeTarget.sightings

            );

        }

        telemetry.addData(

                "Live Target Angle",

                "%.2f degrees",

                targetAngle

        );

        telemetry.addData("Forward", "%.2f", lastForward);

        telemetry.addData("Strafe", "%.2f", lastStrafe);

        telemetry.addData("Turn", "%.2f", lastTurn);

        telemetry.addData(

                "Intake Power",

                intakeFront == null ? 0.0 : intakeFront.getPower()

        );

        telemetry.addData(

                "Elapsed Time",

                "%.1f seconds",

                autoTimer.seconds()

        );

        telemetry.addData(

                "Time Remaining",

                "%.1f seconds",

                Math.max(

                        0.0,

                        AUTO_LIMIT_SECONDS - autoTimer.seconds()

                )

        );

        telemetry.addData("Robot Position", follower.pose());

        if (state == SearchState.CAPTURE_NUDGE) {

            telemetry.addData(

                    "Capture Distance",

                    "%.2f / %.2f inches",

                    getDistanceFrom(captureStartPose),

                    CAPTURE_DISTANCE

            );

        }

        telemetry.update();

        if (telemetryM != null) {

            telemetryM.debug("State", state);

            telemetryM.debug("Behavior", behavior);

            telemetryM.debug(

                    "Scan Coverage",

                    Math.toDegrees(scanAccumulatedRadians)

            );

            telemetryM.debug("Candidate Count", scanTargets.size());

            telemetryM.debug("Pollen Visible", pollenVisible);

            telemetryM.debug("Target Angle", targetAngle);

            telemetryM.debug("Forward", lastForward);

            telemetryM.debug("Turn", lastTurn);

            telemetryM.debug("Position", follower.pose());

            telemetryM.update();

        }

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
 