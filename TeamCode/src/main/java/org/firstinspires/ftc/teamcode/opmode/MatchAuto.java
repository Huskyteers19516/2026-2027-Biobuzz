package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.launcher.Launcher;
import org.firstinspires.ftc.teamcode.launcher.RangeShot;
import org.firstinspires.ftc.teamcode.opmode.autolib.AutoLibrary;
import org.firstinspires.ftc.teamcode.opmode.autolib.Spot;
import org.firstinspires.ftc.teamcode.panels.PanelsBridge;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;

@Configurable
@Autonomous(name = "Match Auto", group = "Auto")
public class MatchAuto extends LinearOpMode {


    List<Step> route() {
        List<Step> steps = new ArrayList<>();

        steps.add(path(1).feeds(PRELOAD_FEEDS));
        steps.add(path(191).intakeWhileDriving().intake(FieldPoints.GARDEN_INTAKE_SECONDS));
        steps.add(path(193).intakeWhileDriving().feeds(PICKUP_FEEDS));
        steps.add(path(72));

        return steps;
    }

    public static int PRELOAD_FEEDS = 7;
    public static int PICKUP_FEEDS = 5;
    public static double MATCH_PARK_AT_SECONDS = 24.0;

    double parkAtSeconds() {
        return getClass() == MatchAuto.class ? MATCH_PARK_AT_SECONDS : -1.0;
    }

    Pose[] parkRoute(Pose here) {
        return getClass() == MatchAuto.class ? nearestParkRoute(here) : null;
    }

    private static final double MAX_ACTION_SECONDS = 8.0;
    public static double SETTLE_SECONDS_BEFORE_SHOOT = 0.2;
    public static double TURN_TOLERANCE_DEGREES = 2.0;
    public static int EMPTY_AFTER_MISSES = 2;
    public static double PARK_CLOSE_ENOUGH_INCHES = 4.0;
    public static boolean AUTO_VELOCITY_FROM_ZONES = false;
    public static boolean CAMERA_CENTER_AIM = true;
    public static double CAMERA_LOCK_TIMEOUT_SECONDS = 2.0;
    public static double CAMERA_RELOCK_TIMEOUT_SECONDS = 0.8;
    public static boolean STREAM_BURST = true;
    public static boolean CAMERA_POSE_FIX = true;
    public static double POSE_FIX_WAIT_SECONDS = 0.3;
    public static int POSE_FIX_MIN_SAMPLES = 4;
    public static double POSE_FIX_MAX_TURN_RATE_DEG_PER_SEC = 15.0;
    public static double POSE_FIX_GAIN = 0.8;
    public static double POSE_FIX_HEADING_GAIN = 0.5;
    public static double POSE_FIX_MIN_INCHES = 0.5;
    public static double POSE_FIX_MAX_INCHES = 8.0;
    public static double POSE_FIX_MAX_DEGREES = 8.0;
    public static boolean RANGE_VELOCITY_TRIM = true;
    public static double RANGE_MAX_TRIM = 100.0;
    public static double START_CHECK_WARN_INCHES = 3.0;
    public static double START_CHECK_WARN_DEGREES = 4.0;
    private static final long FRAME_IN_FLIGHT_NANOS = 150_000_000L;

    private static final double AUTONOMOUS_BUDGET_SECONDS = FieldPoints.AUTONOMOUS_BUDGET_SECONDS;
    private static final double MIN_PATH_LENGTH_INCHES = FieldPoints.MIN_PATH_LENGTH_INCHES;
    private static final String CONFIRM_FLAGS = "POINTS_CONFIRMED (and PARK_ROUTE_CONFIRMED for rack points, FAR_START_CONFIRMED for FAR_START)";

    private static final boolean VISION_AIMING_ENABLED = FieldPoints.VISION_AIMING_ENABLED;

    private static final double AIM_HEADING_SETTLE_TOLERANCE_DEGREES = FieldPoints.AIM_HEADING_SETTLE_TOLERANCE_DEGREES;
    private static final double AIM_TURN_TIMEOUT_SECONDS = FieldPoints.AIM_TURN_TIMEOUT_SECONDS;

    private static final double LOCALIZER_CHECK_SECONDS = 3.0;
    private static final double LOCALIZER_BACKWARD_LIMIT_INCHES = 3.0;
    private static final int LOCALIZER_FAULT_TICKS = 5;
    private static final double LOCALIZER_POD_DOMINANCE = 3.0;

    private String localizerFault = null;
    private String localizerFix = null;
    private String localizerCheck = null;

    Follower follower;
    private GoalScanner scanner;
    DcMotor intake;
    private Launcher launcher;

    final ElapsedTime runtime = new ElapsedTime();
    private boolean parking = false;
    private String parkResult = "not started";

    GoalScanner.Alliance alliance = FieldPoints.DEFAULT_ALLIANCE;

    private String lastPathResult = "none";
    private String lastShotResult = "none";
    private String stopReason = "mission complete";

    private final CenterAim centerAim = new CenterAim();
    private String poseAimNote = "not aimed yet";
    private String lockNote = "not aimed yet";
    private String poseFixNote = "no camera fix yet";
    private String rangeNote = "not shot yet";
    private String startCheckNote = "camera sees no goal yet";
    private String shootGoal = null;
    private int cameraLocks = 0;
    private int lockAttempts = 0;
    private int poseFixes = 0;
    private long stoppedNanos = 0L;
    private long poseFixSinceNanos = 0L;
    private long initSinceNanos = 0L;

    @Override
    public void runOpMode() {
        alliance = defaultAlliance();
        PoseHandoff.clear();
        checkRoute(route());

        follower = Constants.createFollower(hardwareMap);
        scanner = new GoalScanner(hardwareMap, Constants.CAMERA_ENABLED_IN_MATCH);


        intake = hardwareMap.get(DcMotor.class, Constants.INTAKE);
        intake.setDirection(Constants.INTAKE_DIRECTION);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launcher = new Launcher(hardwareMap);
        launcher.setTargetVelocity(Launcher.AUTO_TARGET_VELOCITY);
        launcher.setReadyTimeoutSeconds(Launcher.AUTO_READY_TIMEOUT_SECONDS);
        launcher.setStagingTransferPower(Launcher.AUTO_STAGING_TRANSFER_POWER);
        telemetry.addData("Outtake velocity", "%.0f ticks/s", () -> launcher.measuredVelocity());

        follower.setPose(startPose());

        List<Step> mission = route();
        openExtras();
        initSinceNanos = System.nanoTime() + FRAME_IN_FLIGHT_NANOS;

        try {
            while (!isStarted() && !isStopRequested()) {
                GoalScanner.Alliance picked = alliance;
                if ((gamepad1.x && !gamepad1.start) || (gamepad2.x && !gamepad2.start)) {
                    picked = GoalScanner.Alliance.BLUE;
                }
                if ((gamepad1.b && !gamepad1.start) || (gamepad2.b && !gamepad2.start)) {
                    picked = GoalScanner.Alliance.RED;
                }
                if (picked != alliance) {
                    alliance = picked;
                    mission = route();
                    follower.setPose(startPose());
                    initSinceNanos = System.nanoTime() + FRAME_IN_FLIGHT_NANOS;
                    startCheckNote = "camera sees no goal yet";
                }

                follower.localizer.update();
                PanelsBridge.drawRobot(follower.pose());
                scanner.update(follower.pose());
                telemetry.addLine("Match Auto");
                telemetry.addData("ALLIANCE", "%s   (X = BLUE, B = RED)", alliance);
                telemetry.addData("Points file", pointsFile());
                telemetry.addData("Steps", mission.size());
                telemetry.addData("Paths", pathNumbers(mission));
                telemetry.addData("Budget", "%.1f s", AUTONOMOUS_BUDGET_SECONDS);
                telemetry.addData("Start pose", formatPose(startPose()));
                telemetry.addData("Measured pose", formatPose(follower.pose()));
                telemetry.addData("Localizer", Constants.PINPOINT_NAME);
                launcher.sense();

                telemetry.addLine();
                telemetry.addData("Vision aiming", VISION_AIMING_ENABLED ? "ENABLED" : "DISABLED (static aim only)");
                telemetry.addData("Goal clusters", "%s / %s", alliance.firstCluster, alliance.secondCluster);
                telemetry.addData("Camera", scanner.cameraState());
                if (!scanner.isAvailable()) {
                    telemetry.addLine("!! CAMERA NOT AVAILABLE - AUTO WILL USE THE STATIC AIM");
                    telemetry.addData("Camera fault", scanner.fault());
                } else {
                    telemetry.addData("Candidates", scanner.candidateSummary(alliance));
                    telemetry.addData("Start check", checkStartPlacement());
                    telemetry.addLine("Wait for Camera = STREAMING before pressing START.");
                }

                if (!pointsConfirmed()) {
                    telemetry.addLine("!! " + alliance + " FIELD POINTS NOT CONFIRMED - AUTO WILL NOT MOVE");
                    telemetry.addLine("Measure the real coordinates in " + pointsFile() + ",");
                    telemetry.addLine("then set " + CONFIRM_FLAGS + " = true.");
                }

                addInitTelemetry();
                telemetry.addLine("Nothing is commanded until START");
                telemetry.update();
            }

            if (!pointsConfirmed()) {
                stopAll();

                while (opModeIsActive()) {
                    telemetry.addLine("!! " + alliance + " FIELD POINTS NOT CONFIRMED - REFUSING TO DRIVE");
                    telemetry.addLine("The poses in " + pointsFile() + " are placeholders.");
                    telemetry.addLine("Measure them, then set " + CONFIRM_FLAGS + " = true.");
                    telemetry.update();
                }

                return;
            }

            if (isStopRequested()) {
                return;
            }

            try {
                follower.setPose(startPose());
                tick();
                runtime.reset();

                for (int index = 0; index < mission.size(); index++) {
                    if (!opModeIsActive()) {
                        stopReason = "stop requested";
                        break;
                    }
                    if (budgetExhausted()) {
                        stopReason = String.format("budget %.1f s reached at step %d",
                                AUTONOMOUS_BUDGET_SECONDS, index + 1);
                        break;
                    }
                    if (parkDue()) {
                        stopReason = String.format("park time %.1f s reached at step %d", parkAtSeconds(), index + 1);
                        break;
                    }
                    runStep(index, mission.size(), mission.get(index));
                    if (localizerFault != null) {
                        stopReason = localizerFault;
                        break;
                    }
                }
                if (localizerFault == null) {
                    runPark();
                }
            } finally {
                stopAll();
                PoseHandoff.save(follower.pose(), alliance);
            }

            if (localizerFault != null) {
                while (opModeIsActive()) {
                    addLocalizerFaultTelemetry();
                    telemetry.addData("Last path", lastPathResult);
                    telemetry.update();
                    sleep(50);
                }
                addLocalizerFaultTelemetry();
            }
            telemetry.addData("Status", "Finished");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Reason", stopReason);
            telemetry.addData("Runtime", "%.1f s", runtime.seconds());
            telemetry.addData("Final pose", formatPose(follower.pose()));
            telemetry.addData("Last path", lastPathResult);
            telemetry.addData("Last shot", lastShotResult);
            telemetry.addData("Last pose aim", poseAimNote);
            telemetry.addData("Camera locks", "%d / %d shoot steps", cameraLocks, lockAttempts);
            telemetry.addData("Last camera aim", lockNote);
            telemetry.addData("Camera pose fixes", poseFixes);
            telemetry.addData("Last pose fix", poseFixNote);
            telemetry.addData("Last range trim", rangeNote);
            telemetry.addData("Vision frames", "%d updates, %d with a cluster",
                    scanner.updateCount(), scanner.clusterFrameCount());
            telemetry.update();
        } finally {
            closeExtras();
            scanner.close();
        }
    }

    private boolean isBlue() {
        return alliance == GoalScanner.Alliance.BLUE;
    }

    private Pose startPose() {
        return route().get(0).leg.start(alliance);
    }

    private boolean pointsConfirmed() {
        for (Step step : route()) {
            if (!step.leg.confirmed(alliance)) {
                return false;
            }
        }
        return true;
    }

    private static String pathNumbers(List<Step> steps) {
        StringBuilder text = new StringBuilder();
        for (Step step : steps) {
            if (text.length() > 0) text.append(", ");
            text.append(step.leg.number);
        }
        return text.toString();
    }

    private String pointsFile() {
        return isBlue() ? "FieldPointsBlue.java" : "FieldPoints.java";
    }

    private void checkRoute(List<Step> steps) {
        if (steps.isEmpty()) {
            throw new IllegalStateException("MatchAuto route has no paths");
        }
        for (int i = 1; i < steps.size(); i++) {
            AutoLibrary.Leg before = steps.get(i - 1).leg;
            AutoLibrary.Leg now = steps.get(i).leg;
            if (before.to != now.from) {
                throw new IllegalStateException("MatchAuto step " + (i + 1) + " path #" + now.number
                        + " starts at " + now.from + " but step " + i + " path #" + before.number
                        + " ends at " + before.to);
            }
        }
    }

    void tick() {
        follower.update();
        PanelsBridge.drawRobot(follower.pose());
        scanner.update(follower.pose());
        launcher.update();
    }

    private boolean budgetExhausted() {
        return runtime.seconds() >= AUTONOMOUS_BUDGET_SECONDS;
    }

    boolean canKeepRunning() {
        return opModeIsActive() && !budgetExhausted() && !parkDue();
    }

    double parkSegmentTimeoutSeconds() {
        return 4.0;
    }

    Pose[] nearestParkRoute(Pose here) {
        double redX = isBlue() ? 144.0 - here.x() : here.x();
        double redY = isBlue() ? 144.0 - here.y() : here.y();
        List<Pose> points = new ArrayList<>();
        if (redY > 72.0) {
            Pose park = Spot.FAR_PARK.pose(alliance);
            if (here.distance(park) < PARK_CLOSE_ENOUGH_INCHES) {
                return null;
            }
            if (redX > 44.0) {
                points.add(Spot.FAR_PARK_VIA_1.pose(alliance));
            }
            points.add(Spot.FAR_PARK_VIA_2.pose(alliance));
            points.add(park);
        } else {
            Pose park = Spot.PARK.pose(alliance);
            if (here.distance(park) < PARK_CLOSE_ENOUGH_INCHES) {
                return null;
            }
            if (redX > 40.0) {
                points.add(Spot.ANGLE_1.pose(alliance));
            }
            points.add(park);
        }
        return points.toArray(new Pose[0]);
    }

    private boolean parkDue() {
        return !parking && parkAtSeconds() > 0 && runtime.seconds() >= parkAtSeconds();
    }

    private void runPark() {
        Pose[] route = parkRoute(follower.pose());
        if (route == null || route.length == 0 || !opModeIsActive()) {
            return;
        }
        parking = true;
        intake.setPower(0.0);
        launcher.stop();
        for (int i = 0; i < route.length && opModeIsActive(); i++) {
            Pose target = route[i];
            int tries = 0;
            boolean reached = false;
            while (opModeIsActive() && !reached) {
                tries++;
                Pose here = follower.pose();
                if (here.distance(target) < MIN_PATH_LENGTH_INCHES) {
                    reached = true;
                    break;
                }
                follower.follow(Paths.line(here, target).linear(here, target));
                ElapsedTime timer = new ElapsedTime();
                while (opModeIsActive() && (follower.following() || follower.isBusy())
                        && timer.seconds() < parkSegmentTimeoutSeconds()) {
                    tick();
                    parkResult = String.format("point %d / %d  try %d  %.1f in left", i + 1, route.length, tries,
                            target.distance(follower.pose()));
                    telemetry.addData("PARKING", parkResult);
                    telemetry.addData("Current", formatPose(follower.pose()));
                    telemetry.addData("Runtime", "%.1f s", runtime.seconds());
                    telemetry.update();
                }
                reached = timer.seconds() < parkSegmentTimeoutSeconds();
            }
        }
        Pose park = route[route.length - 1];
        follower.hold(park);
        parkResult = String.format("parked at %.1f s, %.1f in from park point", runtime.seconds(), park.distance(follower.pose()));
        while (opModeIsActive()) {
            tick();
            telemetry.addData("PARKED", parkResult);
            telemetry.addData("Current", formatPose(follower.pose()));
            telemetry.update();
        }
    }

    GoalScanner.Alliance defaultAlliance() {
        return FieldPoints.DEFAULT_ALLIANCE;
    }

    private void runStep(int index, int total, Step step) {
        if (step.shots > 0) {
            launcher.setTargetVelocity(step.velocity > 0 ? step.velocity : Launcher.AUTO_TARGET_VELOCITY);
            launcher.spinUp();
        }
        if (step.waitSeconds > 0) {
            follower.hold(step.leg.start(alliance));
            ElapsedTime waitTimer = new ElapsedTime();
            while (canKeepRunning() && waitTimer.seconds() < step.waitSeconds) {
                tick();
                addStepTelemetry(index, total, step, String.format("waiting %.1f / %.1f s", waitTimer.seconds(), step.waitSeconds));
                telemetry.update();
            }
        }
        boolean timedOut = drive(index, total, step);

        if (!opModeIsActive() || localizerFault != null) {
            return;
        }

        follower.hold(timedOut ? follower.pose() : step.to);
        tick();

        addStepTelemetry(index, total, step, timedOut ? "TIMED OUT" : "arrived");
        if (timedOut) {
            telemetry.addLine("WARNING path timed out - holding the measured pose, not the target");
        }
        telemetry.update();

        if (budgetExhausted()) {
            return;
        }

        if (step.hunt && canKeepRunning()) {
            runHunt(index, total, step);
        }
        if (step.shots > 0) {
            holdFor(SETTLE_SECONDS_BEFORE_SHOOT);
            runShoot(index, total, step);
        }
        if (step.intakeSeconds > 0 && canKeepRunning()) {
            runIntake(index, total, step);
        }
        if (step.pauseSeconds > 0 && canKeepRunning()) {
            holdFor(step.pauseSeconds);
        }
    }

    void openExtras() {
    }

    void addInitTelemetry() {
    }

    void closeExtras() {
    }

    void runHunt(int index, int total, Step step) {
    }

    private boolean drive(int index, int total, Step step) {
        if (step.leg.length(alliance) < MIN_PATH_LENGTH_INCHES) {
            return turnInPlace(index, total, step);
        }

        follower.follow(step.leg.build(alliance));

        if (step.intakeWhileDriving) {
            intake.setPower(Constants.INTAKE_POWER);
        }

        ElapsedTime pathTimer = new ElapsedTime();
        boolean timedOut = false;

        Pose[] legPoses = step.leg.poses(alliance);
        Pose legStart = legPoses[0];
        double legX = legPoses[1].x() - legStart.x();
        double legY = legPoses[1].y() - legStart.y();
        double legLength = Math.hypot(legX, legY);
        int backwardTicks = 0;

        while (canKeepRunning() && (follower.following() || follower.isBusy())) {
            if (pathTimer.seconds() >= step.timeoutSeconds) {
                timedOut = true;
                break;
            }
            tick();
            if (index == 0 && legLength > 0.0 && pathTimer.seconds() <= LOCALIZER_CHECK_SECONDS) {
                Pose here = follower.pose();
                double along = ((here.x() - legStart.x()) * legX + (here.y() - legStart.y()) * legY) / legLength;
                backwardTicks = along < -LOCALIZER_BACKWARD_LIMIT_INCHES ? backwardTicks + 1 : 0;
                if (backwardTicks >= LOCALIZER_FAULT_TICKS) {
                    reportLocalizerFault(legStart, legX, legY, along);
                    break;
                }
            }
            addStepTelemetry(index, total, step, "following");
            telemetry.addData("Remaining on path", "%.1f in", follower.remainingDistance());
            telemetry.addData("Path time", "%.1f / %.1f s", pathTimer.seconds(), step.timeoutSeconds);
            telemetry.update();
        }

        intake.setPower(0.0);

        if (localizerFault != null) {
            lastPathResult = String.format("step %d STOPPED after %.1f s - localizer fault", index + 1, pathTimer.seconds());
            return false;
        }

        lastPathResult = timedOut
                ? String.format("step %d TIMEOUT after %.1f s", index + 1, pathTimer.seconds())
                : String.format("step %d arrived in %.1f s", index + 1, pathTimer.seconds());
        return timedOut;
    }

    private void reportLocalizerFault(Pose legStart, double legX, double legY, double along) {
        double heading = legStart.heading();
        double forwardPart = Math.abs(Math.cos(heading) * legX + Math.sin(heading) * legY);
        double strafePart = Math.abs(-Math.sin(heading) * legX + Math.cos(heading) * legY);
        localizerFault = String.format("Pinpoint measured %.1f in BACKWARD while driving the first path", -along);
        if (forwardPart >= LOCALIZER_POD_DOMINANCE * strafePart) {
            localizerFix = "If it moves AWAY: flip PINPOINT_X_POD_DIRECTION in pedroPathing/Constants.java.";
        } else if (strafePart >= LOCALIZER_POD_DOMINANCE * forwardPart) {
            localizerFix = "If it moves AWAY: flip PINPOINT_Y_POD_DIRECTION in pedroPathing/Constants.java.";
        } else {
            localizerFix = "If it moves AWAY: check PINPOINT_X_POD_DIRECTION and PINPOINT_Y_POD_DIRECTION"
                    + " in pedroPathing/Constants.java.";
        }
        localizerCheck = String.format("Measured pose must move from (%.1f, %.1f) toward (%.1f, %.1f).",
                legStart.x(), legStart.y(), legStart.x() + legX, legStart.y() + legY);
    }

    private void addLocalizerFaultTelemetry() {
        telemetry.addLine("!! LOCALIZER READS BACKWARD - AUTO STOPPED");
        telemetry.addLine(localizerFault);
        telemetry.addLine("Change nothing yet. INIT this OpMode and push the robot by hand along the first path.");
        telemetry.addLine(localizerCheck);
        telemetry.addLine(localizerFix);
        telemetry.addLine("If the other coordinate changes instead: the two pod cables are swapped on the Pinpoint.");
        telemetry.addLine("If the robot itself drove backward, fix the drive motor directions instead.");
    }

    private boolean turnInPlace(int index, int total, Step step) {
        follower.hold(step.to);

        if (step.intakeWhileDriving) {
            intake.setPower(Constants.INTAKE_POWER);
        }

        ElapsedTime turnTimer = new ElapsedTime();
        boolean timedOut = false;

        while (canKeepRunning() && headingErrorDegrees(step.to) > TURN_TOLERANCE_DEGREES) {
            if (turnTimer.seconds() >= step.timeoutSeconds) {
                timedOut = true;
                break;
            }
            tick();
            addStepTelemetry(index, total, step, "turning in place");
            telemetry.addData("Heading error", "%.1f deg", headingErrorDegrees(step.to));
            telemetry.addData("Turn time", "%.1f / %.1f s", turnTimer.seconds(), step.timeoutSeconds);
            telemetry.update();
        }

        intake.setPower(0.0);

        lastPathResult = timedOut
                ? String.format("step %d TURN TIMEOUT after %.1f s", index + 1, turnTimer.seconds())
                : String.format("step %d turned in place in %.1f s", index + 1, turnTimer.seconds());
        return timedOut;
    }

    private double headingErrorDegrees(Pose target) {
        return Math.abs(Math.toDegrees(normalizeRadians(target.heading() - follower.pose().heading())));
    }

    private void runShoot(int index, int total, Step step) {
        int shots = step.shots;

        if (shots <= 0) {
            lastShotResult = String.format("step %d requested 0 shots - skipped", index + 1);
            return;
        }

        stoppedNanos = System.nanoTime();
        launcher.spinUp();
        shootGoal = turnToGoal(index, total, step, null);
        if (!waitForOpenGoal(index, total, step)) {
            lastShotResult = canKeepRunning()
                    ? String.format("step %d: goal FACING DOWN for %.1f s - shots skipped",
                            index + 1, Constants.GOAL_OPEN_WAIT_SECONDS)
                    : String.format("step %d: out of time before shooting", index + 1);
            if (!Launcher.AUTO_KEEP_SPINNING) {
                launcher.stop();
            }
            return;
        }

        lockAttempts++;
        lockToGoal(index, total, step, CAMERA_LOCK_TIMEOUT_SECONDS);
        fixPoseFromCamera(index, total, step);
        applyRangeTrim(step);

        int detectedBefore = launcher.shotsDetected();
        int fired = 0;
        int misses = 0;
        boolean empty = false;
        boolean turnedDown = false;
        boolean streamed = false;

        if (step.feedAll) {
            for (int feed = 0; feed < shots && canKeepRunning(); feed++) {
                if (goalTurnedDown()) {
                    turnedDown = true;
                    break;
                }
                fired++;
                fireOne(index, total, step, String.format("feed %d / %d", feed + 1, shots));
            }
        } else if (STREAM_BURST && shots > 1 && canKeepRunning()) {
            if (goalTurnedDown()) {
                turnedDown = true;
            } else {
                streamed = true;
                fired += shots;
                if (!fireStream(index, total, step, shots) && step.untilEmpty) {
                    empty = true;
                }
            }
        } else {
            for (int shot = 0; shot < shots && canKeepRunning(); shot++) {
                if (goalTurnedDown()) {
                    turnedDown = true;
                    break;
                }
                if (shot > 0) {
                    lockToGoal(index, total, step, CAMERA_RELOCK_TIMEOUT_SECONDS);
                    if (goalTurnedDown()) {
                        turnedDown = true;
                        break;
                    }
                }
                fired++;
                if (fireOne(index, total, step, String.format("shot %d / %d", shot + 1, shots))) {
                    misses = 0;
                } else {
                    misses++;
                }
                if (step.untilEmpty && misses >= EMPTY_AFTER_MISSES) {
                    empty = true;
                    break;
                }
            }
        }
        for (int extra = 0; !step.feedAll && !turnedDown && !empty && launcher.shotsDetected() - detectedBefore < shots
                && extra < Launcher.AUTO_EXTRA_ATTEMPTS && canKeepRunning(); extra++) {
            if (goalTurnedDown()) {
                turnedDown = true;
                break;
            }
            fired++;
            fireOne(index, total, step, String.format("extra feed %d", extra + 1));
        }

        int detected = launcher.shotsDetected() - detectedBefore;
        if (!step.feedAll) {
            detected = Math.min(shots, detected);
        }
        Launcher.Shot last = launcher.lastShot();
        lastShotResult = String.format("step %d: %d balls detected in %d %s%s%s%s%s", index + 1, detected, fired,
                step.feedAll ? "feeds" : "shots",
                streamed ? "  STREAM" : "",
                empty ? "  EMPTY" : "",
                turnedDown ? String.format("  STOPPED after %d feeds - goal turned down", fired) : "",
                last == null ? "" : "  last " + last.summary());

        if (!Launcher.AUTO_KEEP_SPINNING) {
            launcher.stop();
        }
    }

    private boolean goalTurnedDown() {
        tick();
        GoalScanner.GoalView view = shootGoal != null ? scanner.goalView(shootGoal) : scanner.facingView(alliance);
        return view == GoalScanner.GoalView.FACING_DOWN && scanner.blocksShot(view);
    }

    private boolean waitForOpenGoal(int index, int total, Step step) {
        ElapsedTime waitTimer = new ElapsedTime();
        boolean switched = false;
        while (canKeepRunning()) {
            tick();
            GoalScanner.GoalView view = shootGoal != null ? scanner.goalView(shootGoal) : scanner.facingView(alliance);
            if (!scanner.blocksShot(view)) {
                return true;
            }
            if (!switched && shootGoal != null && view == GoalScanner.GoalView.FACING_DOWN) {
                GoalAim.Solution other = GoalAim.solveUp(alliance, follower.pose(), scanner);
                if (!other.goalName.equals(shootGoal)) {
                    switched = true;
                    shootGoal = turnToGoal(index, total, step, other.goalName);
                    continue;
                }
            }
            if (waitTimer.seconds() >= Constants.GOAL_OPEN_WAIT_SECONDS) {
                return false;
            }
            addStepTelemetry(index, total, step, "waiting - goal " + view);
            telemetry.addData("Wait", "%.1f / %.1f s", waitTimer.seconds(), Constants.GOAL_OPEN_WAIT_SECONDS);
            telemetry.addData("Candidates", scanner.candidateSummary(alliance));
            telemetry.update();
        }
        return false;
    }

    private boolean fireOne(int index, int total, Step step, String label) {
        int attemptsBefore = launcher.shotsAttempted();
        int detectedBefore = launcher.shotsDetected();
        launcher.requestShots(1);
        ElapsedTime shotTimer = new ElapsedTime();

        while (canKeepRunning() && (launcher.shotsAttempted() == attemptsBefore || launcher.isBusy())) {
            if (!launcher.isBusy() && (!launcher.canFire() || shotTimer.seconds() >= Launcher.AUTO_SHOT_TIMEOUT_SECONDS)) {
                break;
            }
            tick();
            intake.setPower(launcher.isFeeding() ? Launcher.AUTO_FEED_INTAKE_POWER : 0.0);
            addStepTelemetry(index, total, step, label);
            launcher.addTelemetry(telemetry);
            addAimTelemetry();
            telemetry.update();
        }

        launcher.cancelShots();
        intake.setPower(0.0);
        return launcher.shotsDetected() > detectedBefore;
    }

    private String turnToGoal(int index, int total, Step step, String goalName) {
        if (!GoalAim.goalsConfirmed(alliance)) {
            poseAimNote = alliance + " goal points not confirmed - kept path heading and default velocity";
            return null;
        }
        Pose here = follower.pose();
        GoalAim.Solution aim = goalName == null
                ? GoalAim.solveUp(alliance, here, scanner)
                : GoalAim.solveNamed(alliance, here, goalName);
        aim = GoalAim.withVision(aim, here, scanner);
        launcher.setTargetVelocity(shotVelocity(step, aim));
        follower.hold(here.withHeading(aim.heading));

        ElapsedTime turnTimer = new ElapsedTime();
        boolean settled = false;
        while (canKeepRunning() && turnTimer.seconds() < AIM_TURN_TIMEOUT_SECONDS) {
            tick();
            double errorDegrees = Math.toDegrees(aim.headingError(follower.pose()));
            if (Math.abs(errorDegrees) <= AIM_HEADING_SETTLE_TOLERANCE_DEGREES) {
                settled = true;
                break;
            }
            addStepTelemetry(index, total, step, "pose aim turn");
            telemetry.addData("Goal", aim.summary(follower.pose()));
            telemetry.addData("Velocity", "%.0f for %.1f in", launcher.targetVelocity(), aim.distance);
            telemetry.addData("Turn time", "%.2f / %.2f s", turnTimer.seconds(), AIM_TURN_TIMEOUT_SECONDS);
            telemetry.update();
        }

        poseAimNote = String.format("%s  %.1f in -> %.0f ticks/s  %s%s",
                aim.goalName, aim.distance, launcher.targetVelocity(),
                settled ? "aligned" : String.format("TURN TIMEOUT (%.1f deg off)",
                        Math.toDegrees(aim.headingError(follower.pose()))),
                aim.inEntryAngle ? "" : "  BAD ENTRY ANGLE");
        return aim.goalName;
    }

    private double shotVelocity(Step step, GoalAim.Solution aim) {
        if (step.velocity > 0) {
            return step.velocity;
        }
        return AUTO_VELOCITY_FROM_ZONES ? aim.velocity : Launcher.AUTO_TARGET_VELOCITY;
    }

    private boolean fireStream(int index, int total, Step step, int balls) {
        int attemptsBefore = launcher.shotsAttempted();
        int detectedBefore = launcher.shotsDetected();
        launcher.streamBurst = true;
        launcher.requestShots(balls);
        ElapsedTime shotTimer = new ElapsedTime();
        double limit = Launcher.AUTO_SHOT_TIMEOUT_SECONDS + Launcher.STREAM_OPEN_SECONDS;

        try {
            while (canKeepRunning() && (launcher.shotsAttempted() == attemptsBefore || launcher.isBusy())) {
                if (!launcher.isBusy() && (!launcher.canFire() || shotTimer.seconds() >= limit)) {
                    break;
                }
                tick();
                intake.setPower(launcher.isFeeding() ? Launcher.AUTO_FEED_INTAKE_POWER : 0.0);
                addStepTelemetry(index, total, step, String.format("stream %d balls", balls));
                launcher.addTelemetry(telemetry);
                addAimTelemetry();
                telemetry.update();
            }
        } finally {
            launcher.cancelShots();
            launcher.streamBurst = false;
            intake.setPower(0.0);
        }
        return launcher.shotsDetected() > detectedBefore;
    }

    private boolean lockToGoal(int index, int total, Step step, double limitSeconds) {
        if (!CAMERA_CENTER_AIM || !VISION_AIMING_ENABLED) {
            lockNote = "camera aim turned off - map aim only";
            return false;
        }
        if (!scanner.isAvailable()) {
            lockNote = "no camera (" + scanner.fault() + ") - map aim only";
            return false;
        }
        if (!GoalAim.goalsConfirmed(alliance)) {
            lockNote = alliance + " goal points not confirmed - map aim only";
            return false;
        }

        centerAim.start();
        ElapsedTime aimTimer = new ElapsedTime();
        boolean locked = false;
        try {
            while (canKeepRunning() && aimTimer.seconds() < limitSeconds) {
                tick();
                double aimYaw = centerAim.update(follower.pose(), scanner, alliance);
                if (centerAim.locked()) {
                    locked = true;
                    break;
                }
                follower.manual(0.0, 0.0, -aimYaw);
                addStepTelemetry(index, total, step, "camera aim");
                telemetry.addData("Camera aim", centerAim.describe());
                telemetry.addData("Aim time", "%.2f / %.2f s", aimTimer.seconds(), limitSeconds);
                telemetry.addData("Candidates", scanner.candidateSummary(alliance));
                telemetry.update();
            }
        } finally {
            follower.hold(follower.pose());
            tick();
        }

        if (centerAim.goalName() != null) {
            shootGoal = centerAim.goalName();
        }
        boolean camera = locked && centerAim.cameraConfirmed();
        if (camera) {
            cameraLocks++;
        }
        lockNote = String.format("step %d %s in %.2f s: %s", index + 1,
                camera ? "CAMERA LOCK" : locked ? "map aim (camera never saw the goal)" : "AIM TIMEOUT - shooting anyway",
                aimTimer.seconds(), centerAim.describe());
        return camera;
    }

    private void fixPoseFromCamera(int index, int total, Step step) {
        if (!CAMERA_POSE_FIX) {
            poseFixNote = "turned off";
            return;
        }
        if (!scanner.isAvailable()) {
            poseFixNote = "no camera";
            return;
        }
        long since = Math.max(stoppedNanos, poseFixSinceNanos);
        ElapsedTime waitTimer = new ElapsedTime();
        GoalScanner.Relocalization fix = null;
        while (canKeepRunning()) {
            tick();
            fix = scanner.sweepFix(follower.pose(), GoalAim.goalPoints(), since,
                    POSE_FIX_MIN_SAMPLES, POSE_FIX_MAX_TURN_RATE_DEG_PER_SEC);
            if (fix != null || waitTimer.seconds() >= POSE_FIX_WAIT_SECONDS) {
                break;
            }
            addStepTelemetry(index, total, step, "camera pose check");
            telemetry.update();
        }
        if (fix == null) {
            poseFixNote = String.format("step %d: not enough steady goal frames - kept odometry", index + 1);
            return;
        }

        Pose here = follower.pose();
        double ex = fix.pose.x() - here.x();
        double ey = fix.pose.y() - here.y();
        double eh = normalizeRadians(fix.pose.heading() - here.heading());
        double off = Math.hypot(ex, ey);
        double offDegrees = Math.toDegrees(eh);
        if (off > POSE_FIX_MAX_INCHES || Math.abs(offDegrees) > POSE_FIX_MAX_DEGREES) {
            poseFixNote = String.format("step %d REFUSED: camera says %.1f in %+.1f deg off (limit %.1f in %.1f deg)",
                    index + 1, off, offDegrees, POSE_FIX_MAX_INCHES, POSE_FIX_MAX_DEGREES);
            return;
        }
        double headingGain = fix.goals >= 2 ? POSE_FIX_HEADING_GAIN : 0.0;
        if (off < POSE_FIX_MIN_INCHES && Math.abs(offDegrees * headingGain) < 0.5) {
            poseFixNote = String.format("step %d: camera agrees (%.1f in %+.1f deg)", index + 1, off, offDegrees);
            return;
        }
        Pose fixed = new Pose(here.x() + POSE_FIX_GAIN * ex, here.y() + POSE_FIX_GAIN * ey,
                normalizeRadians(here.heading() + headingGain * eh));
        follower.setPose(fixed);
        follower.hold(fixed);
        poseFixSinceNanos = System.nanoTime() + FRAME_IN_FLIGHT_NANOS;
        poseFixes++;
        tick();
        poseFixNote = String.format("step %d: moved pose %.1f in %+.1f deg  (%s)", index + 1,
                POSE_FIX_GAIN * off, Math.toDegrees(headingGain * eh), fix.describe());
    }

    private void applyRangeTrim(Step step) {
        if (!RANGE_VELOCITY_TRIM) {
            rangeNote = "turned off";
            return;
        }
        if (step.velocity > 0 || AUTO_VELOCITY_FROM_ZONES) {
            rangeNote = "step has its own velocity - no trim";
            return;
        }
        if (shootGoal == null || !GoalAim.goalsConfirmed(alliance)) {
            rangeNote = "no goal - no trim";
            return;
        }
        double planned = GoalAim.solveNamed(alliance, step.to, shootGoal).distance;
        double actual = GoalAim.solveNamed(alliance, follower.pose(), shootGoal).distance;
        double slope = actual > RangeShot.ANCHOR_INCHES ? RangeShot.FAR_TICKS_PER_INCH : RangeShot.TICKS_PER_INCH;
        double trim = Range.clip(slope * (actual - planned), -RANGE_MAX_TRIM, RANGE_MAX_TRIM);
        if (Double.isNaN(trim)) {
            trim = 0.0;
        }
        launcher.setTargetVelocity(Launcher.AUTO_TARGET_VELOCITY + trim);
        rangeNote = String.format("%s planned %.1f in, actual %.1f in -> %+.0f = %.0f ticks/s",
                shootGoal, planned, actual, trim, launcher.targetVelocity());
    }

    private String checkStartPlacement() {
        GoalScanner.Relocalization fix = scanner.sweepFix(follower.pose(), GoalAim.goalPoints(), initSinceNanos,
                POSE_FIX_MIN_SAMPLES, POSE_FIX_MAX_TURN_RATE_DEG_PER_SEC);
        if (fix == null) {
            return startCheckNote;
        }
        Pose start = startPose();
        double off = Math.hypot(fix.pose.x() - start.x(), fix.pose.y() - start.y());
        double offDegrees = Math.toDegrees(normalizeRadians(fix.pose.heading() - start.heading()));
        boolean headingKnown = fix.goals >= 2;
        boolean bad = off > START_CHECK_WARN_INCHES || (headingKnown && Math.abs(offDegrees) > START_CHECK_WARN_DEGREES);
        startCheckNote = String.format("%s camera says %.1f in%s from the start pose (%s)",
                bad ? "!! RE-PLACE THE ROBOT:" : "OK:", off,
                headingKnown ? String.format(" %+.1f deg", offDegrees) : "", fix.names);
        return startCheckNote;
    }

    double normalizeRadians(double radians) {
        double value = radians;
        while (value > Math.PI) {
            value -= 2.0 * Math.PI;
        }
        while (value < -Math.PI) {
            value += 2.0 * Math.PI;
        }
        return value;
    }

    private void runIntake(int index, int total, Step step) {
        double seconds = Math.min(step.intakeSeconds, MAX_ACTION_SECONDS);
        boolean clamped = step.intakeSeconds > MAX_ACTION_SECONDS;

        intake.setPower(Constants.INTAKE_POWER);

        ElapsedTime intakeTimer = new ElapsedTime();
        while (canKeepRunning() && intakeTimer.seconds() < seconds) {
            tick();
            addStepTelemetry(index, total, step, "intaking");
            telemetry.addData("Intake time", "%.1f / %.1f s", intakeTimer.seconds(), seconds);
            if (clamped) {
                telemetry.addData("WARNING", "intake clamped from %.1f to %.1f s",
                        step.intakeSeconds, MAX_ACTION_SECONDS);
            }
            telemetry.update();
        }

        intake.setPower(0.0);
    }

    private void holdFor(double seconds) {
        double limit = Math.min(seconds, MAX_ACTION_SECONDS);
        ElapsedTime timer = new ElapsedTime();
        while (canKeepRunning() && timer.seconds() < limit) {
            tick();
        }
    }

    private void addAimTelemetry() {
        telemetry.addData("Pose aim", poseAimNote);
        telemetry.addData("Camera aim", lockNote);
        telemetry.addData("Pose fix", poseFixNote);
        telemetry.addData("Range trim", rangeNote);
    }

    void addStepTelemetry(int index, int total, Step step, String phase) {
        Pose pose = follower.pose();
        telemetry.addData("Step", "%d / %d  %s", index + 1, total, step.name);
        telemetry.addData("Phase", phase);
        telemetry.addData("Plan", step.actions());
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Target", formatPose(step.to));
        telemetry.addData("Current", formatPose(pose));
        telemetry.addData("Distance to target", "%.1f in", step.to.distance(pose));
        telemetry.addData("Runtime", "%.1f / %.1f s", runtime.seconds(), AUTONOMOUS_BUDGET_SECONDS);
    }

    private static String formatPose(Pose pose) {
        return String.format("x %.1f  y %.1f  h %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private void stopAll() {
        intake.setPower(0.0);
        launcher.shutdown();
        follower.stop();
        follower.update();
    }

    Step path(int number) {
        return new Step(AutoLibrary.number(number), alliance);
    }

    static final class Step {
        final AutoLibrary.Leg leg;
        final String name;
        final Pose to;
        int shots = 0;
        double intakeSeconds = 0.0;
        boolean intakeWhileDriving = false;
        double pauseSeconds = 0.0;
        double waitSeconds = 0.0;
        double velocity = 0.0;
        boolean untilEmpty = false;
        boolean feedAll = false;
        boolean hunt = false;
        double timeoutSeconds;

        Step(AutoLibrary.Leg leg, GoalScanner.Alliance alliance) {
            this.leg = leg;
            this.name = leg.describe();
            this.to = leg.end(alliance);
            this.timeoutSeconds = leg.timeoutSeconds();
        }

        Step shoot(int count) {
            shots = count;
            return this;
        }

        Step intake(double seconds) {
            intakeSeconds = seconds;
            return this;
        }

        Step intakeWhileDriving() {
            intakeWhileDriving = true;
            return this;
        }

        Step waitFirst(double seconds) {
            waitSeconds = seconds;
            return this;
        }

        Step feeds(int count) {
            shots = count;
            feedAll = true;
            return this;
        }

        Step hunt() {
            hunt = true;
            return this;
        }

        Step untilEmpty() {
            untilEmpty = true;
            return this;
        }

        Step velocity(double ticksPerSecond) {
            velocity = ticksPerSecond;
            return this;
        }

        Step pause(double seconds) {
            pauseSeconds = seconds;
            return this;
        }

        Step timeout(double seconds) {
            timeoutSeconds = seconds;
            return this;
        }

        String actions() {
            StringBuilder text = new StringBuilder();
            if (intakeWhileDriving) text.append("  intake-drive");
            if (hunt) text.append("  ball-hunt");
            if (shots > 0) text.append(String.format(feedAll ? "  feed %d" : "  shoot %d", shots));
            if (velocity > 0) text.append(String.format(" @%.0f", velocity));
            if (intakeSeconds > 0) text.append(String.format("  intake %.1fs", intakeSeconds));
            if (waitSeconds > 0) text.append(String.format("  wait %.1fs", waitSeconds));
            if (pauseSeconds > 0) text.append(String.format("  pause %.1fs", pauseSeconds));
            return text.length() == 0 ? "drive" : text.toString().trim();
        }
    }
}
