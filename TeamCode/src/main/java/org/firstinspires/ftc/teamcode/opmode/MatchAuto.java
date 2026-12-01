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

        steps.add(path(1).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));

        steps.add(path(72));

        return steps;
    }

    private static final double MAX_ACTION_SECONDS = 8.0;
    public static double SETTLE_SECONDS_BEFORE_SHOOT = 0.2;
    public static double TURN_TOLERANCE_DEGREES = 2.0;
    public static int EMPTY_AFTER_MISSES = 2;
    public static double PARK_CLOSE_ENOUGH_INCHES = 4.0;
    public static boolean AUTO_VELOCITY_FROM_ZONES = false;
    public static boolean VISION_RELOCALIZE = false;
    public static int RELOCALIZE_MIN_SAMPLES = 5;
    public static double RELOCALIZE_MAX_SPREAD_INCHES = 1.5;
    public static double RELOCALIZE_MIN_INCHES = 0.75;
    public static double RELOCALIZE_MAX_INCHES = 10.0;

    private static final double AUTONOMOUS_BUDGET_SECONDS = FieldPoints.AUTONOMOUS_BUDGET_SECONDS;
    private static final double MIN_PATH_LENGTH_INCHES = FieldPoints.MIN_PATH_LENGTH_INCHES;
    private static final String CONFIRM_FLAGS = "POINTS_CONFIRMED (and PARK_ROUTE_CONFIRMED for rack points, FAR_START_CONFIRMED for FAR_START)";

    private static final boolean VISION_AIMING_ENABLED = FieldPoints.VISION_AIMING_ENABLED;

    private static final double AIM_BEARING_TOLERANCE_DEGREES = FieldPoints.AIM_BEARING_TOLERANCE_DEGREES;
    private static final double AIM_BEARING_MAX_CORRECTION_DEGREES = FieldPoints.AIM_BEARING_MAX_CORRECTION_DEGREES;
    private static final double AIM_HEADING_SETTLE_TOLERANCE_DEGREES = FieldPoints.AIM_HEADING_SETTLE_TOLERANCE_DEGREES;

    private static final double SCAN_TIMEOUT_SECONDS = FieldPoints.SCAN_TIMEOUT_SECONDS;
    private static final double AIM_TURN_TIMEOUT_SECONDS = FieldPoints.AIM_TURN_TIMEOUT_SECONDS;
    private static final double PER_SHOT_TIMEOUT_SECONDS = FieldPoints.PER_SHOT_TIMEOUT_SECONDS;

    private static final double CONFIRM_SCAN_SECONDS = 0.4;
    private static final int AIM_MAX_TURN_PASSES = 2;
    private static final double AIM_MIN_PASS_SECONDS = 0.40;

    private static final double LOCALIZER_CHECK_SECONDS = 3.0;
    private static final double LOCALIZER_BACKWARD_LIMIT_INCHES = 3.0;
    private static final int LOCALIZER_FAULT_TICKS = 5;
    private static final double LOCALIZER_POD_DOMINANCE = 3.0;

    private String localizerFault = null;
    private String localizerFix = null;
    private String localizerCheck = null;

    private Follower follower;
    private GoalScanner scanner;
    private DcMotor intake;
    private Launcher launcher;

    private final ElapsedTime runtime = new ElapsedTime();
    private boolean parking = false;
    private String parkResult = "not started";

    private GoalScanner.Alliance alliance = FieldPoints.DEFAULT_ALLIANCE;

    private String lastPathResult = "none";
    private String lastShotResult = "none";
    private String stopReason = "mission complete";

    private String aimCluster = "none";
    private int aimSamples = 0;
    private double aimSpread = 0.0;
    private double aimRange = 0.0;
    private double aimErrorBefore = 0.0;
    private double aimErrorAfter = 0.0;
    private GoalScanner.Estimate lastVision = null;
    private String relocalizeNote = "off";
    private boolean visionMissedThisStep = false;
    private long aimSightingAgeMs = -1L;
    private boolean aimUsedFallback = true;
    private String aimNote = "not aimed yet";
    private String poseAimNote = "not aimed yet";
    private String shootGoal = null;
    private String aimTurnResult = "no turn yet";
    private int aimTurnPasses = 0;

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
                    telemetry.addLine("Wait for Camera = STREAMING before pressing START.");
                }

                if (!pointsConfirmed()) {
                    telemetry.addLine("!! " + alliance + " FIELD POINTS NOT CONFIRMED - AUTO WILL NOT MOVE");
                    telemetry.addLine("Measure the real coordinates in " + pointsFile() + ",");
                    telemetry.addLine("then set " + CONFIRM_FLAGS + " = true.");
                }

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
            telemetry.addData("Last aim", aimNote);
            telemetry.addData("Relocalize", relocalizeNote);
            telemetry.addData("Vision frames", "%d updates, %d with a cluster",
                    scanner.updateCount(), scanner.clusterFrameCount());
            telemetry.update();
        } finally {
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

    private void tick() {
        follower.update();
        PanelsBridge.drawRobot(follower.pose());
        scanner.update(follower.pose());
        launcher.update();
    }

    private boolean budgetExhausted() {
        return runtime.seconds() >= AUTONOMOUS_BUDGET_SECONDS;
    }

    private boolean canKeepRunning() {
        return opModeIsActive() && !budgetExhausted() && !parkDue();
    }

    double parkAtSeconds() {
        return -1.0;
    }

    double parkSegmentTimeoutSeconds() {
        return 4.0;
    }

    Pose[] parkRoute(Pose here) {
        return null;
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
        lastVision = null;
        visionMissedThisStep = false;
        int detected = 0;
        int fired = 0;
        int misses = 0;
        boolean empty = false;
        boolean turnedDown = false;
        for (int shot = 0; shot < shots && canKeepRunning(); shot++) {
            if (goalTurnedDown()) {
                turnedDown = true;
                break;
            }
            scanAimAndCommit(index, total, step, shot, shots);
            if (goalTurnedDown()) {
                turnedDown = true;
                break;
            }
            fired++;
            if (fireOne(index, total, step, String.format("shot %d / %d", shot + 1, shots))) {
                detected++;
                misses = 0;
            } else {
                misses++;
            }
            if (step.untilEmpty && misses >= EMPTY_AFTER_MISSES) {
                empty = true;
                break;
            }
        }
        for (int extra = 0; !turnedDown && !empty && detected < shots && extra < Launcher.AUTO_EXTRA_ATTEMPTS && canKeepRunning(); extra++) {
            if (goalTurnedDown()) {
                turnedDown = true;
                break;
            }
            fired++;
            if (fireOne(index, total, step, String.format("extra feed %d", extra + 1))) {
                detected++;
            }
        }

        Launcher.Shot last = launcher.lastShot();
        lastShotResult = String.format("step %d: %d / %d shots detected%s%s%s", index + 1, detected, shots,
                empty ? String.format("  EMPTY after %d misses", misses) : "",
                turnedDown ? String.format("  STOPPED after %d feeds - goal turned down", fired) : "",
                last == null ? "" : "  last " + last.summary());

        relocalizeFromVision();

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

    private void scanAimAndCommit(int index, int total, Step step, int shot, int shots) {
        ElapsedTime aimTimer = new ElapsedTime();

        aimCluster = "none";
        aimSamples = 0;
        aimSpread = 0.0;
        aimRange = 0.0;
        aimErrorBefore = 0.0;
        aimErrorAfter = 0.0;
        aimSightingAgeMs = -1L;
        aimTurnResult = "no turn needed";
        aimTurnPasses = 0;

        if (!VISION_AIMING_ENABLED) {
            commitFallback("vision aiming disabled in FieldPoints");
            return;
        }
        if (!scanner.isAvailable()) {
            commitFallback("no camera: " + scanner.fault());
            return;
        }

        double scanLimit = visionMissedThisStep ? 0.0 : Math.min(SCAN_TIMEOUT_SECONDS, remainingAimSeconds(aimTimer));
        GoalScanner.Estimate target;
        if (scanLimit <= 0.0) {
            tick();
            target = usableEstimate(0L);
        } else {
            target = waitForEstimate(scanLimit, 0L, index, total, step, shot, shots, "scanning");
        }

        if (target == null) {
            visionMissedThisStep = true;
            commitFallback(String.format("no steady %s sighting (%d frames, spread <= %.1f in) in %.2f s",
                    shootGoal != null ? shootGoal : alliance.firstCluster + " / " + alliance.secondCluster,
                    GoalScanner.ESTIMATE_MIN_SAMPLES, Constants.VISION_MAX_SPREAD_INCHES, scanLimit));
            return;
        }

        recordAim(target);
        aimErrorBefore = visionHeadingErrorDegrees(target);
        aimErrorAfter = aimErrorBefore;
        boolean confirmedAfterTurn = false;

        while (Math.abs(aimErrorAfter) > AIM_BEARING_TOLERANCE_DEGREES
                && aimTurnPasses < AIM_MAX_TURN_PASSES
                && remainingAimSeconds(aimTimer) >= AIM_MIN_PASS_SECONDS
                && canKeepRunning()) {

            aimTurnPasses++;
            boolean settled = turnToVisionHeading(target, aimTimer, index, total, step, shot, shots);
            long turnEndNanos = System.nanoTime();

            GoalScanner.Estimate confirm = waitForEstimate(
                    Math.min(CONFIRM_SCAN_SECONDS, remainingAimSeconds(aimTimer)),
                    turnEndNanos, index, total, step, shot, shots, "confirming");

            if (confirm == null) {
                aimErrorAfter = visionHeadingErrorDegrees(target);
                aimTurnResult = aimTurnResult + " (no new frames after the turn)";
                break;
            }

            confirmedAfterTurn = true;
            target = confirm;
            recordAim(target);
            aimErrorAfter = visionHeadingErrorDegrees(target);

            if (!settled) {
                break;
            }
        }

        if (aimTurnPasses == 0) {
            aimTurnResult = String.format("no turn, already within %.1f deg", AIM_BEARING_TOLERANCE_DEGREES);
        } else {
            aimTurnResult = String.format("%s | %d pass, residual %.1f deg%s", aimTurnResult, aimTurnPasses,
                    aimErrorAfter, confirmedAfterTurn ? "" : " UNCONFIRMED");
        }

        lastVision = target;
        aimUsedFallback = false;
        aimNote = String.format("%s %d frames spread %.1f in  dist %.1f in  error %.1f -> %.1f deg",
                aimCluster, aimSamples, aimSpread, aimRange, aimErrorBefore, aimErrorAfter);
    }

    private void recordAim(GoalScanner.Estimate target) {
        aimCluster = target.shortName;
        aimSamples = target.samples;
        aimSpread = target.spread;
        aimRange = target.distanceFrom(follower.pose());
        aimSightingAgeMs = target.ageMs();
    }

    private double shotVelocity(Step step, GoalAim.Solution aim) {
        if (step.velocity > 0) {
            return step.velocity;
        }
        return AUTO_VELOCITY_FROM_ZONES ? aim.velocity : Launcher.AUTO_TARGET_VELOCITY;
    }

    private void commitFallback(String reason) {
        aimUsedFallback = true;
        aimNote = "NO VISION TURN - " + reason;
    }

    private double remainingAimSeconds(ElapsedTime aimTimer) {
        return Math.max(0.0, PER_SHOT_TIMEOUT_SECONDS - aimTimer.seconds());
    }

    private double visionHeadingErrorDegrees(GoalScanner.Estimate target) {
        return Math.toDegrees(normalizeRadians(visionHeading(target) - follower.pose().heading()));
    }

    private double visionHeading(GoalScanner.Estimate target) {
        return target.headingFrom(follower.pose()) + Math.toRadians(Constants.SHOOTER_HEADING_OFFSET_DEGREES);
    }

    private GoalScanner.Estimate usableEstimate(long sinceNanoTime) {
        GoalScanner.Estimate estimate;
        if (shootGoal != null) {
            estimate = scanner.estimate(shootGoal, sinceNanoTime);
        } else {
            GoalScanner.Estimate first = scanner.estimate(alliance.firstCluster, sinceNanoTime);
            GoalScanner.Estimate second = scanner.estimate(alliance.secondCluster, sinceNanoTime);
            estimate = first == null ? second
                    : second == null ? first
                    : first.distance <= second.distance ? first : second;
        }
        if (estimate == null || estimate.spread > Constants.VISION_MAX_SPREAD_INCHES) {
            return null;
        }
        if (GoalAim.goalsConfirmed(alliance)) {
            Pose mapGoal = GoalAim.solveNamed(alliance, follower.pose(), estimate.shortName).goal;
            if (!GoalAim.visionAgrees(estimate, mapGoal, follower.pose())) {
                return null;
            }
        }
        return estimate;
    }

    private GoalScanner.Estimate waitForEstimate(double seconds, long sinceNanoTime, int index, int total, Step step,
                                                 int shot, int shots, String phase) {
        ElapsedTime scanTimer = new ElapsedTime();
        GoalScanner.Estimate found = null;

        while (canKeepRunning() && scanTimer.seconds() < seconds) {
            tick();
            found = usableEstimate(sinceNanoTime);
            if (found != null) {
                break;
            }
            addStepTelemetry(index, total, step, phase);
            telemetry.addData("Shot", "%d / %d", shot + 1, shots);
            telemetry.addData("Camera", scanner.cameraState());
            telemetry.addData("Looking for", shootGoal != null ? shootGoal
                    : alliance.firstCluster + " or " + alliance.secondCluster);
            telemetry.addData("Candidates", scanner.candidateSummary(alliance));
            telemetry.addData("Scan time", "%.2f / %.2f s", scanTimer.seconds(), seconds);
            telemetry.update();
        }
        return found;
    }

    private boolean turnToVisionHeading(GoalScanner.Estimate target, ElapsedTime aimTimer, int index, int total,
                                        Step step, int shot, int shots) {
        Pose here = follower.pose();
        double goalHeading = visionHeading(target);
        double wanted = Math.toDegrees(normalizeRadians(goalHeading - here.heading()));
        double clipped = Range.clip(wanted, -AIM_BEARING_MAX_CORRECTION_DEGREES, AIM_BEARING_MAX_CORRECTION_DEGREES);
        goalHeading = here.heading() + Math.toRadians(clipped);
        follower.hold(here.withHeading(goalHeading));

        double limit = Math.min(AIM_TURN_TIMEOUT_SECONDS, remainingAimSeconds(aimTimer));
        ElapsedTime turnTimer = new ElapsedTime();
        boolean settled = false;

        while (canKeepRunning() && turnTimer.seconds() < limit) {
            tick();
            double errorDegrees = Math.toDegrees(normalizeRadians(goalHeading - follower.pose().heading()));
            if (Math.abs(errorDegrees) <= AIM_HEADING_SETTLE_TOLERANCE_DEGREES) {
                settled = true;
                break;
            }
            addStepTelemetry(index, total, step, "vision aiming turn");
            telemetry.addData("Shot", "%d / %d", shot + 1, shots);
            telemetry.addData("Turn pass", "%d / %d", aimTurnPasses, AIM_MAX_TURN_PASSES);
            telemetry.addData("Target", target.describe());
            telemetry.addData("Turning", "%.1f deg  (clipped from %.1f)", clipped, wanted);
            telemetry.addData("Heading error", "%.1f deg", errorDegrees);
            telemetry.addData("Turn time", "%.2f / %.2f s", turnTimer.seconds(), limit);
            telemetry.update();
        }

        aimTurnResult = settled
                ? String.format("turned %.1f deg in %.2f s", clipped, turnTimer.seconds())
                : String.format("TURN TIMEOUT after %.2f s (wanted %.1f deg) - shooting anyway",
                        turnTimer.seconds(), clipped);

        return settled;
    }

    private void relocalizeFromVision() {
        relocalizeNote = "off";
        if (!VISION_RELOCALIZE) {
            return;
        }
        if (lastVision == null || !GoalAim.goalsConfirmed(alliance) || !scanner.isAvailable()) {
            relocalizeNote = "skipped - no vision lock this step";
            return;
        }
        GoalScanner.Estimate estimate = scanner.estimate(lastVision.shortName);
        if (estimate == null || estimate.samples < RELOCALIZE_MIN_SAMPLES
                || estimate.spread > RELOCALIZE_MAX_SPREAD_INCHES) {
            relocalizeNote = "skipped - not enough steady frames";
            return;
        }
        Pose here = follower.pose();
        Pose mapGoal = GoalAim.solveNamed(alliance, here, estimate.shortName).goal;
        double dx = mapGoal.x() - estimate.x;
        double dy = mapGoal.y() - estimate.y;
        double shift = Math.hypot(dx, dy);
        if (shift < RELOCALIZE_MIN_INCHES) {
            relocalizeNote = String.format("pose already within %.1f in", shift);
            return;
        }
        if (shift > RELOCALIZE_MAX_INCHES) {
            relocalizeNote = String.format("REFUSED - camera says %.1f in off (limit %.1f)", shift, RELOCALIZE_MAX_INCHES);
            return;
        }
        follower.setPose(new Pose(here.x() + dx, here.y() + dy, here.heading()));
        relocalizeNote = String.format("moved pose %.1f in (%+.1f, %+.1f) from %s", shift, dx, dy, estimate.shortName);
    }

    private double normalizeRadians(double radians) {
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
        telemetry.addData("Aim source", aimUsedFallback ? "NO VISION TURN" : "VISION");
        telemetry.addData("Aim cluster", "%s  %d frames  spread %.1f in", aimCluster, aimSamples, aimSpread);
        telemetry.addData("Aim range", "%.1f in", aimRange);
        telemetry.addData("Aim error", "before %.1f deg -> after %.1f deg", aimErrorBefore, aimErrorAfter);
        telemetry.addData("Relocalize", relocalizeNote);
        telemetry.addData("Sighting age", aimSightingAgeMs < 0 ? "n/a" : aimSightingAgeMs + " ms");
        telemetry.addData("Aim turn passes", "%d / %d", aimTurnPasses, AIM_MAX_TURN_PASSES);
        telemetry.addData("Aim turn", aimTurnResult);
        telemetry.addData("Aim note", aimNote);
    }

    private void addStepTelemetry(int index, int total, Step step, String phase) {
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
            if (shots > 0) text.append(String.format("  shoot %d", shots));
            if (velocity > 0) text.append(String.format(" @%.0f", velocity));
            if (intakeSeconds > 0) text.append(String.format("  intake %.1fs", intakeSeconds));
            if (waitSeconds > 0) text.append(String.format("  wait %.1fs", waitSeconds));
            if (pauseSeconds > 0) text.append(String.format("  pause %.1fs", pauseSeconds));
            return text.length() == 0 ? "drive" : text.toString().trim();
        }
    }
}
