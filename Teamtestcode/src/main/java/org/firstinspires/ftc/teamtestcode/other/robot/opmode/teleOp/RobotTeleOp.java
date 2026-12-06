package org.firstinspires.ftc.teamtestcode.other.robot.opmode.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.localization.Localizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamtestcode.other.robot.launcher.Launcher;
import org.firstinspires.ftc.teamtestcode.other.robot.launcher.RangeShot;
import org.firstinspires.ftc.teamtestcode.other.robot.launcher.ShotLog;
import org.firstinspires.ftc.teamtestcode.other.robot.launcher.ShotZones;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.CenterAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.FieldPoints;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.PoseHandoff;
import org.firstinspires.ftc.teamtestcode.panels.PanelsBridge;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Locale;
import java.util.Set;

@Configurable
@TeleOp(name = "Robot TeleOp", group = "Testing")
public class RobotTeleOp extends OpMode {

    public static double SLOW_SCALE = 0.35;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_PRESS_THRESHOLD = 0.5;
    private static final double TRIGGER_RELEASE_THRESHOLD = 0.3;

    public static double TELEOP_INTAKE_POWER = 0.8;
    public static double INTAKE_REVERSE_POWER = -1.0;

    public static double OUTTAKE_SMALL_STEP = 25.0;
    public static double OUTTAKE_BIG_STEP = 100.0;
    private static final int READY_RUMBLE_MS = 200;
    private static final double MAX_VELOCITY_TRIM = Launcher.MAX_TARGET_VELOCITY - Launcher.MIN_TARGET_VELOCITY;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;
    private DcMotor intake;
    private Servo flowerIntake;
    private Launcher launcher;
    private Localizer localizer;
    private String localizerFault = "";
    private GoalScanner scanner;
    private GoalScanner.GoalView goalView = GoalScanner.GoalView.NOT_SEEN;

    private GoalScanner.Alliance alliance = FieldPoints.DEFAULT_ALLIANCE;
    private boolean poseFromAuto = false;

    private boolean intakeOn = false;
    private boolean transferLatched = false;
    private int flowerIndex = Constants.FLOWER_START_INDEX;
    private boolean slowMode = false;
    private boolean singleMode = true;

    private boolean leftTriggerLatched = false;
    private boolean rightTriggerLatched = false;
    private boolean singleTriggerLatched = false;
    private boolean wasReady = false;
    private double overshootStartedAt = -1.0;
    private double overshootPeakAt = -1.0;
    private double overshootNow = 0.0;

    public static double START_OVERSHOOT = 0.0;
    public static double START_OVERSHOOT_DECAY_SECONDS = 2.0;
    public static double START_OVERSHOOT_MAX_CLIMB_SECONDS = 3.0;

    public static double AIM_NUDGE_DEGREES = 0.5;
    public static boolean AUTO_BACKUP = true;
    public static double BACKUP_START_INCHES = 42.0;
    public static double BACKUP_TARGET_INCHES = 46.0;
    public static double BACKUP_MIN_POWER = 0.15;
    public static double BACKUP_MAX_POWER = 0.4;
    public static double BACKUP_GAIN = 0.05;
    public static double BACKUP_MAX_SECONDS = 2.5;
    private final CenterAim centerAim = new CenterAim();
    private String aimCalMessage = "";

    public static double RELOC_MIN_CHANGE_INCHES = 1.0;
    public static double RELOC_MIN_CHANGE_DEGREES = 1.0;
    public static double RELOC_AFTER_START_SECONDS = 2.0;
    public static double SCAN_TURN_POWER = 0.25;
    public static double SCAN_PAUSE_SECONDS = 0.6;
    public static double SCAN_MAX_SECONDS = 10.0;
    public static double SCAN_MAX_TURN_DEGREES = 400.0;
    private boolean scanning = false;
    private double scanStartedAt = -1.0;
    private long scanStartNanos = 0L;
    private double scanTurned = 0.0;
    private double scanLastHeading = Double.NaN;
    private double scanPausedUntil = -1.0;
    private final Set<String> scanPaused = new HashSet<String>();
    public static boolean CAMERA_FUSION = true;
    public static double FUSION_PERIOD_SECONDS = 0.3;
    public static double FUSION_GAIN = 0.6;
    public static double FUSION_HEADING_GAIN = 0.5;
    public static int FUSION_MIN_SAMPLES = 3;
    public static double FUSION_MAX_TURN_RATE_DEG_PER_SEC = 60.0;
    private static final long FRAME_IN_FLIGHT_NANOS = 150_000_000L;
    private long fusionSinceNanos = 0L;
    private double fusionLastAt = -1.0;
    private int fusionCount = 0;
    private String fusionMessage = "no goal seen yet";
    private boolean cameraLocated = false;
    private String relocMessage = "waiting to see a goal";
    private double relocUntil = -1.0;
    private double velocityTrim = 0.0;
    private boolean rangeMode = true;
    private boolean trimResetLatched = false;
    private double rangeVelocity = Double.NaN;
    private double lockedBase = Double.NaN;
    private double rangeDistance = Double.NaN;
    private int shotsLogged = 0;
    private double lastShotDistance = Double.NaN;
    private double lastShotVelocity = Double.NaN;
    private int lastShotNumber = -1;
    private int savedShotNumber = -1;
    private String shotLogMessage = "";
    private boolean burstThisHold = false;
    private boolean autoBurstPending = false;
    private int autoBurstEndShot = 0;
    private boolean wasAimHeld = false;
    private boolean backingUp = false;
    private double backupStartedAt = -1.0;
    private double backupAxial = 0.0;
    private double backupLateral = 0.0;
    private String backupMessage = "";
    private final double[] lastWritten = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] writtenAt = {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
    private static final double REWRITE_SECONDS = 0.25;
    private double lastLoopAt = -1.0;
    private double loopMs = 0.0;


    @Override
    public void init() {
        leftFront = initMotor(Constants.FRONT_LEFT_MOTOR_NAME, true);
        leftBack = initMotor(Constants.BACK_LEFT_MOTOR_NAME, true);
        rightFront = initMotor(Constants.FRONT_RIGHT_MOTOR_NAME, false);
        rightBack = initMotor(Constants.BACK_RIGHT_MOTOR_NAME, false);

        intake = hardwareMap.get(DcMotor.class, Constants.INTAKE);
        intake.setDirection(Constants.INTAKE_DIRECTION);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flowerIntake = hardwareMap.get(Servo.class, Constants.FLOWER_INTAKE);
        launcher = new Launcher(hardwareMap);
        launcher.streamBurst = true;
        launcher.setQueueExpireSeconds(Launcher.TELEOP_QUEUE_EXPIRE_SECONDS);
        launcher.setReadyTimeoutSeconds(Launcher.TELEOP_READY_TIMEOUT_SECONDS);
        try {
            localizer = Constants.createLocalizer(hardwareMap);
        } catch (RuntimeException e) {
            localizer = null;
            localizerFault = e.getMessage();
        }

        alliance = PoseHandoff.alliance();
        Pose handoff = PoseHandoff.pose();
        poseFromAuto = handoff != null;
        if (localizer != null) {
            localizer.setPose(poseFromAuto ? handoff : GoalAim.parkPose(alliance));
        }

        scanner = new GoalScanner(hardwareMap, Constants.CAMERA_ENABLED_IN_MATCH);

        telemetry.addData("Outtake velocity", "%.0f ticks/s", () -> launcher.measuredVelocity());
        telemetry.addData("Counterwheel velocity", "%.0f ticks/s", () -> launcher.counterVelocity());
    }

    @Override
    public void init_loop() {
        launcher.sense();

        GoalScanner.Alliance picked = alliance;
        if (gamepad1.x) {
            picked = GoalScanner.Alliance.BLUE;
        }
        if (gamepad1.b && !gamepad1.start) {
            picked = GoalScanner.Alliance.RED;
        }
        if (picked != alliance) {
            alliance = picked;
            if (!poseFromAuto) {
                resetPose();
            }
        }
        if (gamepad1.backWasPressed()) {
            resetPose();
        }

        Pose pose = updatePose();
        scanner.update(pose);
        if (tryRelocalize(pose)) {
            pose = updatePose();
        }
        PanelsBridge.drawRobot(pose);
        telemetry.addData("Status", "Init - nothing is commanded until START");
        telemetry.addData("ALLIANCE", "%s   (gp1 X = BLUE, B = RED)", alliance);
        telemetry.addData("Pose source", poseSource());
        telemetry.addData("Camera position", relocMessage);
        addPoseTelemetry(pose);
        telemetry.addData("Camera", scanner.isAvailable() ? scanner.cameraState() : "NOT AVAILABLE - goal check off  " + scanner.fault());
        telemetry.addLine("Spin the outtake wheel by hand: Outtake velocity must change.");
    }

    @Override
    public void start() {
        PoseHandoff.clear();
        fusionLastAt = -1.0;
        fusionCount = 0;
        markPoseJump();
        relocUntil = getRuntime() + RELOC_AFTER_START_SECONDS;
        intakeOn = false;
        transferLatched = false;
        flowerIndex = Constants.FLOWER_START_INDEX;
        leftTriggerLatched = false;
        rightTriggerLatched = false;
        singleTriggerLatched = false;
        wasReady = false;
        velocityTrim = 0.0;
        rangeMode = true;
        trimResetLatched = false;
        rangeVelocity = Double.NaN;
        lockedBase = Double.NaN;
        burstThisHold = false;
        autoBurstPending = false;
        wasAimHeld = false;
        shotsLogged = launcher.shotsAttempted();
        lastShotNumber = -1;
        savedShotNumber = -1;
        lastShotDistance = Double.NaN;
        lastShotVelocity = Double.NaN;
        shotLogMessage = "";
        launcher.setTargetVelocity(Launcher.DEFAULT_TARGET_VELOCITY);
        launcher.spinUp();
        startOvershoot();
        flowerIntake.setPosition(Constants.FLOWER_POSITIONS[flowerIndex]);
        launcher.update();
    }

    @Override
    public void loop() {
        double loopNow = getRuntime();
        if (lastLoopAt >= 0) {
            loopMs += 0.1 * ((loopNow - lastLoopAt) * 1000.0 - loopMs);
        }
        lastLoopAt = loopNow;
        if (gamepad1.backWasPressed()) {
            resetPose();
        }
        Pose pose = updatePose();
        scanner.update(pose);
        if (gamepad1.aWasPressed()) {
            if (scanning) {
                stopScan("spin scan cancelled (gp1 A)");
            } else if (localizer != null && scanner.isAvailable()) {
                scanning = true;
                relocUntil = -1.0;
                scanStartedAt = loopNow;
                scanStartNanos = System.nanoTime();
                scanTurned = 0.0;
                scanLastHeading = Double.NaN;
                scanPausedUntil = -1.0;
                scanPaused.clear();
                relocMessage = "SPIN SCAN: turning to find goals (gp1 A or sticks = cancel)";
            } else {
                relocMessage = "spin scan needs the camera and Pinpoint";
            }
        }
        if (loopNow < relocUntil && tryRelocalize(pose)) {
            pose = updatePose();
            relocUntil = -1.0;
        }
        if (!scanning && !gamepad1.right_bumper && fuseCamera(pose, loopNow)) {
            pose = updatePose();
        }
        PanelsBridge.drawRobot(pose);

        boolean slowTogglePressed = gamepad1.leftStickButtonWasPressed();
        boolean launcherTogglePressed = gamepad2.yWasPressed();
        boolean transferOnPressed = gamepad2.aWasPressed() && !gamepad2.start;
        boolean transferOffPressed = gamepad2.bWasPressed() && !gamepad2.start;
        boolean flowerUpPressed = gamepad2.rightBumperWasPressed();
        boolean flowerDownPressed = gamepad2.leftBumperWasPressed();
        boolean velocityUpPressed = gamepad2.dpadUpWasPressed();
        boolean velocityDownPressed = gamepad2.dpadDownWasPressed();
        boolean velocityBigUpPressed = gamepad2.dpadRightWasPressed();
        boolean velocityBigDownPressed = gamepad2.dpadLeftWasPressed();

        double leftTriggerValue = gamepad1.left_trigger;
        boolean intakeTogglePressed = triggerRisingEdge(leftTriggerValue, leftTriggerLatched);
        leftTriggerLatched = updateTriggerLatch(leftTriggerValue, leftTriggerLatched);
        double rightTriggerValue = gamepad1.right_trigger;
        boolean firePressed = triggerRisingEdge(rightTriggerValue, rightTriggerLatched);
        rightTriggerLatched = updateTriggerLatch(rightTriggerValue, rightTriggerLatched);
        double modeTriggerValue = gamepad2.left_trigger;
        if (triggerRisingEdge(modeTriggerValue, singleTriggerLatched)) {
            singleMode = !singleMode;
        }
        singleTriggerLatched = updateTriggerLatch(modeTriggerValue, singleTriggerLatched);
        boolean reversing = gamepad1.left_bumper;
        boolean aimHeld = gamepad1.right_bumper;

        if (slowTogglePressed) {
            slowMode = !slowMode;
        }
        if (intakeTogglePressed) {
            intakeOn = !intakeOn;
        }
        if (transferOnPressed) {
            transferLatched = true;
        }
        if (transferOffPressed) {
            transferLatched = false;
        }
        if (launcherTogglePressed) {
            boolean wasOff = launcher.state() == Launcher.State.OFF;
            launcher.toggle();
            if (wasOff) {
                startOvershoot();
            }
        }
        if (flowerUpPressed) {
            flowerIndex = Math.min(flowerIndex + 1, Constants.FLOWER_POSITIONS.length - 1);
        }
        if (flowerDownPressed) {
            flowerIndex = Math.max(flowerIndex - 1, 0);
        }

        if (gamepad1.yWasPressed()) {
            aimCalMessage = CenterAim.calibrate(scanner, alliance);
        }
        if (gamepad1.dpadRightWasPressed()) {
            aimCalMessage = "shots move RIGHT: " + CenterAim.nudge(AIM_NUDGE_DEGREES);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            aimCalMessage = "shots move LEFT: " + CenterAim.nudge(-AIM_NUDGE_DEGREES);
        }
        if (aimHeld && !wasAimHeld) {
            centerAim.start();
        }
        double aimYaw = 0.0;
        boolean aligned = false;
        GoalAim.Solution aim = null;
        if (pose != null && GoalAim.goalsConfirmed(alliance)) {
            if (aimHeld) {
                aimYaw = centerAim.update(pose, scanner, alliance);
                aligned = centerAim.locked();
                aim = centerAim.goalName() == null ? null : GoalAim.solveNamed(alliance, pose, centerAim.goalName());
            } else {
                aim = GoalAim.solveUp(alliance, pose, scanner);
                if (Constants.VISION_AIM_IN_TELEOP) {
                    aim = GoalAim.withVision(aim, pose, scanner);
                }
            }
        }
        GoalAim.Solution shotGoal = aim != null ? aim : pose != null ? GoalAim.solveUp(alliance, pose, scanner) : null;
        ShotZones.Result zone = shotGoal != null ? ShotZones.lookup(shotGoal.distance) : null;
        boolean aiming = aimHeld && aim != null;
        updateBackup(pose, aiming ? aim.goalName : null, aiming, getRuntime());
        goalView = aiming ? scanner.goalView(aim.goalName) : scanner.facingView(alliance);
        boolean goalBlocked = scanner.blocksShot(goalView);

        if (gamepad2.leftStickButtonWasPressed()) {
            rangeMode = !rangeMode;
            rangeVelocity = Double.NaN;
        }
        boolean trimResetNow = gamepad2.right_trigger >= TRIGGER_PRESS_THRESHOLD;
        if (trimResetNow && !trimResetLatched) {
            velocityTrim = 0.0;
        }
        trimResetLatched = trimResetNow;
        rangeDistance = shotGoal != null ? shotGoal.distance : Double.NaN;
        double rangeNow = rangeMode && shotGoal != null ? RangeShot.velocityFor(rangeDistance) : RangeShot.ANCHOR_VELOCITY;
        if (Double.isNaN(rangeVelocity) || Math.abs(rangeNow - rangeVelocity) >= RangeShot.DEADBAND_TICKS) {
            rangeVelocity = rangeNow;
        }
        boolean shotPending = launcher.queuedShots() > 0 || launcher.isBusy();
        if (Double.isNaN(lockedBase) || !shotPending) {
            lockedBase = rangeVelocity;
        }
        double baseVelocity = lockedBase;
        if (velocityUpPressed) {
            velocityTrim += OUTTAKE_SMALL_STEP;
        }
        if (velocityDownPressed) {
            velocityTrim -= OUTTAKE_SMALL_STEP;
        }
        if (velocityBigUpPressed) {
            velocityTrim += OUTTAKE_BIG_STEP;
        }
        if (velocityBigDownPressed) {
            velocityTrim -= OUTTAKE_BIG_STEP;
        }
        velocityTrim = Range.clip(velocityTrim, -MAX_VELOCITY_TRIM, MAX_VELOCITY_TRIM);
        boolean wantsToShoot = rightTriggerLatched || shotPending || aimHeld || gamepad2.x;
        overshootNow = overshoot(baseVelocity + velocityTrim, wantsToShoot);
        launcher.setTargetVelocity(baseVelocity + velocityTrim + overshootNow);

        if (aimHeld && !wasAimHeld) {
            burstThisHold = launcher.queuedShots() > 0 || launcher.isBusy();
        }
        if (autoBurstPending && launcher.shotsAttempted() >= autoBurstEndShot) {
            autoBurstPending = false;
        }
        if (reversing) {
            launcher.cancelShots();
            autoBurstPending = false;
        } else {
            boolean launcherIdle = launcher.queuedShots() == 0 && !launcher.isBusy();
            if (firePressed && launcherIdle) {
                launcher.requestShots(singleMode ? 1 : Launcher.BURST_SIZE);
                burstThisHold = aimHeld;
            }
            if (aiming && aligned && !backingUp && (aim.inEntryAngle || centerAim.cameraConfirmed()) && !goalBlocked && !burstThisHold && launcher.queuedShots() == 0) {
                launcher.requestShots(Launcher.BURST_SIZE);
                burstThisHold = true;
                autoBurstPending = true;
                autoBurstEndShot = launcher.shotsAttempted() + Launcher.BURST_SIZE;
            }
        }
        if (!aimHeld && wasAimHeld) {
            if (autoBurstPending) {
                launcher.cancelShots();
            }
            autoBurstPending = false;
            burstThisHold = false;
        }
        wasAimHeld = aimHeld;
        if (goalBlocked) {
            launcher.cancelShots();
            autoBurstPending = false;
        }
        launcher.setFireAllowed((!aiming || (aligned && !backingUp)) && !goalBlocked);
        launcher.setManualBlockerOpen(gamepad2.x);

        double scale = slowMode ? SLOW_SCALE : 1.0;
        double manualYaw = aiming ? 0.0 : deadzone(gamepad1.right_stick_x);
        if (!aiming) {
            aimYaw = 0.0;
        }
        if (scanning) {
            drive(0.0, 0.0, 0.0, 1.0, updateScan(pose, loopNow));
        } else {
            double axial = deadzone(-gamepad1.left_stick_y);
            double lateral = deadzone(gamepad1.left_stick_x);
            if (backingUp && axial == 0.0 && lateral == 0.0) {
                drive(backupAxial, backupLateral, 0.0, 1.0, aimYaw);
            } else {
                drive(axial, lateral, manualYaw, scale, aimYaw);
            }
        }

        double intakePower;
        if (reversing) {
            intakePower = INTAKE_REVERSE_POWER;
        } else {
            intakePower = intakeOn ? TELEOP_INTAKE_POWER : 0.0;
        }
        if (!reversing && (launcher.isFeeding() || gamepad2.x)) {
            intakePower = Constants.INTAKE_POWER;
        }
        writeCached(4, intake, null, intakePower, false);

        double transferPower;
        if (reversing) {
            transferPower = -Constants.TRANSFER_POWER;
        } else {
            transferPower = (intakeOn || transferLatched || gamepad2.x) ? Constants.TRANSFER_POWER : 0.0;
        }
        launcher.setStagingTransferPower(transferPower);

        writeCached(5, null, flowerIntake, Constants.FLOWER_POSITIONS[flowerIndex], false);
        launcher.update();
        updateShotLog(shotGoal);

        boolean ready = launcher.isReady();
        if (ready && !wasReady) {
            gamepad1.rumble(READY_RUMBLE_MS);
        }
        wasReady = ready;

        addTelemetry(pose, zone, aiming, aligned, baseVelocity, intakePower, transferPower);
    }

    @Override
    public void stop() {
        Arrays.fill(writtenAt, -1.0);
        drive(0.0, 0.0, 0.0, 1.0, 0.0);
        intake.setPower(0.0);
        launcher.shutdown();
        scanner.close();
    }

    private String goalViewText() {
        if (!scanner.isAvailable()) {
            return "no camera - not checked";
        }
        String text;
        switch (goalView) {
            case OPEN:
                text = "OPEN - ok to shoot";
                break;
            case FACING_DOWN:
                text = "FACING DOWN - DON'T SHOOT";
                break;
            default:
                text = "not seen";
                break;
        }
        if (scanner.blocksShot(goalView)) {
            text += "  (shots cancelled, gp2 X still dumps)";
        } else if (!Constants.GOAL_CHECK_CALIBRATED) {
            text += "  (not calibrated - never blocks)";
        }
        return text;
    }

    private Pose updatePose() {
        if (localizer == null) {
            return null;
        }
        localizer.update();
        return localizer.pose();
    }

    private String poseSource() {
        if (cameraLocated) {
            return "CAMERA (saw the goals)";
        }
        return poseFromAuto ? "end of auto - camera will correct it when it sees a goal"
                : "PARK pose (default) - camera will correct it when it sees a goal, gp1 BACK = back to park pose";
    }

    private double updateScan(Pose pose, double now) {
        if (pose == null) {
            stopScan("spin scan stopped - no Pinpoint pose");
            return 0.0;
        }
        if (Math.abs(gamepad1.left_stick_x) > 0.3 || Math.abs(gamepad1.left_stick_y) > 0.3
                || Math.abs(gamepad1.right_stick_x) > 0.3) {
            stopScan("spin scan cancelled (sticks moved)");
            return 0.0;
        }
        if (!Double.isNaN(scanLastHeading)) {
            scanTurned += Math.abs(Math.toDegrees(GoalAim.normalizeRadians(pose.heading() - scanLastHeading)));
        }
        scanLastHeading = pose.heading();
        java.util.Map<String, Pose> goals = GoalAim.goalPoints();
        GoalScanner.Relocalization fix = scanner.sweepFix(pose, goals, scanStartNanos);
        if (fix != null && fix.goals >= 2) {
            applyScan(pose, fix);
            return 0.0;
        }
        if (scanTurned >= SCAN_MAX_TURN_DEGREES || now - scanStartedAt >= SCAN_MAX_SECONDS) {
            if (fix != null) {
                applyScan(pose, fix);
            } else {
                stopScan(String.format("spin scan found NO goal after %.0f deg - position not changed", scanTurned));
            }
            return 0.0;
        }
        for (String name : goals.keySet()) {
            if (!scanPaused.contains(name) && scanner.usableSightingSince(name, scanStartNanos) != null) {
                scanPaused.add(name);
                scanPausedUntil = now + SCAN_PAUSE_SECONDS;
            }
        }
        boolean paused = now < scanPausedUntil;
        relocMessage = String.format("SPIN SCAN: %s  turned %.0f deg  goals locked %d  (gp1 A or sticks = cancel)",
                paused ? "holding still on a goal" : "turning", scanTurned, fix == null ? 0 : fix.goals);
        return paused ? 0.0 : SCAN_TURN_POWER;
    }

    private void applyScan(Pose pose, GoalScanner.Relocalization fix) {
        double moved = Math.hypot(fix.pose.x() - pose.x(), fix.pose.y() - pose.y());
        double turned = Math.toDegrees(GoalAim.normalizeRadians(fix.pose.heading() - pose.heading()));
        localizer.setPose(fix.pose);
        scanner.poseReset();
        markPoseJump();
        cameraLocated = true;
        scanning = false;
        relocMessage = String.format("SPIN SCAN DONE: moved %.1f in %+.1f deg  ->  %s", moved, turned, fix.describe());
        gamepad1.rumble(300);
    }

    private void markPoseJump() {
        fusionSinceNanos = System.nanoTime() + FRAME_IN_FLIGHT_NANOS;
    }

    private boolean fuseCamera(Pose pose, double now) {
        if (!CAMERA_FUSION || localizer == null || pose == null || !scanner.isAvailable()) {
            return false;
        }
        if (fusionLastAt >= 0 && now - fusionLastAt < FUSION_PERIOD_SECONDS) {
            return false;
        }
        GoalScanner.Relocalization fix = scanner.sweepFix(pose, GoalAim.goalPoints(), fusionSinceNanos,
                FUSION_MIN_SAMPLES, FUSION_MAX_TURN_RATE_DEG_PER_SEC);
        if (fix == null) {
            if (fusionLastAt >= 0) {
                fusionMessage = String.format("odometry only for %.1f s (no goal in view)  %d camera fixes so far",
                        now - fusionLastAt, fusionCount);
            }
            return false;
        }
        double ex = fix.pose.x() - pose.x();
        double ey = fix.pose.y() - pose.y();
        double eh = GoalAim.normalizeRadians(fix.pose.heading() - pose.heading());
        double headingGain = fix.goals >= 2 ? FUSION_HEADING_GAIN : 0.0;
        localizer.setPose(new Pose(pose.x() + FUSION_GAIN * ex, pose.y() + FUSION_GAIN * ey,
                GoalAim.normalizeRadians(pose.heading() + headingGain * eh)));
        markPoseJump();
        fusionLastAt = now;
        fusionCount++;
        cameraLocated = true;
        fusionMessage = String.format("CAMERA fusing: odometry was %.1f in %+.1f deg off  (%d goal%s, %d fixes)",
                Math.hypot(ex, ey), Math.toDegrees(eh), fix.goals, fix.goals == 1 ? "" : "s", fusionCount);
        return true;
    }

    private void stopScan(String message) {
        scanning = false;
        relocMessage = message;
    }

    private boolean tryRelocalize(Pose pose) {
        if (localizer == null || !scanner.isAvailable()) {
            return false;
        }
        GoalScanner.Relocalization found = scanner.relocalize(pose, GoalAim.goalPoints());
        if (found == null) {
            return false;
        }
        double moved = pose == null ? Double.POSITIVE_INFINITY : Math.hypot(found.pose.x() - pose.x(), found.pose.y() - pose.y());
        double turned = pose == null ? Double.POSITIVE_INFINITY
                : Math.abs(Math.toDegrees(GoalAim.normalizeRadians(found.pose.heading() - pose.heading())));
        cameraLocated = true;
        if (moved < RELOC_MIN_CHANGE_INCHES && turned < RELOC_MIN_CHANGE_DEGREES) {
            relocMessage = "camera agrees  " + found.describe();
            return false;
        }
        localizer.setPose(found.pose);
        scanner.poseReset();
        markPoseJump();
        relocMessage = String.format("MOVED %.1f in %.1f deg  ->  %s", moved, turned, found.describe());
        return true;
    }

    private void resetPose() {
        if (localizer != null) {
            localizer.setPose(GoalAim.parkPose(alliance));
        }
        scanner.poseReset();
        poseFromAuto = false;
        cameraLocated = false;
        relocMessage = "reset to park pose";
    }

    private void startOvershoot() {
        overshootStartedAt = getRuntime();
        overshootPeakAt = -1.0;
    }

    private double overshoot(double target, boolean cancel) {
        if (overshootStartedAt < 0 || cancel || START_OVERSHOOT <= 0) {
            overshootStartedAt = -1.0;
            return 0.0;
        }
        double now = getRuntime();
        if (overshootPeakAt < 0) {
            boolean reached = launcher.measuredVelocity() >= target + START_OVERSHOOT - Launcher.DEFAULT_READY_TOLERANCE;
            if (!reached && now - overshootStartedAt < START_OVERSHOOT_MAX_CLIMB_SECONDS) {
                return START_OVERSHOOT;
            }
            overshootPeakAt = now;
        }
        double left = START_OVERSHOOT_DECAY_SECONDS <= 0 ? 0.0
                : 1.0 - (now - overshootPeakAt) / START_OVERSHOOT_DECAY_SECONDS;
        if (left <= 0) {
            overshootStartedAt = -1.0;
            return 0.0;
        }
        return START_OVERSHOOT * left;
    }

    private double[] goalVector(Pose pose, String goalName) {
        if (goalName == null) {
            return null;
        }
        GoalScanner.Sighting sight = scanner.latest(goalName);
        if (sight != null && sight.isFresh() && sight.isStrongEnough()) {
            return new double[]{sight.robotForward, sight.robotLeft, 1.0};
        }
        Pose goal = pose == null ? null : GoalAim.goalPoints().get(goalName);
        if (goal == null) {
            return null;
        }
        double dx = goal.x() - pose.x();
        double dy = goal.y() - pose.y();
        double h = pose.heading();
        return new double[]{dx * Math.cos(h) + dy * Math.sin(h), -dx * Math.sin(h) + dy * Math.cos(h), 0.0};
    }

    private void updateBackup(Pose pose, String goalName, boolean aiming, double now) {
        if (!AUTO_BACKUP || !aiming) {
            backingUp = false;
            if (!aiming) {
                backupMessage = "";
            }
            return;
        }
        double[] v = goalVector(pose, goalName);
        double d = v == null ? Double.NaN : Math.hypot(v[0], v[1]);
        if (Double.isNaN(d) || d < 1.0) {
            if (backingUp) {
                backingUp = false;
                centerAim.start();
                backupMessage = "lost the goal while backing up";
            }
            return;
        }
        if (!backingUp && d < BACKUP_START_INCHES && !launcher.isBusy() && launcher.queuedShots() == 0) {
            backingUp = true;
            backupStartedAt = now;
        }
        if (!backingUp) {
            return;
        }
        if (d >= BACKUP_TARGET_INCHES || now - backupStartedAt >= BACKUP_MAX_SECONDS) {
            backingUp = false;
            centerAim.start();
            backupMessage = String.format(Locale.US, "backed up to %.1f in%s", d,
                    d >= BACKUP_TARGET_INCHES ? "" : " (time limit)");
            return;
        }
        double power = Range.clip(BACKUP_MIN_POWER + BACKUP_GAIN * (BACKUP_TARGET_INCHES - d), BACKUP_MIN_POWER, BACKUP_MAX_POWER);
        backupAxial = -v[0] / d * power;
        backupLateral = v[1] / d * power;
        backupMessage = String.format(Locale.US, "BACKING UP  %.1f in -> %.0f in  (%s)", d, BACKUP_TARGET_INCHES,
                v[2] > 0 ? "camera" : "odometry");
    }

    private void drive(double axial, double lateral, double yaw, double scale, double aimYaw) {
        double[] powers = {
                axial + lateral + yaw,
                axial - lateral + yaw,
                axial - lateral - yaw,
                axial + lateral - yaw
        };
        normalize(powers);
        powers[0] = powers[0] * scale + aimYaw;
        powers[1] = powers[1] * scale + aimYaw;
        powers[2] = powers[2] * scale - aimYaw;
        powers[3] = powers[3] * scale - aimYaw;
        normalize(powers);

        writeCached(0, leftFront, null, powers[0], false);
        writeCached(1, leftBack, null, powers[1], false);
        writeCached(2, rightFront, null, powers[2], false);
        writeCached(3, rightBack, null, powers[3], false);
    }

    private void writeCached(int slot, DcMotor motor, Servo servo, double value, boolean force) {
        double now = getRuntime();
        if (!force && value == lastWritten[slot] && writtenAt[slot] >= 0 && now - writtenAt[slot] < REWRITE_SECONDS) {
            return;
        }
        if (motor != null) {
            motor.setPower(value);
        } else if (servo != null) {
            servo.setPosition(value);
        }
        lastWritten[slot] = value;
        writtenAt[slot] = now;
    }

    private static void normalize(double[] powers) {
        double max = 0.0;
        for (double power : powers) {
            max = Math.max(max, Math.abs(power));
        }
        if (max > 1.0) {
            for (int i = 0; i < powers.length; i++) {
                powers[i] /= max;
            }
        }
    }

    private void updateShotLog(GoalAim.Solution shotGoal) {
        if (launcher.shotsAttempted() != shotsLogged) {
            shotsLogged = launcher.shotsAttempted();
            Launcher.Shot shot = launcher.lastShot();
            if (shot != null && (shot.detected || launcher.encoderFault())) {
                lastShotDistance = shotGoal != null ? shotGoal.distance : Double.NaN;
                lastShotVelocity = shot.target - shot.burstBoost;
                lastShotNumber = shotsLogged;
            }
        }
        if (gamepad2.backWasPressed()) {
            if (Double.isNaN(lastShotDistance)) {
                shotLogMessage = "NOT saved - no confirmed shot with a distance yet";
            } else if (lastShotNumber == savedShotNumber) {
                shotLogMessage = "already saved this shot";
            } else {
                shotLogMessage = "saved " + ShotLog.record(lastShotDistance, lastShotVelocity);
                savedShotNumber = lastShotNumber;
                String error = ShotLog.lastError();
                if (!error.isEmpty()) {
                    shotLogMessage += "  FILE ERROR " + error;
                }
            }
        }
        if (gamepad2.rightStickButtonWasPressed()) {
            String removed = ShotLog.undo();
            shotLogMessage = removed == null ? "nothing to undo" : "removed " + removed;
            if (removed != null) {
                savedShotNumber = -1;
            }
            String undoError = ShotLog.lastError();
            if (!undoError.isEmpty()) {
                shotLogMessage += "  FILE ERROR " + undoError;
            }
        }
    }

    private void addPoseTelemetry(Pose pose) {
        if (pose == null) {
            telemetry.addData("Localizer", "NOT AVAILABLE - auto aim and auto velocity off  %s", localizerFault);
            return;
        }
        telemetry.addData("Pose", GoalAim.formatPose(pose));
        if (!GoalAim.goalsConfirmed(alliance)) {
            telemetry.addLine("!! " + alliance + " GOAL POINTS NOT CONFIRMED - auto aim off (range velocity still on)");
        } else {
            GoalAim.Solution goal = GoalAim.solveUp(alliance, pose, scanner);
            if (Constants.VISION_AIM_IN_TELEOP) {
                goal = GoalAim.withVision(goal, pose, scanner);
            }
            telemetry.addData("Goal", goal.summary(pose));
        }
        telemetry.addData("Range table", "%.0f in = %.0f ticks, closer %+.1f/in, farther %+.1f/in, tuned %.0f-%.0f in, auto back-up under %.0f in",
                RangeShot.ANCHOR_INCHES, RangeShot.ANCHOR_VELOCITY, RangeShot.TICKS_PER_INCH, RangeShot.FAR_TICKS_PER_INCH,
                RangeShot.MIN_INCHES, RangeShot.MAX_INCHES, BACKUP_START_INCHES);
    }

    private void addTelemetry(Pose pose, ShotZones.Result zone, boolean aiming, boolean aligned,
                              double baseVelocity, double intakePower, double transferPower) {
        telemetry.addData("Range shot", "%s  dist %s  base %.0f  trim %+.0f  ->  %.0f ticks%s",
                rangeMode ? "AUTO" : "FIXED",
                Double.isNaN(rangeDistance) ? "no pose" : String.format("%.1f in%s", rangeDistance,
                        RangeShot.outOfRange(rangeDistance) ? " (outside tuned range)" : ""),
                baseVelocity, velocityTrim, baseVelocity + velocityTrim,
                baseVelocity != rangeVelocity ? "  (locked while shooting)" : "");
        telemetry.addLine(String.format("gp2 dpad UP/DOWN %+.0f/%.0f  RIGHT/LEFT %+.0f/%.0f  RT = trim 0  L-stick = AUTO/FIXED (%.0f)",
                OUTTAKE_SMALL_STEP, -OUTTAKE_SMALL_STEP, OUTTAKE_BIG_STEP, -OUTTAKE_BIG_STEP, RangeShot.ANCHOR_VELOCITY));
        launcher.addTelemetry(telemetry);
        telemetry.addData("Loop", "%.0f ms%s", loopMs, loopMs > 35.0 ? "  !! slow - rapid fire may double feed" : "");
        addPoseTelemetry(pose);
        telemetry.addData("Position", "%s  |  %s", poseSource(), relocMessage);
        telemetry.addData("Camera fusion", CAMERA_FUSION ? fusionMessage : "OFF (RobotTeleOp.CAMERA_FUSION)");
        telemetry.addData("Fire", launcher.queuedShots() > 0 || launcher.isBusy() ? launcher.statusText() : "idle");
        telemetry.addData("Shot mode", singleMode ? "SINGLE - gp1 RT fires 1   (gp2 LT = switch)" : "BURST 3 - gp1 RT fires 3   (gp2 LT = switch)");
        if (overshootNow > 0) {
            telemetry.addData("Start overshoot", "+%.0f %s", overshootNow,
                    overshootPeakAt < 0 ? "climbing" : "coming down");
        }
        telemetry.addData("Auto aim", aiming ? centerAim.describe()
                : String.format("off (hold gp1 RB)   aim offset %+.1f deg", CenterAim.AIM_OFFSET_DEGREES));
        if (!backupMessage.isEmpty()) {
            telemetry.addData("Auto back-up", backupMessage);
        }
        telemetry.addData("Aim calibration", "gp1 Y = robot is centred, save it   gp1 dpad L/R = shots go left/right  %s", aimCalMessage);
        telemetry.addData("Goal (camera)", goalViewText());
        if (Double.isNaN(lastShotDistance)) {
            telemetry.addData("BACK saves", "no shot to save yet");
        } else {
            telemetry.addData("BACK saves", "%.1f in  at %.0f", lastShotDistance, lastShotVelocity);
        }
        telemetry.addData("Shot log", "%d saved  (gp2 BACK = last shot went in, gp2 R-stick = undo)  %s",
                ShotLog.count(), shotLogMessage);
        telemetry.addData("Flower", "position %d / %d  pos %.2f",
                flowerIndex + 1, Constants.FLOWER_POSITIONS.length, flowerIntake.getPosition());
        telemetry.addData("Intake", "%s  power %.2f%s",
                intakeOn ? "ON" : "OFF", intakePower,
                gamepad1.left_bumper ? "  REVERSE held" : "");
        telemetry.addData("Transfer", "latch %s  staging power %.2f",
                transferLatched ? "ON" : "OFF", transferPower);
        telemetry.addData("Slow mode", slowMode ? String.format("ON  %.2f", SLOW_SCALE) : "OFF");
        telemetry.addLine("gp1 RB hold = aim + fire 3   gp1 A = spin + camera finds position   gp1 BACK = re-zero at park pose");
        telemetry.addLine("gp1 RT press = fire (3 or 1)   gp2 LT = switch BURST/SINGLE   gp1 LB hold = intake reverse   gp2 Y launcher   gp2 X hold = open blocker");
        telemetry.addData("Camera", scanner.isAvailable() ? scanner.cameraState() : "NOT AVAILABLE  " + scanner.fault());
    }

    private DcMotor initMotor(String name, boolean left) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(left ? Constants.LEFT_SIDE_DIRECTION : Constants.RIGHT_SIDE_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    private boolean triggerRisingEdge(double triggerValue, boolean latched) {
        return !latched && triggerValue >= TRIGGER_PRESS_THRESHOLD;
    }

    private boolean updateTriggerLatch(double triggerValue, boolean latched) {
        if (triggerValue >= TRIGGER_PRESS_THRESHOLD) {
            return true;
        }
        if (triggerValue <= TRIGGER_RELEASE_THRESHOLD) {
            return false;
        }
        return latched;
    }

    private double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : Range.clip(value, -1.0, 1.0);
    }
}
