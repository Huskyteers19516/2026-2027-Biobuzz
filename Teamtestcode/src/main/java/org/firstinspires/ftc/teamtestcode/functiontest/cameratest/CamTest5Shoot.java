package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamtestcode.other.robot.launcher.Launcher;
import org.firstinspires.ftc.teamtestcode.other.robot.launcher.ShotZones;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

import java.util.ArrayDeque;
import java.util.Locale;

@TeleOp(name = "Cam Test 5: Vision Shoot + Score Log", group = "Camera Test")
public class CamTest5Shoot extends CameraTestBase {

    private static final class Snapshot {
        String mode;
        boolean vision;
        double aimErrorDeg;
        double cameraResidualDeg;
        double cameraDistance;
        double mapDistance;
        double targetVelocity;
        double x;
        double y;
        double headingDeg;
        Launcher.Shot shot;
    }

    private Launcher launcher;
    private DcMotor intake;
    private CameraTestLog log;
    private boolean cameraMode = true;
    private boolean intakeOn = false;
    private boolean ltLatched = false;
    private double lockedVelocity = Double.NaN;
    private boolean firedThisPress = false;
    private double alignedSince = -1.0;
    private double aimStartedAt = -1.0;
    private double aimErrorDeg = Double.NaN;
    private String fireReason = "";
    private static final double AIM_GIVE_UP_SECONDS = 1.5;
    private static final double AIM_GIVE_UP_DEGREES = 4.0;
    private boolean wasFeeding = false;
    private int lastAttempts = 0;
    private Snapshot feeding = null;
    private final ArrayDeque<Snapshot> pending = new ArrayDeque<>();
    private final int[] cameraTally = new int[2];
    private final int[] odoTally = new int[2];
    private String lastMark = "none yet";

    @Override
    protected String testName() {
        return "CAM TEST 5: VISION SHOOT + SCORE LOG";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "gp1: sticks drive, LT intake on/off, LB reverse, Y = switch CAMERA / ODOMETRY aim",
                "gp1 HOLD RB = aim then fire 1 ball when aligned.  gp1 HOLD RT = fire like Robot TeleOp (no aim)  gp1 HOLD X = blocker open",
                "gp2 marks each shot: A IN  B miss LEFT  X miss RIGHT  Y SHORT  dpad UP LONG  dpad DOWN skip"};
    }

    @Override
    protected void testInit() {
        launcher = new Launcher(hardwareMap);
        launcher.setQueueExpireSeconds(Launcher.TELEOP_QUEUE_EXPIRE_SECONDS);
        launcher.setReadyTimeoutSeconds(Launcher.TELEOP_READY_TIMEOUT_SECONDS);
        intake = hardwareMap.get(DcMotor.class, Constants.INTAKE);
        intake.setDirection(Constants.INTAKE_DIRECTION);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        log = new CameraTestLog("cam5-shoot",
                "time,shot,mode,vision_used,result,aim_err_deg,camera_residual_deg,cam_dist,map_dist,target_vel,pre_vel,counter_pre,counter_target,dip,detected,forced,x,y,h_deg");
    }

    @Override
    protected void testLoop() {
        if (gamepad1.yWasPressed()) {
            cameraMode = !cameraMode;
        }
        boolean ltNow = gamepad1.left_trigger > 0.5;
        if (ltNow && !ltLatched) {
            intakeOn = !intakeOn;
        }
        ltLatched = ltNow;
        boolean rtNow = gamepad1.right_trigger > 0.5;
        boolean manualOpen = gamepad1.x;
        boolean reversing = gamepad1.left_bumper;
        boolean aiming = gamepad1.right_bumper && pose != null;

        GoalAim.Solution odo = pose == null ? null : GoalAim.solveUp(alliance, pose, scanner);
        GoalAim.Solution aim = odo == null ? null : cameraMode ? GoalAim.withVision(odo, pose, scanner) : odo;
        double velocity = odo == null ? Launcher.DEFAULT_TARGET_VELOCITY : ShotZones.lookup(odo.distance).velocity;
        boolean shotPending = rtNow || launcher.queuedShots() > 0 || launcher.isBusy() || (aiming && firedThisPress);
        if (Double.isNaN(lockedVelocity) || !shotPending) {
            lockedVelocity = velocity;
        }
        launcher.setTargetVelocity(lockedVelocity);
        launcher.spinUp();

        double yaw = 0.0;
        boolean aligned = false;
        if (aiming) {
            if (aimStartedAt < 0) {
                aimStartedAt = getRuntime();
            }
            double err = aim.headingError(pose);
            aimErrorDeg = Math.toDegrees(err);
            yaw = aimYaw(err);
            if (Math.abs(Math.toDegrees(err)) <= Constants.AIM_TOLERANCE_DEGREES) {
                if (alignedSince < 0) {
                    alignedSince = getRuntime();
                }
                aligned = getRuntime() - alignedSince >= Constants.AIM_SETTLE_SECONDS;
            } else {
                alignedSince = -1.0;
            }
            drive(0.0, 0.0, yaw);
        } else {
            alignedSince = -1.0;
            aimStartedAt = -1.0;
            aimErrorDeg = Double.NaN;
            firedThisPress = false;
            driveFromSticks(0.6, 0.0);
        }
        boolean aimGaveUp = aiming && !aligned && aimStartedAt >= 0
                && getRuntime() - aimStartedAt >= AIM_GIVE_UP_SECONDS && Math.abs(aimErrorDeg) <= AIM_GIVE_UP_DEGREES;

        if (reversing) {
            launcher.cancelShots();
        } else if (aiming && (aligned || aimGaveUp) && !firedThisPress && launcher.queuedShots() == 0 && !launcher.isBusy()) {
            launcher.requestShots(1);
            firedThisPress = true;
            fireReason = aligned ? "aligned" : String.format(Locale.US, "aim timeout at %+.1f deg", aimErrorDeg);
        }
        if (rtNow && !reversing) {
            fireReason = "RT hold (no aim)";
        }
        launcher.setFireAllowed(true);
        launcher.setFiring(rtNow && !reversing);
        launcher.setManualBlockerOpen(manualOpen && !reversing);

        double intakePower = reversing ? -1.0 : intakeOn ? 0.8 : 0.0;
        if (!reversing && (launcher.isFeeding() || manualOpen)) {
            intakePower = Constants.INTAKE_POWER;
        }
        intake.setPower(intakePower);
        launcher.setStagingTransferPower(reversing ? -Constants.TRANSFER_POWER
                : intakeOn || manualOpen ? Constants.TRANSFER_POWER : 0.0);
        launcher.update();

        if (launcher.isFeeding() && !wasFeeding) {
            feeding = snapshot(aiming && cameraMode ? "camera" : aiming ? "odometry" : "no-aim", aim, odo);
        }
        wasFeeding = launcher.isFeeding();
        if (launcher.shotsAttempted() > lastAttempts) {
            lastAttempts = launcher.shotsAttempted();
            Snapshot s = feeding != null ? feeding : snapshot("no-aim", aim, odo);
            s.shot = launcher.lastShot();
            pending.addLast(s);
            feeding = null;
        }
        markResults();

        telemetry.addLine();
        telemetry.addData("Aim mode", "%s  (gp1 Y switches)", cameraMode ? "CAMERA" : "ODOMETRY");
        if (aim != null) {
            telemetry.addData("Goal", aim.summary(pose));
        }
        telemetry.addData("State", aiming ? (firedThisPress ? "shot requested (" + fireReason + ") - release RB"
                : aligned ? "ALIGNED" : String.format(Locale.US, "turning  error %+.1f deg (fires anyway after %.1f s within %.0f deg)",
                aimErrorDeg, AIM_GIVE_UP_SECONDS, AIM_GIVE_UP_DEGREES)) : "driving");
        telemetry.addData("Waiting for gp2 mark", "%d shot(s)%s", pending.size(),
                pending.isEmpty() ? "" : String.format(Locale.US, "  oldest #%d (%s)", pending.peekFirst().shot == null ? 0 : pending.peekFirst().shot.number, pending.peekFirst().mode));
        telemetry.addData("Last mark", lastMark);
        telemetry.addData("CAMERA aim", tally(cameraTally));
        telemetry.addData("ODOMETRY aim", tally(odoTally));
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Launcher waiting on", "%s   target %.0f  measured %.0f  blocker %s",
                launcher.waitingOn(), launcher.targetVelocity(), launcher.measuredVelocity(),
                launcher.isFeeding() || manualOpen ? "OPEN" : "closed");
        launcher.addTelemetry(telemetry);
        telemetry.addData("Log", log.status());
    }

    @Override
    protected void testStop() {
        intake.setPower(0.0);
        launcher.shutdown();
    }

    private Snapshot snapshot(String mode, GoalAim.Solution aim, GoalAim.Solution odo) {
        Snapshot s = new Snapshot();
        s.mode = mode;
        s.vision = aim != null && aim.fromVision;
        s.aimErrorDeg = aim == null ? Double.NaN : Math.toDegrees(aim.headingError(pose));
        GoalScanner.Sighting sight = odo == null ? null : scanner.latest(odo.goalName);
        boolean fresh = sight != null && sight.isFresh();
        s.cameraResidualDeg = fresh ? sight.robotBearing + Constants.SHOOTER_HEADING_OFFSET_DEGREES : Double.NaN;
        s.cameraDistance = fresh ? sight.robotDistance : Double.NaN;
        s.mapDistance = odo == null ? Double.NaN : odo.distance;
        s.targetVelocity = launcher.targetVelocity();
        s.x = pose == null ? Double.NaN : pose.x();
        s.y = pose == null ? Double.NaN : pose.y();
        s.headingDeg = pose == null ? Double.NaN : Math.toDegrees(pose.heading());
        return s;
    }

    private void markResults() {
        String result = null;
        if (gamepad2.aWasPressed()) result = "IN";
        if (gamepad2.bWasPressed()) result = "MISS_LEFT";
        if (gamepad2.xWasPressed()) result = "MISS_RIGHT";
        if (gamepad2.yWasPressed()) result = "SHORT";
        if (gamepad2.dpadUpWasPressed()) result = "LONG";
        if (gamepad2.dpadDownWasPressed()) result = "SKIP";
        if (result == null || pending.isEmpty()) {
            return;
        }
        Snapshot s = pending.pollFirst();
        Launcher.Shot shot = s.shot;
        if (!result.equals("SKIP")) {
            int[] tally = s.mode.equals("camera") ? cameraTally : s.mode.equals("odometry") ? odoTally : null;
            if (tally != null) {
                tally[0]++;
                if (result.equals("IN")) {
                    tally[1]++;
                }
            }
            log.row(getRuntime(), shot == null ? 0.0 : (double) shot.number, s.mode, s.vision, result, s.aimErrorDeg,
                    s.cameraResidualDeg, s.cameraDistance, s.mapDistance, s.targetVelocity,
                    shot == null ? Double.NaN : shot.preVelocity, shot == null ? Double.NaN : shot.preCounterVelocity,
                    shot == null ? Double.NaN : shot.counterTarget, shot == null ? Double.NaN : shot.dip(),
                    shot != null && shot.detected, shot != null && shot.forced, s.x, s.y, s.headingDeg);
        }
        lastMark = String.format(Locale.US, "#%d %s -> %s", shot == null ? 0 : shot.number, s.mode, result);
    }

    private static String tally(int[] t) {
        return t[0] == 0 ? "no marked shots" : String.format(Locale.US, "%d / %d in  (%.0f%%)", t[1], t[0], 100.0 * t[1] / t[0]);
    }
}
