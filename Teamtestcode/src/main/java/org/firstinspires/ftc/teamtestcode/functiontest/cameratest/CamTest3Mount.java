package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;

import java.util.Locale;

@TeleOp(name = "Cam Test 3: Mount Calibration", group = "Camera Test")
public class CamTest3Mount extends CameraTestBase {

    private static final int MIN_FRAMES = 5;
    private static final double MAX_SANE_YAW_CHANGE = 10.0;
    private static final double MAX_SANE_LEFT_CHANGE = 4.0;
    private static final String[] ALL = {
            GoalScanner.CLUSTER_RED_AUDIENCE, GoalScanner.CLUSTER_RED_SCORING,
            GoalScanner.CLUSTER_BLUE_AUDIENCE, GoalScanner.CLUSTER_BLUE_SCORING};

    private final MountFit fit = new MountFit();
    private CameraTestLog log;
    private String note = "";
    private boolean tapeMode = true;
    private double tapeInches = 48.0;

    @Override
    protected String testName() {
        return "CAM TEST 3: MOUNT CALIBRATION";
    }

    @Override
    protected String[] instructions() {
        if (tapeMode) {
            return new String[]{
                    "TAPE MODE (gp1 X = switch to MAP). Motors are off - push the robot by hand.",
                    "Aim the robot STRAIGHT at the goal: robot centerline through the goal OPENING centre.",
                    "Tape-measure robot CENTRE -> goal OPENING centre (flat on the floor). dpad UP/DOWN +-6, RIGHT/LEFT +-1.",
                    "Do 2, 3, 4, 5 ft TWICE (re-aim each time): set the distance, hold still, press A. gp1 Y = clear."};
        }
        return new String[]{
                "MAP MODE (gp1 X = switch to TAPE). Only works on a REAL field with goals where FieldPoints says.",
                "Robot on the START pose, BACK = re-zero, then PUSH it by hand to 5+ spots, press A at each.",
                "gp1 Y = clear samples."};
    }

    @Override
    protected boolean usesDrive() {
        return false;
    }

    @Override
    protected void testInit() {
        log = new CameraTestLog("cam3-mount",
                "time,mode,cluster,robot_x,robot_y,robot_h_deg,true_dist,true_bearing,cam_dist,cam_bearing,bearing_err,dist_err_pct,frames,mount_fwd,mount_left,mount_tilt,mount_yaw");
    }

    @Override
    protected void testLoop() {
        if (gamepad1.xWasPressed()) {
            tapeMode = !tapeMode;
            fit.clear();
            note = "switched to " + (tapeMode ? "TAPE" : "MAP") + " mode, samples cleared";
        }
        if (gamepad1.yWasPressed()) {
            fit.clear();
            note = "cleared";
        }
        if (tapeMode) {
            if (gamepad1.dpadUpWasPressed()) tapeInches += 6.0;
            if (gamepad1.dpadDownWasPressed()) tapeInches -= 6.0;
            if (gamepad1.dpadRightWasPressed()) tapeInches += 1.0;
            if (gamepad1.dpadLeftWasPressed()) tapeInches -= 1.0;
            tapeInches = Range.clip(tapeInches, 12.0, 144.0);
        }

        String bestCluster = null;
        double[] bestMedian = null;
        double bestTrueD = Double.NaN;
        double bestTrueB = Double.NaN;
        String[] clusters = tapeMode ? ALL : new String[]{alliance.firstCluster, alliance.secondCluster};
        if (!tapeMode && pose == null) {
            telemetry.addLine("!! MAP mode needs the Pinpoint localizer - use TAPE mode (gp1 X)");
            return;
        }
        if (tapeMode) {
            telemetry.addData("Tape distance", "%.0f in  (robot centre -> goal opening centre)", tapeInches);
        }
        for (String cluster : clusters) {
            double[] m = scanner.robotFrameMedian(cluster);
            double trueD;
            double trueB;
            if (tapeMode) {
                trueD = tapeInches;
                trueB = 0.0;
            } else {
                Pose goal = GoalAim.solveNamed(alliance, pose, cluster).goal;
                trueD = mapDistance(goal);
                trueB = mapBearingDegrees(goal);
            }
            if (m == null) {
                if (!tapeMode) {
                    telemetry.addData(cluster, "not seen   map: dist %.1f in  bearing %+.1f deg", trueD, trueB);
                }
                continue;
            }
            double bErr = m[1] - trueB;
            double dErr = 100.0 * (m[0] - trueD) / Math.max(1.0, trueD);
            telemetry.addData(cluster, "camera %.1f in %+.1f deg | %s %.1f in %+.1f deg | off %+.1f deg %+.0f%%  %s",
                    m[0], m[1], tapeMode ? "tape" : "map", trueD, trueB, bErr, dErr,
                    Math.abs(bErr) <= 1.5 && Math.abs(dErr) <= 5 ? "OK" : "OFF");
            if (bestMedian == null || m[0] < bestMedian[0]) {
                bestMedian = m;
                bestCluster = cluster;
                bestTrueD = trueD;
                bestTrueB = trueB;
            }
        }

        if (gamepad1.aWasPressed()) {
            if (bestMedian == null) {
                note = "!! no steady goal in view - not saved";
            } else if (turnRateDegPerSec > 5.0) {
                note = "!! robot still moving - hold still and press A again";
            } else if (bestMedian[2] < MIN_FRAMES) {
                note = "!! need " + MIN_FRAMES + "+ steady frames - hold still and press A again";
            } else {
                fit.add(new MountFit.Sample(bestTrueD, bestTrueB, bestMedian[0], bestMedian[1]));
                log.row(getRuntime(), tapeMode ? "tape" : "map", bestCluster,
                        pose == null ? Double.NaN : pose.x(), pose == null ? Double.NaN : pose.y(),
                        pose == null ? Double.NaN : Math.toDegrees(pose.heading()),
                        bestTrueD, bestTrueB, bestMedian[0], bestMedian[1], bestMedian[1] - bestTrueB,
                        100.0 * (bestMedian[0] - bestTrueD) / bestTrueD, bestMedian[2],
                        GoalScanner.CAMERA_FORWARD_INCHES, GoalScanner.CAMERA_LEFT_INCHES,
                        GoalScanner.CAMERA_TILT_UP_DEGREES, GoalScanner.CAMERA_YAW_LEFT_DEGREES);
                note = String.format(Locale.US, "saved sample %d at %.0f in (%.0f frames)", fit.size(), bestTrueD, bestMedian[2]);
            }
        }

        telemetry.addLine();
        telemetry.addData("Samples", "%d   %s", fit.size(), note);
        MountFit.Result r = fit.fit(GoalScanner.CAMERA_YAW_LEFT_DEGREES, GoalScanner.CAMERA_LEFT_INCHES,
                GoalScanner.CAMERA_FORWARD_INCHES, !tapeMode);
        if (r == null) {
            telemetry.addData("Log", log.status());
            return;
        }
        telemetry.addData("Average", "bearing off %+.2f deg   distance reads %+.1f%%   ->  %s",
                r.meanBearingError, 100.0 * (r.distanceRatio - 1.0), r.passes() ? "PASS" : "FIX NEEDED");
        double spread = fit.bearingErrorSpread();
        if (tapeMode && fit.size() >= 2) {
            telemetry.addData("Aim consistency", "+-%.1f deg between samples  %s", spread,
                    spread <= 1.0 ? "OK" : "!! re-aim more carefully (use a straight edge / tape line on the floor)");
        }
        if (tapeMode && fit.size() < 6) {
            telemetry.addLine("TAPE mode fits the yaw only (keep CAMERA_LEFT_INCHES = your ruler value). Take 6+ samples, re-aim each time.");
        }
        double yawChange = r.suggestedYawLeftDegrees - GoalScanner.CAMERA_YAW_LEFT_DEGREES;
        double leftChange = r.suggestedLeftInches - GoalScanner.CAMERA_LEFT_INCHES;
        boolean insane = Math.abs(yawChange) > MAX_SANE_YAW_CHANGE || (r.sideOffsetFitted && Math.abs(leftChange) > MAX_SANE_LEFT_CHANGE);
        if (insane) {
            telemetry.addLine(String.format(Locale.US,
                    "!! IMPOSSIBLE fix (yaw %+.0f deg, left %+.0f in) - a real camera mount is never that far off.", yawChange, leftChange));
            telemetry.addLine(tapeMode
                    ? "!! Robot was not aimed straight at the goal centre, or the tape distance was wrong. Y = clear, redo."
                    : "!! The robot pose or the goal is NOT where FieldPoints says. Use TAPE mode (gp1 X).");
        } else if (!r.passes()) {
            telemetry.addData("Suggest", "CAMERA_YAW_LEFT_DEGREES = %.1f", r.suggestedYawLeftDegrees);
            if (r.sideOffsetFitted) {
                telemetry.addData("Suggest", "CAMERA_LEFT_INCHES = %.1f   (fit error %.2f deg)", r.suggestedLeftInches, r.rmsAfterFit);
            } else {
                telemetry.addLine("Need 3+ samples at distances 12+ in apart to also fit CAMERA_LEFT_INCHES");
            }
        }
        if (Math.abs(r.distanceRatio - 1.0) > 0.05) {
            double[] lens = scanner.lensInUse();
            if (lens != null && tapeMode) {
                telemetry.addData("Distance fix", "LENS_FX = LENS_FY = %.0f  LENS_CX = %.0f  LENS_CY = %.0f  (GoalScanner, re-INIT)",
                        lens[0] / r.distanceRatio, lens[2], lens[3]);
            } else {
                telemetry.addLine("Distance off by a steady % -> lens calibration (see Cam Test 1 Lens line) or CAMERA_TILT_UP_DEGREES");
            }
        }
        if (!insane) {
            telemetry.addLine("Try new values in Panels (GoalScanner), re-run until PASS, then copy them into GoalScanner.java");
        }
        telemetry.addData("Log", log.status());
    }
}
