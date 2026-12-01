package org.firstinspires.ftc.teamcode.opmode.cameratest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmode.GoalAim;
import org.firstinspires.ftc.teamcode.opmode.GoalScanner;

@TeleOp(name = "Cam Test 3: Mount Calibration", group = "Camera Test")
public class CamTest3Mount extends CameraTestBase {

    private static final int MIN_FRAMES = 5;

    private final MountFit fit = new MountFit();
    private CameraTestLog log;
    private String note = "";

    @Override
    protected String testName() {
        return "CAM TEST 3: MOUNT CALIBRATION";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "Robot on the START pose, BACK = re-zero. Then PUSH it by hand (motors are off).",
                "At 5+ spots 2-6 ft from a goal, both near and far, hold still and press gp1 A.",
                "gp1 Y = clear samples. PASS = bearing off <= 1.5 deg and distance off <= 5%."};
    }

    @Override
    protected boolean usesDrive() {
        return false;
    }

    @Override
    protected void testInit() {
        log = new CameraTestLog("cam3-mount",
                "time,cluster,robot_x,robot_y,robot_h_deg,map_dist,map_bearing,cam_dist,cam_bearing,bearing_err,dist_err_pct,tags_pct,mount_fwd,mount_left,mount_tilt,mount_yaw");
    }

    @Override
    protected void testLoop() {
        if (pose == null) {
            telemetry.addLine("!! needs the Pinpoint localizer");
            return;
        }
        if (gamepad1.yWasPressed()) {
            fit.clear();
            note = "cleared";
        }
        GoalScanner.Sighting best = null;
        Pose bestGoal = null;
        for (String cluster : new String[]{alliance.firstCluster, alliance.secondCluster}) {
            Pose goal = GoalAim.solveNamed(alliance, pose, cluster).goal;
            GoalScanner.Sighting s = scanner.latest(cluster);
            double mapB = mapBearingDegrees(goal);
            double mapD = mapDistance(goal);
            if (s == null || !s.isFresh()) {
                telemetry.addData(cluster, "not seen   map: dist %.1f in  bearing %+.1f deg", mapD, mapB);
                continue;
            }
            double bErr = s.robotBearing - mapB;
            double dErr = 100.0 * (s.robotDistance - mapD) / Math.max(1.0, mapD);
            telemetry.addData(cluster, "camera %.1f in %+.1f deg | map %.1f in %+.1f deg | off %+.1f deg %+.0f%%  %s",
                    s.robotDistance, s.robotBearing, mapD, mapB, bErr, dErr,
                    Math.abs(bErr) <= 1.5 && Math.abs(dErr) <= 5 ? "OK" : "OFF");
            if (s.isStrongEnough() && s.isSteady() && (best == null || s.robotDistance < best.robotDistance)) {
                best = s;
                bestGoal = goal;
            }
        }

        if (gamepad1.aWasPressed()) {
            if (best == null) {
                note = "!! no steady goal in view - not saved";
            } else if (turnRateDegPerSec > 5.0) {
                note = "!! robot still moving - hold still and press A again";
            } else {
                GoalScanner.Estimate e = scanner.estimate(best.shortName);
                if (e == null || e.samples < MIN_FRAMES) {
                    note = "!! need " + MIN_FRAMES + "+ steady frames - hold still and press A again";
                } else {
                    double mapB = mapBearingDegrees(bestGoal);
                    double mapD = mapDistance(bestGoal);
                    Pose camGoal = new Pose(e.x, e.y, 0.0);
                    double camB = mapBearingDegrees(camGoal);
                    double camD = mapDistance(camGoal);
                    fit.add(new MountFit.Sample(mapD, mapB, camD, camB));
                    log.row(getRuntime(), best.shortName, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                            mapD, mapB, camD, camB, camB - mapB,
                            100.0 * (camD - mapD) / mapD, (double) best.percentClusterFound,
                            GoalScanner.CAMERA_FORWARD_INCHES, GoalScanner.CAMERA_LEFT_INCHES,
                            GoalScanner.CAMERA_TILT_UP_DEGREES, GoalScanner.CAMERA_YAW_LEFT_DEGREES);
                    note = String.format("saved sample %d at %.0f in (%d frames)", fit.size(), mapD, e.samples);
                }
            }
        }

        telemetry.addLine();
        telemetry.addData("Samples", "%d   %s", fit.size(), note);
        MountFit.Result r = fit.fit(GoalScanner.CAMERA_YAW_LEFT_DEGREES, GoalScanner.CAMERA_LEFT_INCHES, GoalScanner.CAMERA_FORWARD_INCHES);
        if (r != null) {
            telemetry.addData("Average", "bearing off %+.2f deg   distance reads %+.1f%%   ->  %s",
                    r.meanBearingError, 100.0 * (r.distanceRatio - 1.0), r.passes() ? "PASS" : "FIX NEEDED");
            telemetry.addData("Suggest", "CAMERA_YAW_LEFT_DEGREES = %.1f", r.suggestedYawLeftDegrees);
            if (r.sideOffsetFitted) {
                telemetry.addData("Suggest", "CAMERA_LEFT_INCHES = %.1f   (fit error %.2f deg)",
                        r.suggestedLeftInches, r.rmsAfterFit);
            } else {
                telemetry.addLine("Need 3+ samples at distances 12+ in apart to also fit CAMERA_LEFT_INCHES");
            }
            if (Math.abs(r.distanceRatio - 1.0) > 0.05) {
                telemetry.addLine("Distance off by a steady % -> re-check CAMERA_TILT_UP_DEGREES or lens calibration");
            }
            telemetry.addLine("Try the new values in Panels (GoalScanner), re-run, then copy them into GoalScanner.java");
        }
        telemetry.addData("Log", log.status());
    }
}
