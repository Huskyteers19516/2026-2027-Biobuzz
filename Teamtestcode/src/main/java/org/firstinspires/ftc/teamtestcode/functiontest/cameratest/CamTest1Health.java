package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Iterator;
import java.util.Locale;

@TeleOp(name = "Cam Test 1: Health + Detection Rate", group = "Camera Test")
public class CamTest1Health extends CameraTestBase {

    private static final String[] CLUSTERS = {
            GoalScanner.CLUSTER_RED_AUDIENCE, GoalScanner.CLUSTER_RED_SCORING,
            GoalScanner.CLUSTER_BLUE_AUDIENCE, GoalScanner.CLUSTER_BLUE_SCORING};
    private static final int WINDOW = 120;
    private static final double RATE_SECONDS = 2.0;

    private static final class Reading {
        final double time;
        final double distance;
        final double bearing;
        final int tags;
        final double cameraRange;

        Reading(double time, double distance, double bearing, int tags, double cameraRange) {
            this.time = time;
            this.distance = distance;
            this.bearing = bearing;
            this.tags = tags;
            this.cameraRange = cameraRange;
        }
    }

    private final double[] times = new double[WINDOW];
    private final long[] frames = new long[WINDOW];
    private final long[][] seen = new long[CLUSTERS.length][WINDOW];
    private final long[] lastObserved = new long[CLUSTERS.length];
    @SuppressWarnings("unchecked")
    private final ArrayDeque<Reading>[] readings = new ArrayDeque[CLUSTERS.length];
    private int next = 0;
    private int count = 0;
    private CameraTestLog log;
    private double tapeInches = 0.0;
    private final double[] refHeading = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] refBearing = new double[4];
    private final String[] directionNote = {"turn the robot ~10 deg to check", "turn the robot ~10 deg to check",
            "turn the robot ~10 deg to check", "turn the robot ~10 deg to check"};

    @Override
    protected String testName() {
        return "CAM TEST 1: HEALTH + DETECTION RATE";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "Robot on START pose + BACK, do not touch the sticks: Pose drift must stay ~0.",
                "Then point the camera at a goal from 2, 3, 4, 5 ft (tape-measure ROBOT CENTER to GOAL OPENING CENTER).",
                "PASS = Pinpoint READY, >= 15 frames/s, manual exposure, seen >= 90%, jitter <= 1 in. gp1 A = save rows.",
                "No real field? dpad sets a TAPE distance (UP/DOWN +-6, RIGHT/LEFT +-1, 0 = use odometry)."};
    }

    @Override
    protected void testInit() {
        for (int i = 0; i < CLUSTERS.length; i++) {
            readings[i] = new ArrayDeque<>();
        }
        log = new CameraTestLog("cam1-health",
                "time,cluster,seen_pct,frames_per_s,tags_min,tags_max,dist_in,dist_median_in,dist_jitter_in,bearing_deg,bearing_jitter_deg,camera_range_in,map_dist_in,ratio,pose_x,pose_y,pose_h,lens,camera");
    }

    @Override
    protected void testLoop() {
        driveFromSticks(0.4, 0.0);
        if (gamepad1.dpadUpWasPressed()) tapeInches += 6.0;
        if (gamepad1.dpadDownWasPressed()) tapeInches -= 6.0;
        if (gamepad1.dpadRightWasPressed()) tapeInches += 1.0;
        if (gamepad1.dpadLeftWasPressed()) tapeInches -= 1.0;
        tapeInches = Math.max(0.0, Math.min(144.0, tapeInches));
        double now = getRuntime();
        times[next] = now;
        frames[next] = scanner.frameCount();
        for (int i = 0; i < CLUSTERS.length; i++) {
            seen[i][next] = scanner.clusterFrames(CLUSTERS[i]);
        }
        next = (next + 1) % WINDOW;
        count = Math.min(count + 1, WINDOW);

        int oldest = oldestWithin(now);
        int newest = (next - 1 + WINDOW) % WINDOW;
        double span = times[newest] - times[oldest];
        long dFrames = frames[newest] - frames[oldest];
        double fps = span > 0 ? dFrames / span : 0.0;

        String state = scanner.cameraState();
        telemetry.addLine();
        telemetry.addData("Streaming", state.startsWith("STREAMING") ? "OK" : "!! NO - wait or check the USB cable");
        telemetry.addData("Frames processed", "%.1f /s   %s", fps, fps >= 15 ? "OK" : fps >= 8 ? "SLOW" : "!! TOO SLOW");
        telemetry.addData("Exposure", "%s   %s", scanner.controlNote(),
                scanner.controlNote().startsWith("manual exposure") ? "OK" : "!! not manual");
        telemetry.addData("Lens", scanner.lensNote());
        telemetry.addLine("dist = robot CENTER to goal OPENING center (about 5.6 in behind + 7.2 in above the tag strip)");
        telemetry.addData("Compare to", tapeInches > 0 ? String.format(Locale.US, "TAPE %.0f in (dpad)", tapeInches)
                : "odometry + FieldPoints (only valid on a real field, robot zeroed on START)");

        boolean save = gamepad1.aWasPressed();
        for (int i = 0; i < CLUSTERS.length; i++) {
            GoalScanner.Sighting s = scanner.latest(CLUSTERS[i]);
            ArrayDeque<Reading> list = readings[i];
            if (s != null && s.observedNanoTime != lastObserved[i]) {
                lastObserved[i] = s.observedNanoTime;
                list.addLast(new Reading(now, s.robotDistance, s.robotBearing, s.percentClusterFound, s.range));
            }
            while (!list.isEmpty() && now - list.peekFirst().time > RATE_SECONDS) {
                list.removeFirst();
            }
            if (s == null || s.ageMs() > 1000 || list.isEmpty()) {
                telemetry.addData(CLUSTERS[i], "not in view");
                continue;
            }
            long dSeen = seen[i][newest] - seen[i][oldest];
            double pct = dFrames > 0 ? 100.0 * Math.min(dSeen, dFrames) / dFrames : 0.0;
            double[] d = new double[list.size()];
            double[] b = new double[list.size()];
            int tagsMin = 100;
            int tagsMax = 0;
            int k = 0;
            for (Iterator<Reading> it = list.iterator(); it.hasNext(); k++) {
                Reading r = it.next();
                d[k] = r.distance;
                b[k] = r.bearing;
                tagsMin = Math.min(tagsMin, r.tags);
                tagsMax = Math.max(tagsMax, r.tags);
            }
            double medianD = median(d);
            double jitterD = std(d);
            double jitterB = std(b);
            double mapD = Double.NaN;
            if (tapeInches > 0) {
                mapD = tapeInches;
            } else if (pose != null) {
                GoalScanner.Alliance owner = CLUSTERS[i].startsWith("RED") ? GoalScanner.Alliance.RED : GoalScanner.Alliance.BLUE;
                Pose goal = GoalAim.solveNamed(owner, pose, CLUSTERS[i]).goal;
                mapD = mapDistance(goal);
            }
            double ratio = medianD / mapD;

            telemetry.addData(CLUSTERS[i], "seen %3.0f%%  tags %d-%d%%  %s",
                    pct, tagsMin, tagsMax, pct >= 90 ? "OK" : pct >= 60 ? "WEAK" : "!! BAD");
            telemetry.addData("  distance", "now %.1f  median %.1f  jumps +-%.1f in %s   (camera raw %.1f)",
                    s.robotDistance, medianD, jitterD, jitterD <= 1.0 ? "OK" : jitterD <= 3.0 ? "NOISY" : "!! JUMPING", s.range);
            telemetry.addData("  bearing", "%+.1f deg  jumps +-%.1f deg %s", s.robotBearing, jitterB, jitterB <= 0.5 ? "OK" : "NOISY");
            if (pose != null && s.ageMs() < 200 && s.isSteady()) {
                if (Double.isNaN(refHeading[i])) {
                    refHeading[i] = pose.heading();
                    refBearing[i] = s.robotBearing;
                } else {
                    double turned = Math.toDegrees(GoalAim.normalizeRadians(pose.heading() - refHeading[i]));
                    if (Math.abs(turned) >= 8.0) {
                        double follow = (s.robotBearing - refBearing[i]) / -turned;
                        directionNote[i] = String.format(Locale.US, "robot turned %+.0f, goal moved %+.0f -> %s", turned,
                                s.robotBearing - refBearing[i],
                                follow > 0.8 && follow < 1.2 ? "OK"
                                        : follow < 0 ? "!! REVERSED - camera upside down / mirrored?" : "!! WRONG SIZE - check lens");
                        refHeading[i] = pose.heading();
                        refBearing[i] = s.robotBearing;
                    }
                }
            } else if (s.ageMs() > 500) {
                refHeading[i] = Double.NaN;
            }
            telemetry.addData("  direction", directionNote[i]);
            if (!Double.isNaN(mapD)) {
                telemetry.addData(tapeInches > 0 ? "  tape says" : "  odometry expects", "%.1f in  -> camera/true = %.2f %s", mapD, ratio,
                        Math.abs(ratio - 1.0) <= 0.05 ? "OK" : Math.abs(ratio - 1.0) <= 0.15 ? "CHECK" : "!! SCALE WRONG");
            }
            double[] lens = scanner.lensInUse();
            if (!Double.isNaN(mapD) && lens != null && Math.abs(ratio - 1.0) > 0.1 && jitterD <= 3.0) {
                telemetry.addData("  if robot really is on its pose", "set GoalScanner LENS_FX = LENS_FY = %.0f  LENS_CX = %.0f  LENS_CY = %.0f, re-INIT%s",
                        lens[0] / ratio, lens[2], lens[3], scanner.lensCalibrated() ? "  (lens was calibrated - check the goal points first)" : "");
            }
            if (tagsMax - tagsMin >= 25 && jitterD > 1.0) {
                telemetry.addLine("  !! tag count keeps changing -> pose jumps. Get closer, more light, or Cam Test 2");
            }
            if (save) {
                log.row(now, CLUSTERS[i], pct, fps, (double) tagsMin, (double) tagsMax, s.robotDistance, medianD, jitterD,
                        s.robotBearing, jitterB, s.range, mapD, ratio,
                        pose == null ? Double.NaN : pose.x(), pose == null ? Double.NaN : pose.y(),
                        pose == null ? Double.NaN : Math.toDegrees(pose.heading()), scanner.lensNote(), state);
            }
        }
        telemetry.addData("Log", log.status());
    }

    private int oldestWithin(double now) {
        int oldest = (next - 1 + WINDOW) % WINDOW;
        for (int k = 1; k < count; k++) {
            int i = (next - 1 - k + WINDOW) % WINDOW;
            if (now - times[i] > RATE_SECONDS) {
                break;
            }
            oldest = i;
        }
        return oldest;
    }

    private static double median(double[] v) {
        double[] s = v.clone();
        Arrays.sort(s);
        int n = s.length;
        return n % 2 == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    }

    private static double std(double[] v) {
        if (v.length < 2) {
            return 0.0;
        }
        double mean = 0.0;
        for (double x : v) {
            mean += x;
        }
        mean /= v.length;
        double sq = 0.0;
        for (double x : v) {
            sq += (x - mean) * (x - mean);
        }
        return Math.sqrt(sq / (v.length - 1));
    }
}
