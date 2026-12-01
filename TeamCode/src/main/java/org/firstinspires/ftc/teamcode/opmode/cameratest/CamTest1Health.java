package org.firstinspires.ftc.teamcode.opmode.cameratest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmode.GoalScanner;

@TeleOp(name = "Cam Test 1: Health + Detection Rate", group = "Camera Test")
public class CamTest1Health extends CameraTestBase {

    private static final String[] CLUSTERS = {
            GoalScanner.CLUSTER_RED_AUDIENCE, GoalScanner.CLUSTER_RED_SCORING,
            GoalScanner.CLUSTER_BLUE_AUDIENCE, GoalScanner.CLUSTER_BLUE_SCORING};
    private static final int WINDOW = 120;
    private static final double RATE_SECONDS = 2.0;

    private final double[] times = new double[WINDOW];
    private final long[] frames = new long[WINDOW];
    private final long[][] seen = new long[CLUSTERS.length][WINDOW];
    private int next = 0;
    private int count = 0;
    private CameraTestLog log;

    @Override
    protected String testName() {
        return "CAM TEST 1: HEALTH + DETECTION RATE";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "Point the camera at a goal from 2 ft, 3 ft, 4 ft, 5 ft. Drive slowly with gp1 sticks.",
                "PASS = STREAMING, >= 15 frames/s, manual exposure, goal seen >= 90% at every distance.",
                "gp1 A = save a row for every goal in view."};
    }

    @Override
    protected void testInit() {
        log = new CameraTestLog("cam1-health", "time,cluster,seen_pct,frames_per_s,tags_pct,distance_in,bearing_deg,steady,camera");
    }

    @Override
    protected void testLoop() {
        driveFromSticks(0.4, 0.0);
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
        telemetry.addData("Streaming", verdict(state.startsWith("STREAMING")));
        telemetry.addData("Frames processed", "%.1f /s   %s", fps, fps >= 15 ? "OK" : fps >= 8 ? "SLOW" : "!! TOO SLOW");
        telemetry.addData("Exposure", "%s   %s", scanner.controlNote(),
                scanner.controlNote().startsWith("manual exposure") ? "OK" : "!! not manual");

        boolean save = gamepad1.aWasPressed();
        for (int i = 0; i < CLUSTERS.length; i++) {
            long dSeen = seen[i][newest] - seen[i][oldest];
            double pct = dFrames > 0 ? 100.0 * Math.min(dSeen, dFrames) / dFrames : 0.0;
            GoalScanner.Sighting s = scanner.latest(CLUSTERS[i]);
            if (s == null || s.ageMs() > 1000) {
                telemetry.addData(CLUSTERS[i], "not in view");
                continue;
            }
            telemetry.addData(CLUSTERS[i], "seen %3.0f%%  tags %d%%  dist %.1f in  bearing %+.1f deg  %s%s",
                    pct, s.percentClusterFound, s.robotDistance, s.robotBearing,
                    s.isSteady() ? "" : "TURNING ", pct >= 90 ? "OK" : pct >= 60 ? "WEAK" : "!! BAD");
            if (save) {
                log.row(now, CLUSTERS[i], pct, fps, (double) s.percentClusterFound, s.robotDistance, s.robotBearing,
                        s.isSteady(), state);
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

    private static String verdict(boolean ok) {
        return ok ? "OK" : "!! NO - wait or check the USB cable";
    }
}
