package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;

import java.util.Locale;

@TeleOp(name = "Cam Test 2: Exposure Tuner", group = "Camera Test")
public class CamTest2Exposure extends CameraTestBase {

    private static final double STILL_DEG_PER_SEC = 20.0;
    private static final double TURNING_DEG_PER_SEC = 45.0;

    private boolean primed = false;
    private long lastFrames = 0;
    private long lastSeen = 0;
    private long stillFrames = 0;
    private long stillSeen = 0;
    private long turnFrames = 0;
    private long turnSeen = 0;
    private double bestTurnPct = -1.0;
    private String best = "none yet";
    private CameraTestLog log;

    @Override
    protected String testName() {
        return "CAM TEST 2: EXPOSURE TUNER";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "Face a goal ~4 ft away. dpad UP/DOWN exposure, RIGHT/LEFT gain, Y manual/auto.",
                "Hold still 3 s, then spin slowly with the right stick across the goal a few times.",
                "Goal: still >= 95% AND turning as high as possible. gp1 A = save this setting."};
    }

    @Override
    protected void testInit() {
        log = new CameraTestLog("cam2-exposure",
                "manual,exposure_ms,gain,still_frames,still_pct,turn_frames,turn_pct,camera");
    }

    @Override
    protected void testLoop() {
        driveFromSticks(0.35, 0.0);
        boolean changed = false;
        if (gamepad1.dpadUpWasPressed()) {
            GoalScanner.EXPOSURE_MS = Range.clip(GoalScanner.EXPOSURE_MS + 0.5, 0.5, 30.0);
            changed = true;
        }
        if (gamepad1.dpadDownWasPressed()) {
            GoalScanner.EXPOSURE_MS = Range.clip(GoalScanner.EXPOSURE_MS - 0.5, 0.5, 30.0);
            changed = true;
        }
        if (gamepad1.dpadRightWasPressed()) {
            GoalScanner.GAIN = (int) Range.clip(GoalScanner.GAIN + 20, 0, 255);
            changed = true;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            GoalScanner.GAIN = (int) Range.clip(GoalScanner.GAIN - 20, 0, 255);
            changed = true;
        }
        if (gamepad1.yWasPressed()) {
            GoalScanner.MANUAL_EXPOSURE = !GoalScanner.MANUAL_EXPOSURE;
            changed = true;
        }
        if (changed) {
            scanner.reapplyControls();
            stillFrames = stillSeen = turnFrames = turnSeen = 0;
        }

        long frames = scanner.frameCount();
        long seenNow = scanner.clusterFrames(alliance.firstCluster) + scanner.clusterFrames(alliance.secondCluster);
        if (!primed) {
            lastFrames = frames;
            lastSeen = seenNow;
            primed = true;
        }
        long dFrames = frames - lastFrames;
        long dSeen = Math.min(seenNow - lastSeen, dFrames);
        lastFrames = frames;
        lastSeen = seenNow;
        if (turnRateDegPerSec < STILL_DEG_PER_SEC) {
            stillFrames += dFrames;
            stillSeen += dSeen;
        } else if (turnRateDegPerSec > TURNING_DEG_PER_SEC) {
            turnFrames += dFrames;
            turnSeen += dSeen;
        }
        double stillPct = stillFrames > 0 ? 100.0 * stillSeen / stillFrames : Double.NaN;
        double turnPct = turnFrames > 0 ? 100.0 * turnSeen / turnFrames : Double.NaN;
        String setting = GoalScanner.MANUAL_EXPOSURE
                ? String.format(Locale.US, "MANUAL  exposure %.1f ms  gain %d", GoalScanner.EXPOSURE_MS, GoalScanner.GAIN)
                : "AUTO exposure";

        telemetry.addLine();
        telemetry.addData("Setting", setting);
        telemetry.addData("Still", "%d frames  goal seen %s", stillFrames, pct(stillPct));
        telemetry.addData("Turning >45 deg/s", "%d frames  goal seen %s", turnFrames, pct(turnPct));
        GoalScanner.Estimate e = scanner.bestEstimateFor(alliance);
        telemetry.addData("Steady estimate", e == null ? "none" : String.format(Locale.US, "spread %.2f in over %d frames %s",
                e.spread, e.samples, e.spread <= 1.0 ? "OK" : "NOISY"));
        telemetry.addData("Best saved", best);
        telemetry.addLine("Copy the winner into GoalScanner.java: EXPOSURE_MS, GAIN (changes here reset on restart)");

        if (gamepad1.aWasPressed()) {
            log.row(GoalScanner.MANUAL_EXPOSURE, GoalScanner.EXPOSURE_MS, (double) GoalScanner.GAIN,
                    (double) stillFrames, stillPct, (double) turnFrames, turnPct, scanner.cameraState());
            if (!Double.isNaN(turnPct) && (Double.isNaN(stillPct) || stillPct >= 95.0) && turnPct > bestTurnPct) {
                bestTurnPct = turnPct;
                best = setting + String.format(Locale.US, "  turning %.0f%%", turnPct);
            }
        }
        telemetry.addData("Log", log.status());
    }

    private static String pct(double v) {
        return Double.isNaN(v) ? "-" : String.format(Locale.US, "%.0f%%", v);
    }
}
