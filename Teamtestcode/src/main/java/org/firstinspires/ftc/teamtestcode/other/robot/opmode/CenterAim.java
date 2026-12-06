package org.firstinspires.ftc.teamtestcode.other.robot.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

@Configurable
public final class CenterAim {

    public static double AIM_OFFSET_DEGREES = 0.0;
    public static double LOCK_TOLERANCE_DEGREES = 1.0;
    public static double LOOSE_TOLERANCE_DEGREES = 1.3;
    public static double LOOSE_AFTER_SECONDS = 1.2;
    public static double HEADING_DEADBAND_DEGREES = 0.6;
    public static double STILL_RATE_DEG_PER_SEC = 8.0;
    public static int CONFIRM_FRAMES = 4;
    public static double CONFIRM_TIMEOUT_SECONDS = 0.6;
    public static double RELOCK_DEGREES = 2.0;
    public static double KP = 1.8;
    public static double MIN_POWER = 0.10;
    public static double COARSE_MAX_POWER = 0.65;
    public static double FINE_MAX_POWER = 0.30;
    public static double FINE_ZONE_DEGREES = 10.0;
    public static double STUCK_RATE_DEG_PER_SEC = 4.0;
    public static double STUCK_RAMP_PER_SEC = 0.8;
    public static double STUCK_MAX_BOOST = 0.2;
    public static double TARGET_WINDOW_SECONDS = 0.25;
    public static double BRAKE_SECONDS = 0.12;
    public static double CAMERA_LOST_SECONDS = 0.8;
    public static double SEARCH_DEGREES = 30.0;
    public static double SEARCH_AFTER_SECONDS = 0.4;
    public static double SEARCH_GIVE_UP_SECONDS = 3.0;
    public static final String SAVE_FILE = "/sdcard/FIRST/biobuzz_aim_offset.txt";

    public enum Phase { IDLE, NO_POSE, MAP_TURN, SEARCH, CAMERA_TURN, SETTLE, CONFIRM, LOCKED, MAP_LOCKED }

    private Phase phase = Phase.IDLE;
    private String goalName = null;
    private boolean cameraGoal = false;
    private double target = Double.NaN;
    private long startedAt = 0L;
    private long phaseSince = 0L;
    private long stillSince = 0L;
    private long lastNanos = 0L;
    private double lastHeading = Double.NaN;
    private double turnRate = 0.0;
    private double signedRate = 0.0;
    private long lastSeenAt = 0L;
    private double boost = 0.0;
    private double lastError = Double.NaN;
    private double lastCameraError = Double.NaN;
    private int searchStep = 0;
    private long reachedAt = 0L;
    private long giveUpAt = 0L;
    private double searchCenter = Double.NaN;
    private String note = "";

    private static boolean loaded = false;

    public CenterAim() {
        load();
    }

    public void start() {
        phase = Phase.IDLE;
        goalName = null;
        cameraGoal = false;
        target = Double.NaN;
        startedAt = System.nanoTime();
        phaseSince = startedAt;
        stillSince = 0L;
        lastNanos = 0L;
        lastHeading = Double.NaN;
        turnRate = 0.0;
        signedRate = 0.0;
        lastSeenAt = 0L;
        boost = 0.0;
        lastError = Double.NaN;
        lastCameraError = Double.NaN;
        searchStep = 0;
        reachedAt = 0L;
        giveUpAt = 0L;
        searchCenter = Double.NaN;
        note = "";
    }

    public boolean locked() {
        return phase == Phase.LOCKED || phase == Phase.MAP_LOCKED;
    }

    public boolean cameraConfirmed() {
        return phase == Phase.LOCKED;
    }

    public String goalName() {
        return goalName;
    }

    public Phase phase() {
        return phase;
    }

    public double update(Pose pose, GoalScanner scanner, GoalScanner.Alliance alliance) {
        long now = System.nanoTime();
        if (pose == null) {
            setPhase(Phase.NO_POSE, now);
            return 0.0;
        }
        double heading = pose.heading();
        double dt = lastNanos == 0L ? 0.0 : (now - lastNanos) / 1e9;
        if (!Double.isNaN(lastHeading) && dt > 0) {
            double rate = Math.toDegrees(GoalAim.normalizeRadians(heading - lastHeading)) / dt;
            signedRate += 0.5 * (rate - signedRate);
            turnRate = Math.abs(signedRate);
        }
        lastHeading = heading;
        lastNanos = now;
        boolean camera = scanner != null && scanner.isAvailable();

        if (!cameraGoal && camera) {
            String seen = bestVisible(scanner, alliance);
            if (seen != null) {
                goalName = seen;
                cameraGoal = true;
                lastSeenAt = now;
                target = Double.NaN;
                setPhase(Phase.CAMERA_TURN, now);
            }
        }
        if (cameraGoal) {
            GoalScanner.Sighting latest = scanner.latest(goalName);
            if (latest != null && latest.isUsable()) {
                lastSeenAt = Math.max(lastSeenAt, latest.observedNanoTime);
            }
            if (phase != Phase.LOCKED && (now - lastSeenAt) / 1e9 > CAMERA_LOST_SECONDS) {
                cameraGoal = false;
                note = "camera lost the goal - turning by field map";
                setPhase(Phase.MAP_TURN, now);
                reachedAt = 0L;
                searchCenter = Double.NaN;
            }
        }
        if (goalName == null) {
            goalName = GoalAim.pickForAim(alliance, pose, scanner).goalName;
            setPhase(Phase.MAP_TURN, now);
        }

        if (!cameraGoal) {
            return mapAim(pose, alliance, camera, now, dt);
        }

        if (phase == Phase.CAMERA_TURN) {
            double fromCamera = cameraTarget(scanner, now);
            if (!Double.isNaN(fromCamera)) {
                target = fromCamera;
            }
            if (Double.isNaN(target)) {
                target = GoalAim.solveNamed(alliance, pose, goalName).heading;
            }
            double err = GoalAim.normalizeRadians(target - heading);
            lastError = err;
            double coast = Math.toRadians(signedRate * BRAKE_SECONDS);
            if (Math.abs(Math.toDegrees(err)) <= HEADING_DEADBAND_DEGREES
                    || (Math.signum(err) == Math.signum(coast) && Math.abs(coast) >= Math.abs(err) && turnRate > STILL_RATE_DEG_PER_SEC)) {
                setPhase(Phase.SETTLE, now);
                boost = 0.0;
                return 0.0;
            }
            return turn(err, dt);
        }

        if (phase == Phase.SETTLE) {
            lastError = GoalAim.normalizeRadians(target - heading);
            if (Math.abs(Math.toDegrees(lastError)) > 4.0 * HEADING_DEADBAND_DEGREES + LOCK_TOLERANCE_DEGREES
                    && turnRate <= STILL_RATE_DEG_PER_SEC) {
                setPhase(Phase.CAMERA_TURN, now);
                return 0.0;
            }
            if (turnRate <= STILL_RATE_DEG_PER_SEC) {
                stillSince = now;
                setPhase(Phase.CONFIRM, now);
            }
            return 0.0;
        }

        if (phase == Phase.CONFIRM) {
            lastError = GoalAim.normalizeRadians(target - heading);
            if (turnRate > 2.0 * STILL_RATE_DEG_PER_SEC) {
                setPhase(Phase.SETTLE, now);
                return 0.0;
            }
            double med = stillBearingError(scanner, stillSince);
            if (!Double.isNaN(med)) {
                lastCameraError = med;
                double tolerance = (now - startedAt) / 1e9 >= LOOSE_AFTER_SECONDS ? LOOSE_TOLERANCE_DEGREES : LOCK_TOLERANCE_DEGREES;
                if (Math.abs(med) <= tolerance) {
                    target = heading;
                    setPhase(Phase.LOCKED, now);
                    stillSince = now;
                } else {
                    target = GoalAim.normalizeRadians(heading + Math.toRadians(med));
                    setPhase(Phase.CAMERA_TURN, now);
                }
                return 0.0;
            }
            if ((now - phaseSince) / 1e9 >= CONFIRM_TIMEOUT_SECONDS) {
                note = "camera lost the goal while still - turning back to last camera heading";
                setPhase(Phase.CAMERA_TURN, now);
            }
            return 0.0;
        }

        if (phase == Phase.LOCKED) {
            double err = GoalAim.normalizeRadians(target - heading);
            lastError = err;
            if (turnRate <= STILL_RATE_DEG_PER_SEC) {
                double med = stillBearingError(scanner, stillSince);
                if (!Double.isNaN(med)) {
                    lastCameraError = med;
                    if (Math.abs(med) > RELOCK_DEGREES) {
                        target = GoalAim.normalizeRadians(heading + Math.toRadians(med));
                        note = String.format(Locale.US, "re-aim: camera says %.1f deg off", med);
                        setPhase(Phase.CAMERA_TURN, now);
                        return 0.0;
                    }
                }
            } else {
                stillSince = now;
            }
            if (Math.abs(Math.toDegrees(err)) > RELOCK_DEGREES) {
                setPhase(Phase.CAMERA_TURN, now);
                return 0.0;
            }
            if (Math.abs(Math.toDegrees(err)) <= HEADING_DEADBAND_DEGREES) {
                boost = 0.0;
                return 0.0;
            }
            return turn(err, dt);
        }

        setPhase(Phase.CAMERA_TURN, now);
        return 0.0;
    }

    private double mapAim(Pose pose, GoalScanner.Alliance alliance, boolean camera, long now, double dt) {
        double mapHeading = GoalAim.solveNamed(alliance, pose, goalName).heading;
        if (Double.isNaN(searchCenter)) {
            searchCenter = mapHeading;
        }
        if (phase == Phase.MAP_LOCKED) {
            target = mapHeading;
        } else if (phase == Phase.SEARCH) {
            double[] steps = {SEARCH_DEGREES, -SEARCH_DEGREES, 0.0};
            target = GoalAim.normalizeRadians(searchCenter + Math.toRadians(steps[searchStep % steps.length]));
        } else {
            target = mapHeading;
            searchCenter = mapHeading;
        }
        double err = GoalAim.normalizeRadians(target - pose.heading());
        lastError = err;
        boolean reached = Math.abs(Math.toDegrees(err)) <= HEADING_DEADBAND_DEGREES * 2.0 && turnRate <= STILL_RATE_DEG_PER_SEC;
        if (phase == Phase.MAP_TURN) {
            if (!reached) {
                reachedAt = 0L;
            } else if (!camera) {
                setPhase(Phase.MAP_LOCKED, now);
                note = "no camera - aiming from the field map only";
            } else if (reachedAt == 0L) {
                reachedAt = now;
            } else if ((now - reachedAt) / 1e9 >= SEARCH_AFTER_SECONDS) {
                setPhase(Phase.SEARCH, now);
                searchStep = 0;
                giveUpAt = now + (long) (SEARCH_GIVE_UP_SECONDS * 1e9);
            }
        } else if (phase == Phase.SEARCH) {
            if (reached) {
                searchStep++;
            }
            if (now >= giveUpAt || searchStep >= 3) {
                setPhase(Phase.MAP_LOCKED, now);
                note = "camera never saw the goal - aiming from the field map only";
            }
        }
        if (Math.abs(Math.toDegrees(err)) <= HEADING_DEADBAND_DEGREES) {
            boost = 0.0;
            return 0.0;
        }
        return turn(err, dt);
    }

    private double turn(double err, double dt) {
        double errDeg = Math.abs(Math.toDegrees(err));
        if (turnRate < STUCK_RATE_DEG_PER_SEC) {
            boost = Math.min(STUCK_MAX_BOOST, boost + STUCK_RAMP_PER_SEC * dt);
        } else if (turnRate > 3.0 * STUCK_RATE_DEG_PER_SEC) {
            boost = Math.max(0.0, boost - 2.0 * STUCK_RAMP_PER_SEC * dt);
        }
        double max = errDeg > FINE_ZONE_DEGREES ? COARSE_MAX_POWER : FINE_MAX_POWER;
        double min = MIN_POWER + boost;
        double power = Range.clip(Math.abs(err) * KP, min, Math.max(min, max));
        return -Math.signum(err) * power;
    }

    private double cameraTarget(GoalScanner scanner, long now) {
        List<GoalScanner.Sighting> recent = scanner.sightingsSince(goalName, now - (long) (TARGET_WINDOW_SECONDS * 1e9));
        double ref = Double.NaN;
        double[] rel = new double[recent.size()];
        int n = 0;
        for (GoalScanner.Sighting s : recent) {
            if (Double.isNaN(s.captureHeading)) {
                continue;
            }
            double t = GoalAim.normalizeRadians(s.captureHeading + Math.toRadians(s.robotBearing - AIM_OFFSET_DEGREES));
            if (Double.isNaN(ref)) {
                ref = t;
            }
            rel[n++] = GoalAim.normalizeRadians(t - ref);
        }
        if (n == 0) {
            return Double.NaN;
        }
        return GoalAim.normalizeRadians(ref + median(Arrays.copyOf(rel, n)));
    }

    private double stillBearingError(GoalScanner scanner, long since) {
        List<GoalScanner.Sighting> still = scanner.sightingsSince(goalName, since);
        if (still.size() < Math.max(1, CONFIRM_FRAMES)) {
            return Double.NaN;
        }
        int n = Math.min(still.size(), 9);
        double[] b = new double[n];
        for (int i = 0; i < n; i++) {
            b[i] = still.get(i).robotBearing - AIM_OFFSET_DEGREES;
        }
        return median(b);
    }

    private static String bestVisible(GoalScanner scanner, GoalScanner.Alliance alliance) {
        String best = null;
        double bestErr = Double.POSITIVE_INFINITY;
        for (String name : new String[]{alliance.firstCluster, alliance.secondCluster}) {
            GoalScanner.Sighting s = scanner.latest(name);
            if (s == null || !s.isUsable() || Double.isNaN(s.captureHeading)) {
                continue;
            }
            if (scanner.classificationTrusted() && scanner.goalView(name) == GoalScanner.GoalView.FACING_DOWN) {
                continue;
            }
            double err = Math.abs(s.robotBearing - AIM_OFFSET_DEGREES);
            if (err < bestErr) {
                bestErr = err;
                best = name;
            }
        }
        return best;
    }

    private void setPhase(Phase next, long now) {
        if (phase != next) {
            phase = next;
            phaseSince = now;
        }
    }

    public String describe() {
        String err = Double.isNaN(lastError) ? "-" : String.format(Locale.US, "%+.1f", Math.toDegrees(lastError));
        String cam = Double.isNaN(lastCameraError) ? "-" : String.format(Locale.US, "%+.1f", lastCameraError);
        String text;
        switch (phase) {
            case LOCKED:
                text = "CENTERED (camera confirmed)";
                break;
            case MAP_LOCKED:
                text = "MAP AIM ONLY (camera never saw the goal)";
                break;
            case CONFIRM:
                text = "checking with camera (robot still)";
                break;
            case SETTLE:
                text = "stopping";
                break;
            case CAMERA_TURN:
                text = "turning to camera target";
                break;
            case SEARCH:
                text = "searching for the goal";
                break;
            case MAP_TURN:
                text = "turning by field map (goal not in camera yet)";
                break;
            case NO_POSE:
                text = "NO POSE - Pinpoint missing";
                break;
            default:
                text = "idle";
                break;
        }
        return String.format(Locale.US, "%s  %s  heading err %s  camera err %s  offset %+.1f%s",
                text, goalName == null ? "" : goalName, err, cam, AIM_OFFSET_DEGREES,
                note.isEmpty() ? "" : "  (" + note + ")");
    }

    public static String calibrate(GoalScanner scanner, GoalScanner.Alliance alliance) {
        if (scanner == null || !scanner.isAvailable()) {
            return "calibration needs the camera";
        }
        long since = System.nanoTime() - 500_000_000L;
        String best = null;
        double bestMed = Double.NaN;
        for (String name : new String[]{alliance.firstCluster, alliance.secondCluster}) {
            List<GoalScanner.Sighting> still = scanner.sightingsSince(name, since);
            if (still.size() < 5) {
                continue;
            }
            double[] b = new double[still.size()];
            for (int i = 0; i < b.length; i++) {
                if (still.get(i).turnRateDegPerSec > STILL_RATE_DEG_PER_SEC) {
                    return "hold the robot STILL, then press again";
                }
                b[i] = still.get(i).robotBearing;
            }
            double med = median(b);
            if (best == null || Math.abs(med) < Math.abs(bestMed)) {
                best = name;
                bestMed = med;
            }
        }
        if (best == null) {
            return "no steady goal in view - face the goal and press again";
        }
        if (Math.abs(bestMed) > 15.0) {
            return String.format(Locale.US, "NOT saved: goal is %.1f deg off the camera centre line - point the robot at it first", bestMed);
        }
        AIM_OFFSET_DEGREES = bestMed;
        return "aim centre saved: offset " + String.format(Locale.US, "%+.1f deg", bestMed) + save();
    }

    public static String nudge(double degrees) {
        AIM_OFFSET_DEGREES += degrees;
        return String.format(Locale.US, "aim offset now %+.1f deg", AIM_OFFSET_DEGREES) + save();
    }

    public static void load() {
        if (loaded) {
            return;
        }
        loaded = true;
        File file = new File(SAVE_FILE);
        if (!file.exists()) {
            return;
        }
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            String line = reader.readLine();
            if (line != null) {
                double value = Double.parseDouble(line.trim());
                if (!Double.isNaN(value) && Math.abs(value) <= 20.0) {
                    AIM_OFFSET_DEGREES = value;
                }
            }
        } catch (Exception ignored) {
        }
    }

    private static String save() {
        try (FileWriter writer = new FileWriter(SAVE_FILE)) {
            writer.write(String.format(Locale.US, "%.3f%n", AIM_OFFSET_DEGREES));
            return "  (saved)";
        } catch (Exception e) {
            return "  (NOT saved to file: " + e.getClass().getSimpleName() + ")";
        }
    }

    private static double median(double[] values) {
        double[] sorted = values.clone();
        Arrays.sort(sorted);
        int n = sorted.length;
        return n % 2 == 1 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
    }
}
