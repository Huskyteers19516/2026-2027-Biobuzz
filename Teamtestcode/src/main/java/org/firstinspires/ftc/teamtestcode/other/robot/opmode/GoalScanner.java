package org.firstinspires.ftc.teamtestcode.other.robot.opmode;

import android.graphics.Canvas;
import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.TimeUnit;

@Configurable
public class GoalScanner {

    public static final int CAMERA_WIDTH = 640;
    public static final int CAMERA_HEIGHT = 480;
    public static float DECIMATION = 2.0f;
    public static int APRILTAG_THREADS = 3;
    public static final boolean LIVE_VIEW = false;

    public static double CAMERA_FORWARD_INCHES = 6.0;
    public static double CAMERA_LEFT_INCHES = 6.2;
    public static double CAMERA_TILT_UP_DEGREES = 30.0;
    public static double CAMERA_YAW_LEFT_DEGREES = 0.0;

    public static boolean MANUAL_EXPOSURE = true;
    public static double EXPOSURE_MS = 6.0;
    public static int GAIN = 200;

    public static double LENS_FX = 0.0;
    public static double LENS_FY = 0.0;
    public static double LENS_CX = 0.0;
    public static double LENS_CY = 0.0;

    public static long SIGHTING_FRESHNESS_MS = 250L;
    public static final long RECENCY_PREFERENCE_MS = 50L;
    public static int MIN_PERCENT_CLUSTER_FOUND = 50;

    public static long ESTIMATE_WINDOW_MS = 500L;
    public static int ESTIMATE_MIN_SAMPLES = 3;
    public static double MAX_TURN_RATE_DEG_PER_SEC = 90.0;
    public static long AIM_WINDOW_MS = 300L;
    public static long RELOC_WINDOW_MS = 700L;
    public static int RELOC_MIN_SAMPLES = 4;
    public static double RELOC_MAX_SPREAD_INCHES = 2.0;
    public static double RELOC_MAX_RESIDUAL_INCHES = 4.0;
    public static double RELOC_MAX_RANGE_INCHES = 110.0;
    public static double RELOC_MAX_TURN_RATE_DEG_PER_SEC = 15.0;
    public static double AIM_MAX_TURN_RATE_DEG_PER_SEC = 150.0;
    public static long MAX_FRAME_LATENCY_MS = 400L;
    public static long ASSUMED_FRAME_LATENCY_MS = 60L;

    public static final String CLUSTER_RED_SCORING = "RED SCORING";
    public static final String CLUSTER_RED_AUDIENCE = "RED AUDIENCE";
    public static final String CLUSTER_BLUE_AUDIENCE = "BLUE AUDIENCE";
    public static final String CLUSTER_BLUE_SCORING = "BLUE SCORING";

    public static long VIEW_MEMORY_MS = 1000L;

    private static final int SAMPLE_HISTORY = 40;
    private static final int POSE_HISTORY = 64;
    private static final long CONTROL_MODE_SETTLE_NANOS = 60_000_000L;
    private static final long TURN_RATE_WINDOW_NANOS = 60_000_000L;

    public enum GoalView { NOT_SEEN, OPEN, FACING_DOWN }

    public enum Alliance {

        RED(CLUSTER_RED_SCORING, CLUSTER_RED_AUDIENCE),
        BLUE(CLUSTER_BLUE_SCORING, CLUSTER_BLUE_AUDIENCE);

        public final String firstCluster;
        public final String secondCluster;

        Alliance(String firstCluster, String secondCluster) {
            this.firstCluster = firstCluster;
            this.secondCluster = secondCluster;
        }
    }

    public static class Sighting {

        public final String shortName;
        public final int percentClusterFound;
        public final double range;
        public final double bearing;
        public final double elevation;
        public final double yaw;
        public final double pitch;
        public final double roll;
        public final long frameNanoTime;
        public final long observedNanoTime;
        public final double robotForward;
        public final double robotLeft;
        public final double robotBearing;
        public final double robotDistance;
        public final boolean hasField;
        public final double fieldX;
        public final double fieldY;
        public final double turnRateDegPerSec;
        public final long captureNanoTime;
        public final double captureHeading;

        Sighting(String shortName, int percentClusterFound, double range, double bearing,
                 double elevation, double yaw, double pitch, double roll,
                 long frameNanoTime, long observedNanoTime,
                 double robotForward, double robotLeft,
                 boolean hasField, double fieldX, double fieldY, double turnRateDegPerSec,
                 long captureNanoTime, double captureHeading) {
            this.shortName = shortName;
            this.percentClusterFound = percentClusterFound;
            this.range = range;
            this.bearing = bearing;
            this.elevation = elevation;
            this.yaw = yaw;
            this.pitch = pitch;
            this.roll = roll;
            this.frameNanoTime = frameNanoTime;
            this.observedNanoTime = observedNanoTime;
            this.robotForward = robotForward;
            this.robotLeft = robotLeft;
            this.robotBearing = Math.toDegrees(Math.atan2(robotLeft, robotForward));
            this.robotDistance = Math.hypot(robotForward, robotLeft);
            this.hasField = hasField;
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.turnRateDegPerSec = turnRateDegPerSec;
            this.captureNanoTime = captureNanoTime;
            this.captureHeading = captureHeading;
        }

        public double uprightRollDegrees() {
            double r = Math.toRadians(roll - Constants.CAMERA_ROLL_OFFSET_DEGREES);
            return Math.toDegrees(Math.atan2(Math.sin(r), Math.cos(r)));
        }

        public boolean isFacingAway() {
            return Math.abs(uprightRollDegrees()) >= Constants.GOAL_UP_MAX_ABS_ROLL_DEGREES;
        }

        public long ageMs() {
            return (System.nanoTime() - observedNanoTime) / 1_000_000L;
        }

        public boolean isFresh() {
            return ageMs() <= SIGHTING_FRESHNESS_MS;
        }

        public boolean isStrongEnough() {
            return percentClusterFound >= MIN_PERCENT_CLUSTER_FOUND;
        }

        public boolean isUsable() {
            return isFresh() && isStrongEnough();
        }

        public boolean isSteady() {
            return turnRateDegPerSec <= MAX_TURN_RATE_DEG_PER_SEC;
        }

        public String describe() {
            return String.format(Locale.US, "%s  %d%%  dist %.1f in  bearing %.1f deg (camera %.1f)  age %d ms",
                    shortName, percentClusterFound, robotDistance, robotBearing, bearing, ageMs());
        }
    }

    public static final class Estimate {
        public final String shortName;
        public final double x;
        public final double y;
        public final int samples;
        public final double spread;
        public final double distance;
        public final double bearing;
        public final long newestNanoTime;

        Estimate(String shortName, double x, double y, int samples, double spread,
                 double distance, double bearing, long newestNanoTime) {
            this.shortName = shortName;
            this.x = x;
            this.y = y;
            this.samples = samples;
            this.spread = spread;
            this.distance = distance;
            this.bearing = bearing;
            this.newestNanoTime = newestNanoTime;
        }

        public double headingFrom(Pose robot) {
            return Math.atan2(y - robot.y(), x - robot.x());
        }

        public double distanceFrom(Pose robot) {
            return Math.hypot(x - robot.x(), y - robot.y());
        }

        public long ageMs() {
            return (System.nanoTime() - newestNanoTime) / 1_000_000L;
        }

        public String describe() {
            return String.format(Locale.US, "%s at (%.1f, %.1f)  %d samples  spread %.1f in  dist %.1f in",
                    shortName, x, y, samples, spread, distance);
        }
    }

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private volatile String lensNote = "not known yet (camera not started)";
    private volatile double[] lensInUse = null;
    private volatile boolean lensCalibrated = false;

    private final class LensProbe implements VisionProcessor {
        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            if (LENS_FX > 0 && LENS_FY > 0 && LENS_CX > 0 && LENS_CY > 0) {
                lensInUse = new double[]{LENS_FX, LENS_FY, LENS_CX, LENS_CY};
                lensCalibrated = true;
                lensNote = String.format(Locale.US, "YOUR values fx %.1f fy %.1f (GoalScanner.LENS_*)", LENS_FX, LENS_FY);
            } else if (calibration == null || calibration.isDegenerate() || calibration.isFake()) {
                lensInUse = new double[]{578.272, 578.272, width / 2, height / 2};
                lensCalibrated = false;
                lensNote = String.format(Locale.US,
                        "!! NO lens calibration for this webcam at %dx%d - SDK guesses fx 578, distances may be scaled wrong", width, height);
            } else if (calibration.resolutionScaledFrom != null) {
                lensInUse = new double[]{calibration.focalLengthX, calibration.focalLengthY,
                        calibration.principalPointX, calibration.principalPointY};
                lensCalibrated = false;
                lensNote = String.format(Locale.US, "SCALED calibration fx %.1f fy %.1f (from %dx%d) - may be off",
                        calibration.focalLengthX, calibration.focalLengthY,
                        calibration.resolutionScaledFrom.getWidth(), calibration.resolutionScaledFrom.getHeight());
            } else {
                lensInUse = new double[]{calibration.focalLengthX, calibration.focalLengthY,
                        calibration.principalPointX, calibration.principalPointY};
                lensCalibrated = true;
                lensNote = String.format(Locale.US, "built-in calibration fx %.1f fy %.1f  OK",
                        calibration.focalLengthX, calibration.focalLengthY);
            }
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int width, int height, float scaleBmpPxToCanvasPx,
                                float scaleCanvasDensity, Object userContext) {
        }
    }

    private final Map<String, Sighting> latestByCluster = new LinkedHashMap<String, Sighting>();
    private final Map<String, ArrayDeque<Sighting>> historyByCluster = new LinkedHashMap<String, ArrayDeque<Sighting>>();

    private final long[] poseTimes = new long[POSE_HISTORY];
    private final double[] poseX = new double[POSE_HISTORY];
    private final double[] poseY = new double[POSE_HISTORY];
    private final double[] poseH = new double[POSE_HISTORY];
    private int poseCount = 0;
    private int poseNext = 0;

    private String fault = "";
    private long updateCount = 0L;
    private long clusterFrameCount = 0L;
    private long frameCount = 0L;
    private final Map<String, Long> framesByCluster = new LinkedHashMap<String, Long>();

    private int controlStep = 0;
    private long controlStepNanos = 0L;
    private int controlAttempts = 0;
    private String controlNote = "not applied yet";

    public GoalScanner(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public GoalScanner(HardwareMap hardwareMap, boolean enabled) {
        if (!enabled) {
            aprilTag = null;
            visionPortal = null;
            fault = "camera disabled (Constants.CAMERA_ENABLED_IN_MATCH = false)";
            return;
        }
        try {
            AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setDrawTagOutline(LIVE_VIEW)
                    .setDrawTagID(LIVE_VIEW)
                    .setDrawAxes(false)
                    .setNumThreads(Math.max(1, APRILTAG_THREADS));
            if (LENS_FX > 0 && LENS_FY > 0 && LENS_CX > 0 && LENS_CY > 0) {
                builder.setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY);
            }
            aprilTag = builder.build();
            aprilTag.setDecimation(DECIMATION);

            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, Constants.WEBCAM))
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .enableLiveView(LIVE_VIEW)
                    .setAutoStopLiveView(true)
                    .addProcessor(aprilTag)
                    .addProcessor(new LensProbe())
                    .build();
        } catch (Exception e) {
            aprilTag = null;
            visionPortal = null;
            fault = "camera '" + Constants.WEBCAM + "' unavailable: " + e.getClass().getSimpleName();
        }
    }

    public boolean isAvailable() {
        return aprilTag != null;
    }

    public String fault() {
        return fault;
    }

    public String controlNote() {
        return controlNote;
    }

    public String lensNote() {
        return lensNote;
    }

    public double[] lensInUse() {
        double[] lens = lensInUse;
        return lens == null ? null : lens.clone();
    }

    public boolean lensCalibrated() {
        return lensCalibrated;
    }

    public void update() {
        update(null);
    }

    public void update(Pose robotPose) {
        long now = System.nanoTime();
        if (robotPose != null) {
            recordPose(now, robotPose);
        }
        if (aprilTag == null) {
            return;
        }

        updateCount++;
        applyCameraControls(now);

        List<AprilTagDetection> detections;
        try {
            detections = aprilTag.getFreshDetections();
        } catch (Exception e) {
            fault = "getFreshDetections failed: " + e.getClass().getSimpleName();
            return;
        }

        if (detections == null) {
            return;
        }
        frameCount++;
        if (detections.isEmpty()) {
            return;
        }

        boolean sawNewCluster = false;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            if (detection.ftcPose == null) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.shortName == null) {
                continue;
            }

            String shortName = cluster.metadata.shortName;
            Sighting previous = latestByCluster.get(shortName);
            boolean frameClockUsable = detection.frameAcquisitionNanoTime > 0L;
            if (frameClockUsable && previous != null
                    && detection.frameAcquisitionNanoTime <= previous.frameNanoTime) {
                continue;
            }

            sawNewCluster = true;

            double tilt = Math.toRadians(CAMERA_TILT_UP_DEGREES);
            double yawLeft = Math.toRadians(CAMERA_YAW_LEFT_DEGREES);
            double camForward = detection.ftcPose.y * Math.cos(tilt) - detection.ftcPose.z * Math.sin(tilt);
            double camLeft = -detection.ftcPose.x;
            double forward = camForward * Math.cos(yawLeft) - camLeft * Math.sin(yawLeft) + CAMERA_FORWARD_INCHES;
            double left = camForward * Math.sin(yawLeft) + camLeft * Math.cos(yawLeft) + CAMERA_LEFT_INCHES;

            long frameTime = frameTime(detection.frameAcquisitionNanoTime, now);
            double[] pose = poseAt(frameTime);
            boolean hasField = pose != null;
            double fieldX = 0.0;
            double fieldY = 0.0;
            double turnRate = 0.0;
            if (hasField) {
                double c = Math.cos(pose[2]);
                double s = Math.sin(pose[2]);
                fieldX = pose[0] + forward * c - left * s;
                fieldY = pose[1] + forward * s + left * c;
                double[] before = poseAt(frameTime - TURN_RATE_WINDOW_NANOS);
                if (before != null) {
                    turnRate = Math.abs(Math.toDegrees(normalize(pose[2] - before[2])))
                            / (TURN_RATE_WINDOW_NANOS / 1e9);
                }
            }

            Sighting sighting = new Sighting(
                    shortName,
                    cluster.percentClusterFound,
                    detection.ftcPose.range,
                    detection.ftcPose.bearing,
                    detection.ftcPose.elevation,
                    detection.ftcPose.yaw,
                    detection.ftcPose.pitch,
                    detection.ftcPose.roll,
                    detection.frameAcquisitionNanoTime,
                    now,
                    forward,
                    left,
                    hasField,
                    fieldX,
                    fieldY,
                    turnRate,
                    frameTime,
                    hasField ? pose[2] : Double.NaN);
            latestByCluster.put(shortName, sighting);
            Long seen = framesByCluster.get(shortName);
            framesByCluster.put(shortName, seen == null ? 1L : seen + 1L);
            ArrayDeque<Sighting> history = historyByCluster.get(shortName);
            if (history == null) {
                history = new ArrayDeque<Sighting>();
                historyByCluster.put(shortName, history);
            }
            history.addLast(sighting);
            while (history.size() > SAMPLE_HISTORY) {
                history.removeFirst();
            }
        }

        if (sawNewCluster) {
            clusterFrameCount++;
        }
    }

    public void reapplyControls() {
        controlStep = 0;
        controlAttempts = 0;
        controlNote = "re-applying";
    }

    public long frameCount() {
        return frameCount;
    }

    public long clusterFrames(String shortName) {
        Long seen = framesByCluster.get(shortName);
        return seen == null ? 0L : seen;
    }

    private void applyAutoExposure() {
        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            ExposureControl.Mode[] preference = {
                    ExposureControl.Mode.AperturePriority,
                    ExposureControl.Mode.ContinuousAuto,
                    ExposureControl.Mode.Auto};
            for (ExposureControl.Mode mode : preference) {
                if (exposure.isModeSupported(mode)) {
                    exposure.setMode(mode);
                    controlNote = "auto exposure (" + mode + ")";
                    controlStep = 3;
                    return;
                }
            }
            controlNote = "auto exposure not supported";
        } catch (Exception e) {
            controlNote = "auto exposure failed: " + e.getClass().getSimpleName();
        }
        controlStep = 3;
    }

    private void applyCameraControls(long now) {
        if (visionPortal == null) {
            return;
        }
        VisionPortal.CameraState state;
        try {
            state = visionPortal.getCameraState();
        } catch (Exception e) {
            return;
        }
        if (state != VisionPortal.CameraState.STREAMING) {
            if (controlStep == 3) {
                controlStep = 0;
                controlAttempts = 0;
                controlNote = "camera restarted - re-applying";
            }
            return;
        }
        if (controlStep == 3 || controlAttempts >= 5) {
            return;
        }
        if (!MANUAL_EXPOSURE) {
            applyAutoExposure();
            return;
        }
        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            if (controlStep == 0) {
                if (exposure.getMode() != ExposureControl.Mode.Manual) {
                    exposure.setMode(ExposureControl.Mode.Manual);
                }
                controlStep = 1;
                controlStepNanos = now;
                return;
            }
            if (controlStep == 1) {
                if (now - controlStepNanos < CONTROL_MODE_SETTLE_NANOS) {
                    return;
                }
                if (exposure.getMode() != ExposureControl.Mode.Manual) {
                    controlAttempts++;
                    controlStep = 0;
                    controlNote = "exposure mode refused, retry " + controlAttempts;
                    return;
                }
                long wanted = Math.round(EXPOSURE_MS * 1000.0);
                long min = exposure.getMinExposure(TimeUnit.MICROSECONDS);
                long max = exposure.getMaxExposure(TimeUnit.MICROSECONDS);
                long micros = Math.max(min, Math.min(max, wanted));
                boolean exposureOk = exposure.setExposure(micros, TimeUnit.MICROSECONDS);
                GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
                int gain = Math.max(gainControl.getMinGain(), Math.min(gainControl.getMaxGain(), GAIN));
                boolean gainOk = gainControl.setGain(gain);
                if (!exposureOk || !gainOk) {
                    controlAttempts++;
                    controlStep = 0;
                    controlNote = String.format(Locale.US, "exposure %s gain %s refused, retry %d",
                            exposureOk ? "ok" : "NO", gainOk ? "ok" : "NO", controlAttempts);
                    return;
                }
                controlStep = 3;
                controlNote = String.format(Locale.US, "manual exposure %.1f ms  gain %d", micros / 1000.0, gain);
            }
        } catch (Exception e) {
            controlAttempts++;
            controlStep = 0;
            controlNote = "camera controls failed: " + e.getClass().getSimpleName();
        }
    }

    private long frameTime(long frameNanos, long now) {
        if (frameNanos > 0L && frameNanos <= now && now - frameNanos <= MAX_FRAME_LATENCY_MS * 1_000_000L) {
            return frameNanos;
        }
        return now - ASSUMED_FRAME_LATENCY_MS * 1_000_000L;
    }

    private void recordPose(long now, Pose pose) {
        poseTimes[poseNext] = now;
        poseX[poseNext] = pose.x();
        poseY[poseNext] = pose.y();
        poseH[poseNext] = pose.heading();
        poseNext = (poseNext + 1) % POSE_HISTORY;
        poseCount = Math.min(poseCount + 1, POSE_HISTORY);
    }

    private double[] poseAt(long time) {
        if (poseCount == 0) {
            return null;
        }
        int newest = (poseNext - 1 + POSE_HISTORY) % POSE_HISTORY;
        if (time >= poseTimes[newest]) {
            if (time - poseTimes[newest] > 150_000_000L) {
                return null;
            }
            return new double[] {poseX[newest], poseY[newest], poseH[newest]};
        }
        for (int k = 1; k < poseCount; k++) {
            int older = (newest - k + POSE_HISTORY) % POSE_HISTORY;
            int newer = (older + 1) % POSE_HISTORY;
            if (poseTimes[older] <= time) {
                double span = poseTimes[newer] - poseTimes[older];
                double t = span <= 0 ? 1.0 : (time - poseTimes[older]) / span;
                double h = poseH[older] + t * normalize(poseH[newer] - poseH[older]);
                return new double[] {
                        poseX[older] + t * (poseX[newer] - poseX[older]),
                        poseY[older] + t * (poseY[newer] - poseY[older]),
                        normalize(h)};
            }
        }
        return null;
    }

    private static double normalize(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    public Estimate estimate(String shortName) {
        return estimate(shortName, 0L);
    }

    public Estimate estimate(String shortName, long sinceNanoTime) {
        ArrayDeque<Sighting> history = historyByCluster.get(shortName);
        if (history == null || history.isEmpty()) {
            return null;
        }
        long now = System.nanoTime();
        List<Sighting> good = new ArrayList<Sighting>();
        Iterator<Sighting> it = history.descendingIterator();
        while (it.hasNext()) {
            Sighting s = it.next();
            if ((now - s.observedNanoTime) / 1_000_000L > ESTIMATE_WINDOW_MS) {
                break;
            }
            if (s.observedNanoTime <= sinceNanoTime) {
                break;
            }
            if (!s.hasField || !s.isStrongEnough() || !s.isSteady()) {
                continue;
            }
            if (classificationTrusted() && s.isFacingAway()) {
                continue;
            }
            good.add(s);
        }
        if (good.size() < Math.max(1, ESTIMATE_MIN_SAMPLES) || !good.get(0).isFresh()) {
            return null;
        }
        double[] xs = new double[good.size()];
        double[] ys = new double[good.size()];
        for (int i = 0; i < good.size(); i++) {
            xs[i] = good.get(i).fieldX;
            ys[i] = good.get(i).fieldY;
        }
        double mx = median(xs);
        double my = median(ys);
        double[] offsets = new double[good.size()];
        for (int i = 0; i < good.size(); i++) {
            offsets[i] = Math.hypot(xs[i] - mx, ys[i] - my);
        }
        Sighting newest = good.get(0);
        return new Estimate(shortName, mx, my, good.size(), median(offsets),
                newest.robotDistance, newest.robotBearing, newest.observedNanoTime);
    }

    public List<Sighting> sightingsSince(String shortName, long sinceCaptureNanoTime) {
        List<Sighting> out = new ArrayList<Sighting>();
        ArrayDeque<Sighting> history = historyByCluster.get(shortName);
        if (history == null) {
            return out;
        }
        Iterator<Sighting> it = history.descendingIterator();
        while (it.hasNext()) {
            Sighting s = it.next();
            if (s.captureNanoTime <= sinceCaptureNanoTime) {
                break;
            }
            if (s.isStrongEnough()) {
                out.add(s);
            }
        }
        return out;
    }

    public Estimate aimEstimate(String shortName) {
        ArrayDeque<Sighting> history = historyByCluster.get(shortName);
        if (history == null || history.isEmpty()) {
            return null;
        }
        long now = System.nanoTime();
        List<Sighting> good = new ArrayList<Sighting>();
        Iterator<Sighting> it = history.descendingIterator();
        while (it.hasNext()) {
            Sighting s = it.next();
            if ((now - s.observedNanoTime) / 1_000_000L > AIM_WINDOW_MS) {
                break;
            }
            if (s.hasField && s.isStrongEnough() && s.turnRateDegPerSec <= AIM_MAX_TURN_RATE_DEG_PER_SEC) {
                good.add(s);
            }
        }
        if (good.isEmpty() || !good.get(0).isFresh()) {
            return null;
        }
        double[] xs = new double[good.size()];
        double[] ys = new double[good.size()];
        for (int i = 0; i < good.size(); i++) {
            xs[i] = good.get(i).fieldX;
            ys[i] = good.get(i).fieldY;
        }
        double mx = median(xs);
        double my = median(ys);
        double[] offsets = new double[good.size()];
        for (int i = 0; i < good.size(); i++) {
            offsets[i] = Math.hypot(xs[i] - mx, ys[i] - my);
        }
        Sighting newest = good.get(0);
        return new Estimate(shortName, mx, my, good.size(), median(offsets),
                newest.robotDistance, newest.robotBearing, newest.observedNanoTime);
    }

    public static final class Relocalization {
        public final Pose pose;
        public final int goals;
        public final double residual;
        public final String names;

        Relocalization(Pose pose, int goals, double residual, String names) {
            this.pose = pose;
            this.goals = goals;
            this.residual = residual;
            this.names = names;
        }

        public String describe() {
            return String.format(Locale.US, "x %.1f  y %.1f  h %.1f deg  from %d goal%s (%s)%s", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()), goals, goals == 1 ? "" : "s", names,
                    goals > 1 ? String.format(Locale.US, "  fit %.1f in", residual) : "  heading kept");
        }
    }

    public Relocalization relocalize(Pose current, Map<String, Pose> goalPoints) {
        long now = System.nanoTime();
        List<double[]> robotPts = new ArrayList<double[]>();
        List<double[]> fieldPts = new ArrayList<double[]>();
        StringBuilder names = new StringBuilder();
        for (Map.Entry<String, Pose> entry : goalPoints.entrySet()) {
            ArrayDeque<Sighting> history = historyByCluster.get(entry.getKey());
            if (history == null || history.isEmpty()) {
                continue;
            }
            List<Sighting> good = new ArrayList<Sighting>();
            Iterator<Sighting> it = history.descendingIterator();
            while (it.hasNext()) {
                Sighting s = it.next();
                if ((now - s.observedNanoTime) / 1_000_000L > RELOC_WINDOW_MS) {
                    break;
                }
                if (s.isStrongEnough() && s.turnRateDegPerSec <= RELOC_MAX_TURN_RATE_DEG_PER_SEC
                        && s.robotDistance <= RELOC_MAX_RANGE_INCHES) {
                    good.add(s);
                }
            }
            if (good.size() < RELOC_MIN_SAMPLES || !good.get(0).isFresh()) {
                continue;
            }
            double[] fs = new double[good.size()];
            double[] ls = new double[good.size()];
            for (int i = 0; i < good.size(); i++) {
                fs[i] = good.get(i).robotForward;
                ls[i] = good.get(i).robotLeft;
            }
            double mf = median(fs);
            double ml = median(ls);
            double[] dev = new double[good.size()];
            for (int i = 0; i < good.size(); i++) {
                dev[i] = Math.hypot(fs[i] - mf, ls[i] - ml);
            }
            if (median(dev) > RELOC_MAX_SPREAD_INCHES) {
                continue;
            }
            robotPts.add(new double[]{mf, ml});
            fieldPts.add(new double[]{entry.getValue().x(), entry.getValue().y()});
            if (names.length() > 0) {
                names.append(", ");
            }
            names.append(entry.getKey());
        }
        int n = robotPts.size();
        if (n == 0) {
            return null;
        }
        double heading;
        if (n == 1) {
            if (current == null) {
                return null;
            }
            heading = current.heading();
        } else {
            double rcx = 0, rcy = 0, fcx = 0, fcy = 0;
            for (int i = 0; i < n; i++) {
                rcx += robotPts.get(i)[0] / n;
                rcy += robotPts.get(i)[1] / n;
                fcx += fieldPts.get(i)[0] / n;
                fcy += fieldPts.get(i)[1] / n;
            }
            double dot = 0, cross = 0;
            for (int i = 0; i < n; i++) {
                double rx = robotPts.get(i)[0] - rcx;
                double ry = robotPts.get(i)[1] - rcy;
                double fx = fieldPts.get(i)[0] - fcx;
                double fy = fieldPts.get(i)[1] - fcy;
                dot += rx * fx + ry * fy;
                cross += rx * fy - ry * fx;
            }
            heading = Math.atan2(cross, dot);
        }
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double x = 0, y = 0;
        for (int i = 0; i < n; i++) {
            double[] r = robotPts.get(i);
            double[] f = fieldPts.get(i);
            x += (f[0] - (r[0] * c - r[1] * s)) / n;
            y += (f[1] - (r[0] * s + r[1] * c)) / n;
        }
        double residual = 0;
        for (int i = 0; i < n; i++) {
            double[] r = robotPts.get(i);
            double[] f = fieldPts.get(i);
            residual = Math.max(residual, Math.hypot(x + r[0] * c - r[1] * s - f[0], y + r[0] * s + r[1] * c - f[1]));
        }
        if (residual > RELOC_MAX_RESIDUAL_INCHES || x < 0 || x > 144 || y < 0 || y > 144) {
            return null;
        }
        return new Relocalization(new Pose(x, y, normalize(heading)), n, residual, names.toString());
    }

    public Relocalization sweepFix(Pose current, Map<String, Pose> goalPoints, long sinceNanoTime) {
        return sweepFix(current, goalPoints, sinceNanoTime, RELOC_MIN_SAMPLES, RELOC_MAX_TURN_RATE_DEG_PER_SEC);
    }

    public Relocalization sweepFix(Pose current, Map<String, Pose> goalPoints, long sinceNanoTime,
                                   int minSamples, double maxTurnRateDegPerSec) {
        if (current == null) {
            return null;
        }
        List<double[]> odoPts = new ArrayList<double[]>();
        List<double[]> fieldPts = new ArrayList<double[]>();
        StringBuilder names = new StringBuilder();
        for (Map.Entry<String, Pose> entry : goalPoints.entrySet()) {
            ArrayDeque<Sighting> history = historyByCluster.get(entry.getKey());
            if (history == null) {
                continue;
            }
            List<Sighting> good = new ArrayList<Sighting>();
            for (Sighting s : history) {
                if (s.observedNanoTime > sinceNanoTime && s.hasField && s.isStrongEnough()
                        && s.turnRateDegPerSec <= maxTurnRateDegPerSec
                        && s.robotDistance <= RELOC_MAX_RANGE_INCHES) {
                    good.add(s);
                }
            }
            if (good.size() < Math.max(1, minSamples)) {
                continue;
            }
            double[] xs = new double[good.size()];
            double[] ys = new double[good.size()];
            for (int i = 0; i < good.size(); i++) {
                xs[i] = good.get(i).fieldX;
                ys[i] = good.get(i).fieldY;
            }
            double mx = median(xs);
            double my = median(ys);
            double[] dev = new double[good.size()];
            for (int i = 0; i < good.size(); i++) {
                dev[i] = Math.hypot(xs[i] - mx, ys[i] - my);
            }
            if (median(dev) > RELOC_MAX_SPREAD_INCHES) {
                continue;
            }
            odoPts.add(new double[]{mx, my});
            fieldPts.add(new double[]{entry.getValue().x(), entry.getValue().y()});
            if (names.length() > 0) {
                names.append(", ");
            }
            names.append(entry.getKey());
        }
        int n = odoPts.size();
        if (n == 0) {
            return null;
        }
        double turn = 0.0;
        if (n > 1) {
            double ocx = 0, ocy = 0, fcx = 0, fcy = 0;
            for (int i = 0; i < n; i++) {
                ocx += odoPts.get(i)[0] / n;
                ocy += odoPts.get(i)[1] / n;
                fcx += fieldPts.get(i)[0] / n;
                fcy += fieldPts.get(i)[1] / n;
            }
            double dot = 0, cross = 0;
            for (int i = 0; i < n; i++) {
                double ox = odoPts.get(i)[0] - ocx;
                double oy = odoPts.get(i)[1] - ocy;
                double fx = fieldPts.get(i)[0] - fcx;
                double fy = fieldPts.get(i)[1] - fcy;
                dot += ox * fx + oy * fy;
                cross += ox * fy - oy * fx;
            }
            turn = Math.atan2(cross, dot);
        }
        double c = Math.cos(turn);
        double s = Math.sin(turn);
        double tx = 0, ty = 0;
        for (int i = 0; i < n; i++) {
            double[] o = odoPts.get(i);
            double[] f = fieldPts.get(i);
            tx += (f[0] - (o[0] * c - o[1] * s)) / n;
            ty += (f[1] - (o[0] * s + o[1] * c)) / n;
        }
        double residual = 0;
        for (int i = 0; i < n; i++) {
            double[] o = odoPts.get(i);
            double[] f = fieldPts.get(i);
            residual = Math.max(residual, Math.hypot(tx + o[0] * c - o[1] * s - f[0], ty + o[0] * s + o[1] * c - f[1]));
        }
        double x = tx + current.x() * c - current.y() * s;
        double y = ty + current.x() * s + current.y() * c;
        if (residual > RELOC_MAX_RESIDUAL_INCHES || x < 0 || x > 144 || y < 0 || y > 144) {
            return null;
        }
        return new Relocalization(new Pose(x, y, normalize(current.heading() + turn)), n, residual, names.toString());
    }

    public void poseReset() {
        poseCount = 0;
        poseNext = 0;
        for (ArrayDeque<Sighting> history : historyByCluster.values()) {
            history.clear();
        }
    }

    public double[] robotFrameMedian(String shortName) {
        ArrayDeque<Sighting> history = historyByCluster.get(shortName);
        if (history == null || history.isEmpty()) {
            return null;
        }
        long now = System.nanoTime();
        List<Sighting> good = new ArrayList<Sighting>();
        Iterator<Sighting> it = history.descendingIterator();
        while (it.hasNext()) {
            Sighting s = it.next();
            if ((now - s.observedNanoTime) / 1_000_000L > ESTIMATE_WINDOW_MS) {
                break;
            }
            if (s.isStrongEnough() && s.isSteady()) {
                good.add(s);
            }
        }
        if (good.isEmpty() || !good.get(0).isFresh()) {
            return null;
        }
        double[] d = new double[good.size()];
        double[] b = new double[good.size()];
        for (int i = 0; i < good.size(); i++) {
            d[i] = good.get(i).robotDistance;
            b[i] = good.get(i).robotBearing;
        }
        return new double[]{median(d), median(b), good.size()};
    }

    public Estimate bestEstimateFor(Alliance alliance) {
        Estimate first = estimate(alliance.firstCluster);
        Estimate second = estimate(alliance.secondCluster);
        if (first == null) {
            return second;
        }
        if (second == null) {
            return first;
        }
        return first.distance <= second.distance ? first : second;
    }

    private static double median(double[] values) {
        double[] sorted = values.clone();
        Arrays.sort(sorted);
        int n = sorted.length;
        return n % 2 == 1 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
    }

    public Sighting bestOpenTargetFor(Alliance alliance) {
        return pickTarget(usable(alliance.firstCluster), usable(alliance.secondCluster));
    }

    public Sighting usable(String shortName) {
        Sighting sighting = usableSighting(shortName);
        if (sighting != null && classificationTrusted() && sighting.isFacingAway()) {
            return null;
        }
        return sighting;
    }

    public GoalView facingView(Alliance alliance) {
        Sighting first = recentSighting(alliance.firstCluster);
        Sighting second = recentSighting(alliance.secondCluster);
        Sighting facing = first;
        if (first == null) {
            facing = second;
        } else if (second != null) {
            long deltaMs = (second.observedNanoTime - first.observedNanoTime) / 1_000_000L;
            if (deltaMs > RECENCY_PREFERENCE_MS
                    || (-deltaMs <= RECENCY_PREFERENCE_MS && Math.abs(second.robotBearing) < Math.abs(first.robotBearing))) {
                facing = second;
            }
        }
        if (facing == null) {
            return GoalView.NOT_SEEN;
        }
        return goalView(facing.shortName);
    }

    public boolean classificationTrusted() {
        return isAvailable() && Constants.GOAL_CHECK_CALIBRATED;
    }

    public boolean blocksShot(GoalView view) {
        if (!classificationTrusted()) {
            return false;
        }
        if (view == GoalView.FACING_DOWN) {
            return true;
        }
        return view == GoalView.NOT_SEEN && Constants.BLOCK_SHOT_WHEN_GOAL_NOT_SEEN;
    }

    private Sighting recentSighting(String shortName) {
        Sighting sighting = latestByCluster.get(shortName);
        if (sighting == null || !sighting.isStrongEnough() || sighting.ageMs() > VIEW_MEMORY_MS) {
            return null;
        }
        return sighting;
    }

    private static Sighting pickTarget(Sighting first, Sighting second) {
        if (first == null) {
            return second;
        }
        if (second == null) {
            return first;
        }

        long deltaMs = (first.observedNanoTime - second.observedNanoTime) / 1_000_000L;
        if (deltaMs > RECENCY_PREFERENCE_MS) {
            return first;
        }
        if (-deltaMs > RECENCY_PREFERENCE_MS) {
            return second;
        }
        if (first.percentClusterFound != second.percentClusterFound) {
            return first.percentClusterFound > second.percentClusterFound ? first : second;
        }
        return first.robotDistance <= second.robotDistance ? first : second;
    }

    public Sighting usableSightingSince(String shortName, long sinceNanoTime) {
        Sighting sighting = usableSighting(shortName);
        if (sighting == null || sighting.observedNanoTime <= sinceNanoTime) {
            return null;
        }
        return sighting;
    }

    public GoalView goalView(String shortName) {
        Sighting own = recentSighting(shortName);
        String partner = partnerOf(shortName);
        Sighting other = partner == null ? null : recentSighting(partner);
        if (own == null && other == null) {
            return GoalView.NOT_SEEN;
        }
        boolean partnerDecides = own == null
                || (other != null && other.observedNanoTime > own.observedNanoTime
                && other.isFacingAway() == own.isFacingAway());
        if (partnerDecides) {
            return other.isFacingAway() ? GoalView.OPEN : GoalView.FACING_DOWN;
        }
        return own.isFacingAway() ? GoalView.FACING_DOWN : GoalView.OPEN;
    }

    public static String partnerOf(String shortName) {
        if (CLUSTER_RED_SCORING.equals(shortName)) {
            return CLUSTER_RED_AUDIENCE;
        }
        if (CLUSTER_RED_AUDIENCE.equals(shortName)) {
            return CLUSTER_RED_SCORING;
        }
        if (CLUSTER_BLUE_SCORING.equals(shortName)) {
            return CLUSTER_BLUE_AUDIENCE;
        }
        if (CLUSTER_BLUE_AUDIENCE.equals(shortName)) {
            return CLUSTER_BLUE_SCORING;
        }
        return null;
    }

    public Sighting latest(String shortName) {
        return latestByCluster.get(shortName);
    }

    public String candidateSummary(Alliance alliance) {
        return describeCandidate(alliance.firstCluster) + "   |   " + describeCandidate(alliance.secondCluster);
    }

    public String cameraState() {
        if (visionPortal == null) {
            return "NO CAMERA";
        }
        try {
            return String.format(Locale.US, "%s  %.1f FPS  %s",
                    visionPortal.getCameraState(), visionPortal.getFps(), controlNote);
        } catch (Exception e) {
            return "state unavailable";
        }
    }

    public long updateCount() {
        return updateCount;
    }

    public long clusterFrameCount() {
        return clusterFrameCount;
    }

    public void close() {
        if (visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception e) {
                fault = "close failed: " + e.getClass().getSimpleName();
            }
            visionPortal = null;
        }
        aprilTag = null;
    }

    private Sighting usableSighting(String shortName) {
        Sighting sighting = latestByCluster.get(shortName);
        if (sighting == null || !sighting.isUsable()) {
            return null;
        }
        return sighting;
    }

    private String describeCandidate(String shortName) {
        Sighting sighting = latestByCluster.get(shortName);
        if (sighting == null) {
            return shortName + " never seen";
        }
        String flag = "";
        if (!sighting.isFresh()) {
            flag = " STALE";
        } else if (!sighting.isStrongEnough()) {
            flag = String.format(Locale.US, " WEAK<%d%%", MIN_PERCENT_CLUSTER_FOUND);
        } else if (!sighting.isSteady()) {
            flag = " TURNING";
        }
        return String.format(Locale.US, "%s %d%% %.0fin %+.1fdeg %dms%s", shortName, sighting.percentClusterFound,
                sighting.robotDistance, sighting.robotBearing, sighting.ageMs(), flag);
    }
}
