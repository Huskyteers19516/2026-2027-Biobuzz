package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import java.util.ArrayList;
import java.util.List;

public final class MountFit {

    public static final double MIN_DISTANCE_SPREAD_INCHES = 12.0;
    private static final int ITERATIONS = 25;

    public static final class Sample {
        public final double mapDistance;
        public final double mapBearing;
        public final double cameraDistance;
        public final double cameraBearing;

        public Sample(double mapDistance, double mapBearing, double cameraDistance, double cameraBearing) {
            this.mapDistance = mapDistance;
            this.mapBearing = mapBearing;
            this.cameraDistance = cameraDistance;
            this.cameraBearing = cameraBearing;
        }

        public double bearingError() {
            return cameraBearing - mapBearing;
        }
    }

    public static final class Result {
        public final int samples;
        public final boolean sideOffsetFitted;
        public final double meanBearingError;
        public final double distanceRatio;
        public final double rmsAfterFit;
        public final double suggestedYawLeftDegrees;
        public final double suggestedLeftInches;

        Result(int samples, boolean sideOffsetFitted, double meanBearingError, double distanceRatio,
               double rmsAfterFit, double suggestedYawLeftDegrees, double suggestedLeftInches) {
            this.samples = samples;
            this.sideOffsetFitted = sideOffsetFitted;
            this.meanBearingError = meanBearingError;
            this.distanceRatio = distanceRatio;
            this.rmsAfterFit = rmsAfterFit;
            this.suggestedYawLeftDegrees = suggestedYawLeftDegrees;
            this.suggestedLeftInches = suggestedLeftInches;
        }

        public boolean passes() {
            return Math.abs(meanBearingError) <= 1.5 && Math.abs(distanceRatio - 1.0) <= 0.05;
        }
    }

    private final List<Sample> samples = new ArrayList<>();

    public void add(Sample sample) {
        samples.add(sample);
    }

    public void clear() {
        samples.clear();
    }

    public int size() {
        return samples.size();
    }

    public Result fit(double yawLeftDegrees, double leftInches, double forwardInches) {
        return fit(yawLeftDegrees, leftInches, forwardInches, true);
    }

    public double bearingErrorSpread() {
        int n = samples.size();
        if (n < 2) {
            return 0.0;
        }
        double mean = 0.0;
        for (Sample s : samples) {
            mean += s.bearingError();
        }
        mean /= n;
        double sq = 0.0;
        for (Sample s : samples) {
            sq += (s.bearingError() - mean) * (s.bearingError() - mean);
        }
        return Math.sqrt(sq / (n - 1));
    }

    public Result fit(double yawLeftDegrees, double leftInches, double forwardInches, boolean allowSideFit) {
        int n = samples.size();
        if (n == 0) {
            return null;
        }
        double meanError = 0.0;
        double ratio = 0.0;
        double minD = Double.MAX_VALUE;
        double maxD = 0.0;
        for (Sample s : samples) {
            meanError += s.bearingError();
            ratio += s.cameraDistance / s.mapDistance;
            minD = Math.min(minD, s.mapDistance);
            maxD = Math.max(maxD, s.mapDistance);
        }
        meanError /= n;
        ratio /= n;

        boolean side = allowSideFit && n >= 3 && maxD - minD >= MIN_DISTANCE_SPREAD_INCHES;
        double yaw = Math.toRadians(yawLeftDegrees);
        double dYaw = 0.0;
        double dLeft = 0.0;
        for (int iter = 0; iter < ITERATIONS; iter++) {
            double jtj00 = 0, jtj01 = 0, jtj11 = 0, jtr0 = 0, jtr1 = 0;
            for (Sample s : samples) {
                double r = residual(s, yaw, leftInches, forwardInches, dYaw, dLeft);
                double j0 = (residual(s, yaw, leftInches, forwardInches, dYaw + 1e-5, dLeft) - r) / 1e-5;
                double j1 = side ? (residual(s, yaw, leftInches, forwardInches, dYaw, dLeft + 1e-4) - r) / 1e-4 : 0.0;
                jtj00 += j0 * j0;
                jtj01 += j0 * j1;
                jtj11 += j1 * j1;
                jtr0 += j0 * r;
                jtr1 += j1 * r;
            }
            double step0;
            double step1 = 0.0;
            double det = jtj00 * jtj11 - jtj01 * jtj01;
            if (side && Math.abs(det) > 1e-12) {
                step0 = (jtj11 * jtr0 - jtj01 * jtr1) / det;
                step1 = (jtj00 * jtr1 - jtj01 * jtr0) / det;
            } else if (jtj00 > 1e-12) {
                step0 = jtr0 / jtj00;
                side = false;
            } else {
                break;
            }
            dYaw -= step0;
            dLeft -= step1;
            if (Math.abs(step0) < 1e-7 && Math.abs(step1) < 1e-5) {
                break;
            }
        }
        double sq = 0.0;
        for (Sample s : samples) {
            double r = Math.toDegrees(residual(s, yaw, leftInches, forwardInches, dYaw, dLeft));
            sq += r * r;
        }
        return new Result(n, side, meanError, ratio, Math.sqrt(sq / n),
                yawLeftDegrees + Math.toDegrees(dYaw), leftInches + dLeft);
    }

    private static double residual(Sample s, double yaw, double left, double forward, double dYaw, double dLeft) {
        double b = Math.toRadians(s.mapBearing);
        double mf = s.mapDistance * Math.cos(b) - forward;
        double ml = s.mapDistance * Math.sin(b) - (left + dLeft);
        double trueYaw = yaw + dYaw;
        double cf = mf * Math.cos(trueYaw) + ml * Math.sin(trueYaw);
        double cl = -mf * Math.sin(trueYaw) + ml * Math.cos(trueYaw);
        double rf = cf * Math.cos(yaw) - cl * Math.sin(yaw) + forward;
        double rl = cf * Math.sin(yaw) + cl * Math.cos(yaw) + left;
        double predicted = Math.atan2(rl, rf);
        double diff = predicted - Math.toRadians(s.cameraBearing);
        return Math.atan2(Math.sin(diff), Math.cos(diff));
    }
}
