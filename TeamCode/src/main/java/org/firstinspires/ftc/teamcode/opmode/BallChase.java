package org.firstinspires.ftc.teamcode.opmode;

import java.util.List;

public final class BallChase {

    private BallChase() {
    }

    public static double[] toField(double x, double y, double heading, double ahead, double left) {
        return new double[]{
                x + ahead * Math.cos(heading) - left * Math.sin(heading),
                y + ahead * Math.sin(heading) + left * Math.cos(heading)};
    }

    public static double[] flip(boolean blue, double x, double y) {
        return blue ? new double[]{144.0 - x, 144.0 - y} : new double[]{x, y};
    }

    public static boolean inZone(boolean blue, double[] ball, double maxX, double maxY) {
        double[] red = flip(blue, ball[0], ball[1]);
        return red[0] >= -4.0 && red[0] <= maxX && red[1] >= -4.0 && red[1] <= maxY;
    }

    public static double[] clampToRobotArea(boolean blue, double[] point, double margin, double maxX, double maxY) {
        double[] red = flip(blue, point[0], point[1]);
        double x = Math.max(margin, Math.min(maxX, red[0]));
        double y = Math.max(margin, Math.min(maxY, red[1]));
        return flip(blue, x, y);
    }

    public static double[] pick(boolean blue, double x, double y, List<double[]> balls, List<double[]> done,
                                double maxX, double maxY, double sameBallInches) {
        double[] best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (double[] ball : balls) {
            if (!inZone(blue, ball, maxX, maxY) || near(ball, done, sameBallInches)) {
                continue;
            }
            double distance = Math.hypot(ball[0] - x, ball[1] - y);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = ball;
            }
        }
        return best;
    }

    public static boolean near(double[] ball, List<double[]> others, double inches) {
        for (double[] other : others) {
            if (Math.hypot(ball[0] - other[0], ball[1] - other[1]) < inches) {
                return true;
            }
        }
        return false;
    }

    public static double[] drive(double x, double y, double heading, double[] target,
                                 double maxForward, double minForward, double maxTurn) {
        double dx = target[0] - x;
        double dy = target[1] - y;
        double distance = Math.hypot(dx, dy);
        double wanted = Math.atan2(dy, dx) - heading;
        double error = Math.atan2(Math.sin(wanted), Math.cos(wanted));
        double turn = Math.max(-maxTurn, Math.min(maxTurn, error * 1.1));
        double forward = 0.0;
        if (Math.abs(error) < Math.toRadians(25.0)) {
            forward = Math.max(minForward, Math.min(maxForward, distance * 0.04));
        }
        return new double[]{forward, turn};
    }
}
