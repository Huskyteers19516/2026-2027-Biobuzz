package org.firstinspires.ftc.teamtestcode.other.robot.opmode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamtestcode.other.robot.launcher.ShotZones;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

public final class GoalAim {

    public static final class Solution {
        public final String goalName;
        public final Pose goal;
        public final double heading;
        public final double distance;
        public final double entryAngleDegrees;
        public final boolean inEntryAngle;
        public final double velocity;
        public final boolean fromVision;
        public final GoalScanner.Estimate vision;

        Solution(String goalName, Pose goal, Pose robot) {
            this(goalName, goal, robot, null);
        }

        Solution(String goalName, Pose goal, Pose robot, GoalScanner.Estimate vision) {
            this.goalName = goalName;
            this.goal = goal;
            this.vision = vision;
            this.fromVision = vision != null;
            double dx = goal.x() - robot.x();
            double dy = goal.y() - robot.y();
            double aimX = fromVision ? vision.x : goal.x();
            double aimY = fromVision ? vision.y : goal.y();
            double ax = aimX - robot.x();
            double ay = aimY - robot.y();
            heading = normalizeRadians(Math.atan2(ay, ax) + Math.toRadians(Constants.SHOOTER_HEADING_OFFSET_DEGREES));
            distance = fromVision && Constants.VISION_DISTANCE_FOR_VELOCITY ? Math.hypot(ax, ay) : Math.hypot(dx, dy);
            entryAngleDegrees = Math.abs(Math.toDegrees(normalizeRadians(Math.atan2(-dy, -dx) - goal.heading())));
            inEntryAngle = entryAngleDegrees <= Constants.MAX_GOAL_ENTRY_ANGLE_DEGREES;
            velocity = velocityForDistance(distance);
        }

        public double headingError(Pose robot) {
            return normalizeRadians(heading - robot.heading());
        }

        public String summary(Pose robot) {
            return String.format("%s  dist %.1f in  turn %+.1f deg  entry %.0f deg%s%s",
                    goalName, distance, Math.toDegrees(headingError(robot)), entryAngleDegrees,
                    inEntryAngle ? "" : "  BAD ANGLE",
                    fromVision ? String.format("  CAMERA (%d frames, off map %.1f in)", vision.samples,
                            Math.hypot(vision.x - goal.x(), vision.y - goal.y())) : "  pose only");
        }
    }

    public static Solution withVision(Solution base, Pose robot, GoalScanner scanner) {
        if (base == null || robot == null || scanner == null || !scanner.isAvailable()) {
            return base;
        }
        GoalScanner.Estimate estimate = scanner.estimate(base.goalName);
        if (!visionAgrees(estimate, base.goal, robot)) {
            return base;
        }
        return new Solution(base.goalName, base.goal, robot, estimate);
    }

    public static boolean visionAgrees(GoalScanner.Estimate estimate, Pose goal, Pose robot) {
        if (!visionAgrees(estimate, goal)) {
            return false;
        }
        double mapHeading = Math.atan2(goal.y() - robot.y(), goal.x() - robot.x());
        double visionHeading = Math.atan2(estimate.y - robot.y(), estimate.x - robot.x());
        return Math.abs(Math.toDegrees(normalizeRadians(visionHeading - mapHeading)))
                <= Constants.VISION_MAX_AIM_CORRECTION_DEGREES;
    }

    public static boolean visionAgrees(GoalScanner.Estimate estimate, Pose goal) {
        return estimate != null
                && estimate.spread <= Constants.VISION_MAX_SPREAD_INCHES
                && Math.hypot(estimate.x - goal.x(), estimate.y - goal.y()) <= Constants.VISION_MAX_GOAL_DISAGREEMENT_INCHES;
    }

    private GoalAim() {
    }

    public static boolean isBlue(GoalScanner.Alliance alliance) {
        return alliance == GoalScanner.Alliance.BLUE;
    }

    public static boolean goalsConfirmed(GoalScanner.Alliance alliance) {
        return isBlue(alliance) ? FieldPointsBlue.GOALS_CONFIRMED : FieldPoints.GOALS_CONFIRMED;
    }

    public static Pose startPose(GoalScanner.Alliance alliance) {
        return isBlue(alliance) ? FieldPointsBlue.START_POSE : FieldPoints.START_POSE;
    }

    public static Pose parkPose(GoalScanner.Alliance alliance) {
        return isBlue(alliance) ? FieldPointsBlue.PARK_POSE : FieldPoints.PARK_POSE;
    }

    public static java.util.Map<String, Pose> goalPoints() {
        java.util.Map<String, Pose> points = new java.util.LinkedHashMap<String, Pose>();
        points.put(GoalScanner.CLUSTER_RED_SCORING, FieldPoints.GOAL_SCORING);
        points.put(GoalScanner.CLUSTER_RED_AUDIENCE, FieldPoints.GOAL_AUDIENCE);
        points.put(GoalScanner.CLUSTER_BLUE_SCORING, FieldPointsBlue.GOAL_SCORING);
        points.put(GoalScanner.CLUSTER_BLUE_AUDIENCE, FieldPointsBlue.GOAL_AUDIENCE);
        return points;
    }

    public static Solution solve(GoalScanner.Alliance alliance, Pose robot) {
        Solution scoring = isBlue(alliance)
                ? new Solution(GoalScanner.CLUSTER_BLUE_SCORING, FieldPointsBlue.GOAL_SCORING, robot)
                : new Solution(GoalScanner.CLUSTER_RED_SCORING, FieldPoints.GOAL_SCORING, robot);
        Solution audience = isBlue(alliance)
                ? new Solution(GoalScanner.CLUSTER_BLUE_AUDIENCE, FieldPointsBlue.GOAL_AUDIENCE, robot)
                : new Solution(GoalScanner.CLUSTER_RED_AUDIENCE, FieldPoints.GOAL_AUDIENCE, robot);
        if (scoring.inEntryAngle != audience.inEntryAngle) {
            return scoring.inEntryAngle ? scoring : audience;
        }
        return scoring.distance <= audience.distance ? scoring : audience;
    }

    public static Solution solveUp(GoalScanner.Alliance alliance, Pose robot, GoalScanner scanner) {
        Solution best = solve(alliance, robot);
        if (scanner == null || !scanner.classificationTrusted()
                || scanner.goalView(best.goalName) != GoalScanner.GoalView.FACING_DOWN) {
            return best;
        }
        String partner = GoalScanner.partnerOf(best.goalName);
        if (partner == null || scanner.goalView(partner) == GoalScanner.GoalView.FACING_DOWN) {
            return best;
        }
        Solution other = solveNamed(alliance, robot, partner);
        return other.inEntryAngle ? other : best;
    }

    public static Solution cameraCentered(Solution base, Pose robot, GoalScanner.Estimate point) {
        if (base == null || robot == null || point == null) {
            return base;
        }
        return new Solution(base.goalName, base.goal, robot, point);
    }

    public static Solution pickForAim(GoalScanner.Alliance alliance, Pose robot, GoalScanner scanner) {
        Solution best = null;
        double bestScore = Double.POSITIVE_INFINITY;
        for (String name : new String[]{alliance.firstCluster, alliance.secondCluster}) {
            Solution s = solveNamed(alliance, robot, name);
            if (scanner != null && scanner.classificationTrusted()
                    && scanner.goalView(name) == GoalScanner.GoalView.FACING_DOWN) {
                continue;
            }
            double score = Math.abs(s.headingError(robot));
            if (!s.inEntryAngle) {
                score += Math.PI;
            }
            if (scanner != null && scanner.aimEstimate(name) != null) {
                score -= Math.PI / 2.0;
            }
            if (score < bestScore) {
                bestScore = score;
                best = s;
            }
        }
        return best != null ? best : solveUp(alliance, robot, scanner);
    }

    public static Solution solveNamed(GoalScanner.Alliance alliance, Pose robot, String goalName) {
        boolean blue = isBlue(alliance);
        String audience = blue ? GoalScanner.CLUSTER_BLUE_AUDIENCE : GoalScanner.CLUSTER_RED_AUDIENCE;
        if (audience.equals(goalName)) {
            return new Solution(audience, blue ? FieldPointsBlue.GOAL_AUDIENCE : FieldPoints.GOAL_AUDIENCE, robot);
        }
        return new Solution(blue ? GoalScanner.CLUSTER_BLUE_SCORING : GoalScanner.CLUSTER_RED_SCORING,
                blue ? FieldPointsBlue.GOAL_SCORING : FieldPoints.GOAL_SCORING, robot);
    }

    public static double velocityForDistance(double inches) {
        return ShotZones.velocityForDistance(inches);
    }

    public static String shotZonesProblem() {
        return ShotZones.problem();
    }

    public static double normalizeRadians(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    public static String formatPose(Pose pose) {
        return String.format("x %.1f  y %.1f  h %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
