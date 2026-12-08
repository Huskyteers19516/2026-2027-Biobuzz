package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmode.autolib.Spot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;

@Configurable
@Autonomous(name = "Match Auto - Ball Hunt", group = "Auto")
public class BallHuntAuto extends MatchAuto {

    public static double HUNT_SECONDS = 6.0;
    public static double HUNT_STOP_AT_SECONDS = 17.0;
    public static int HUNT_MAX_BALLS = 4;
    public static double BALL_TIMEOUT_SECONDS = 2.5;
    public static double REACHED_INCHES = 1.5;
    public static double SAME_BALL_INCHES = 5.0;
    public static double TRACK_INCHES = 8.0;
    public static double ZONE_MAX_X = 40.0;
    public static double ZONE_MAX_Y = 34.0;
    public static double ROBOT_MARGIN_INCHES = 9.5;
    public static double OUTSIDE_ABORT_INCHES = 6.0;
    public static double MAX_FORWARD_POWER = 0.35;
    public static double MIN_FORWARD_POWER = 0.16;
    public static double MAX_TURN_POWER = 0.35;
    public static double SEARCH_TURN_POWER = 0.18;
    public static double SEARCH_DEGREES = 35.0;
    public static double BLIND_AFTER_SECONDS = 2.0;
    public static double NOTHING_LEFT_SECONDS = 1.2;
    public static double RETURN_TIMEOUT_SECONDS = 3.0;
    public static double PARK_AT_SECONDS = 24.0;

    private RdBallCamera ballCamera;
    private String huntNote = "not hunted yet";

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(1).feeds(PRELOAD_FEEDS));
        steps.add(path(194).intakeWhileDriving().hunt());
        steps.add(path(195).intakeWhileDriving().feeds(PICKUP_FEEDS));
        steps.add(path(72));
        return steps;
    }

    @Override
    double parkAtSeconds() {
        return PARK_AT_SECONDS;
    }

    @Override
    Pose[] parkRoute(Pose here) {
        return nearestParkRoute(here);
    }

    @Override
    void openExtras() {
        ballCamera = new RdBallCamera(hardwareMap);
    }

    @Override
    void addInitTelemetry() {
        telemetry.addData("RD ball camera", ballCamera.state());
        telemetry.addData("RD sees", "%d yellow", ballCamera.balls().size());
        if (!ballCamera.isStreaming()) {
            telemetry.addLine("!! RD NOT STREAMING - hunt will just drive to the garden point");
        }
    }

    @Override
    void closeExtras() {
        if (ballCamera != null) {
            ballCamera.close();
        }
    }

    @Override
    void runHunt(int index, int total, Step step) {
        boolean blue = alliance == GoalScanner.Alliance.BLUE;
        Pose anchor = step.to;
        List<double[]> done = new ArrayList<>();
        double[] target = null;
        boolean blindTarget = false;
        boolean blindUsed = false;
        int chased = 0;
        int searchSide = 1;
        ElapsedTime huntTimer = new ElapsedTime();
        ElapsedTime targetTimer = new ElapsedTime();
        ElapsedTime unseenTimer = new ElapsedTime();
        String ended = "time up";

        try {
            while (canKeepRunning() && huntTimer.seconds() < HUNT_SECONDS && runtime.seconds() < HUNT_STOP_AT_SECONDS) {
                intake.setPower(Constants.INTAKE_POWER);
                tick();
                Pose here = follower.pose();

                double[] inside = BallChase.clampToRobotArea(blue, new double[]{here.x(), here.y()},
                        ROBOT_MARGIN_INCHES, ZONE_MAX_X, ZONE_MAX_Y);
                if (Math.hypot(inside[0] - here.x(), inside[1] - here.y()) > OUTSIDE_ABORT_INCHES) {
                    ended = "robot left the hunt area";
                    break;
                }

                List<double[]> seen = new ArrayList<>();
                for (double[] ball : ballCamera.balls()) {
                    seen.add(BallChase.toField(here.x(), here.y(), here.heading(), ball[0], ball[1]));
                }

                if (target == null) {
                    if (chased >= HUNT_MAX_BALLS) {
                        ended = "reached the ball limit";
                        break;
                    }
                    target = BallChase.pick(blue, here.x(), here.y(), seen, done,
                            ZONE_MAX_X, ZONE_MAX_Y, SAME_BALL_INCHES);
                    if (target != null) {
                        blindTarget = false;
                        targetTimer.reset();
                    }
                } else if (!blindTarget) {
                    for (double[] ball : seen) {
                        if (Math.hypot(ball[0] - target[0], ball[1] - target[1]) < TRACK_INCHES
                                && BallChase.inZone(blue, ball, ZONE_MAX_X, ZONE_MAX_Y)) {
                            target = ball;
                            break;
                        }
                    }
                }

                if (target == null && chased == 0 && !blindUsed
                        && (!ballCamera.isStreaming() || unseenTimer.seconds() >= BLIND_AFTER_SECONDS)) {
                    Pose garden = Spot.GARDEN.pose(alliance);
                    target = new double[]{garden.x(), garden.y()};
                    blindTarget = true;
                    blindUsed = true;
                    targetTimer.reset();
                }

                if (target != null) {
                    unseenTimer.reset();
                    double[] spot = BallChase.clampToRobotArea(blue, target, ROBOT_MARGIN_INCHES, ZONE_MAX_X, ZONE_MAX_Y);
                    if (Math.hypot(spot[0] - here.x(), spot[1] - here.y()) <= REACHED_INCHES
                            || targetTimer.seconds() >= BALL_TIMEOUT_SECONDS) {
                        done.add(target);
                        chased++;
                        target = null;
                        follower.manual(0.0, 0.0, 0.0);
                    } else {
                        double[] power = BallChase.drive(here.x(), here.y(), here.heading(), spot,
                                MAX_FORWARD_POWER, MIN_FORWARD_POWER, MAX_TURN_POWER);
                        follower.manual(power[0], 0.0, power[1]);
                    }
                } else {
                    if (chased > 0 && unseenTimer.seconds() >= NOTHING_LEFT_SECONDS) {
                        ended = "no more balls in view";
                        break;
                    }
                    double wanted = anchor.heading() + searchSide * Math.toRadians(SEARCH_DEGREES);
                    double error = normalizeRadians(wanted - here.heading());
                    if (Math.abs(error) < Math.toRadians(6.0)) {
                        searchSide = -searchSide;
                    }
                    follower.manual(0.0, 0.0, Math.copySign(SEARCH_TURN_POWER, error));
                }

                addStepTelemetry(index, total, step, "ball hunt");
                telemetry.addData("RD sees", "%d yellow", seen.size());
                telemetry.addData("Target", target == null ? "searching"
                        : String.format("(%.0f, %.0f)%s", target[0], target[1], blindTarget ? " garden point, not seen" : ""));
                telemetry.addData("Balls driven to", "%d / %d", chased, HUNT_MAX_BALLS);
                telemetry.addData("Hunt time", "%.1f / %.1f s", huntTimer.seconds(), HUNT_SECONDS);
                telemetry.update();
            }
        } finally {
            follower.hold(follower.pose());
        }

        huntNote = String.format("drove to %d target%s in %.1f s%s - %s", chased, chased == 1 ? "" : "s",
                huntTimer.seconds(), blindUsed ? " (used the blind garden point)" : "", ended);
        returnTo(index, total, step, anchor);
        intake.setPower(0.0);
    }

    private void returnTo(int index, int total, Step step, Pose anchor) {
        Pose here = follower.pose();
        if (!canKeepRunning() || here.distance(anchor) < PARK_CLOSE_ENOUGH_INCHES) {
            return;
        }
        follower.follow(Paths.line(here, anchor).linear(here, anchor));
        ElapsedTime timer = new ElapsedTime();
        while (canKeepRunning() && (follower.following() || follower.isBusy())
                && timer.seconds() < RETURN_TIMEOUT_SECONDS) {
            intake.setPower(Constants.INTAKE_POWER);
            tick();
            addStepTelemetry(index, total, step, "back from hunt");
            telemetry.addData("Hunt", huntNote);
            telemetry.update();
        }
        follower.hold(anchor);
    }
}
