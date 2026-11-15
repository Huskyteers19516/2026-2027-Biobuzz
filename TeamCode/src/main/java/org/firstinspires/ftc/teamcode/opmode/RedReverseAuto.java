package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "Red Low - Wait 7 Reverse Up Shoot Park", group = "Auto")
public class RedReverseAuto extends MatchAuto {

    public static double WAIT_SECONDS = 7.0;
    public static double PARK_AT_SECONDS = 20.0;

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(171).waitFirst(WAIT_SECONDS).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));
        return steps;
    }

    @Override
    double parkAtSeconds() {
        return PARK_AT_SECONDS;
    }

    @Override
    Pose[] parkRoute(Pose here) {
        double heading = FieldPoints.TOP_SHOOT.heading();
        List<Pose> points = new ArrayList<>();
        if (here.y() < FieldPoints.UP_RACK_ENTRY.y()) {
            points.add(FieldPoints.UP_RACK_ENTRY);
        }
        if (here.y() < FieldPoints.UP_RACK_EXIT.y()) {
            points.add(FieldPoints.UP_RACK_EXIT);
        }
        points.add(FieldPoints.TOP_PARK_VIA_1);
        points.add(FieldPoints.TOP_PARK_VIA_2);
        points.add(new Pose(FieldPoints.LOW_PARK.x(), FieldPoints.LOW_PARK.y(), heading));
        return points.toArray(new Pose[0]);
    }

    @Override
    GoalScanner.Alliance defaultAlliance() {
        return GoalScanner.Alliance.RED;
    }
}
