package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "Blue Low - Wait 10 Shoot Park", group = "Auto")
public class BlueLowAuto extends MatchAuto {

    public static double WAIT_SECONDS = 10.0;

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(161).waitFirst(WAIT_SECONDS).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));
        steps.add(path(162));
        return steps;
    }

    @Override
    GoalScanner.Alliance defaultAlliance() {
        return GoalScanner.Alliance.BLUE;
    }
}
