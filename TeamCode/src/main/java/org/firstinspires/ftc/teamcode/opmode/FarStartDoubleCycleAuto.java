package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

@Configurable
@Autonomous(name = "Far Start Double: Flower 2 + Flower 1 (park at 23 s)", group = "Auto")
public class FarStartDoubleCycleAuto extends MatchAuto {

    public static int SHOTS_AFTER_FLOWER = 3;
    public static double PARK_AT_SECONDS = 23.0;

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(181).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));
        steps.add(path(182));
        steps.add(path(32).intakeWhileDriving());
        steps.add(path(183).intakeWhileDriving().shoot(SHOTS_AFTER_FLOWER).untilEmpty());
        steps.add(path(186));
        steps.add(path(31).intakeWhileDriving());
        steps.add(path(41).intakeWhileDriving().shoot(SHOTS_AFTER_FLOWER).untilEmpty());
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
}
