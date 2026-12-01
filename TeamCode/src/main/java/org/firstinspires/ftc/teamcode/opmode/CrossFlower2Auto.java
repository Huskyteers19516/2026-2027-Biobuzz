package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

@Configurable
@Autonomous(name = "Cross F2: Shoot 3 + Flower 2 + Far Shoot + Park", group = "Auto")
public class CrossFlower2Auto extends MatchAuto {

    public static int SHOTS_AFTER_FLOWER = 3;

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(1).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));
        steps.add(path(185));
        steps.add(path(32).intakeWhileDriving());
        steps.add(path(183).intakeWhileDriving().shoot(SHOTS_AFTER_FLOWER).untilEmpty());
        steps.add(path(184));
        return steps;
    }
}
