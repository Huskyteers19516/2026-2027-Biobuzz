package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

@Configurable
@Autonomous(name = "Straddle F1: Shoot 3 + Flower 1 + Shoot + Park", group = "Auto")
public class StraddleFlower1Auto extends MatchAuto {

    public static int SHOTS_AFTER_FLOWER = 3;

    @Override
    List<Step> route() {
        List<Step> steps = new ArrayList<>();
        steps.add(path(1).shoot(FieldPoints.SHOTS_AT_SHOOT_POSE_1));
        steps.add(path(131).intake(FieldPoints.INTAKE_SECONDS_AT_FLOWER));
        steps.add(path(141).intakeWhileDriving().shoot(SHOTS_AFTER_FLOWER).untilEmpty());
        steps.add(path(72));
        return steps;
    }
}
