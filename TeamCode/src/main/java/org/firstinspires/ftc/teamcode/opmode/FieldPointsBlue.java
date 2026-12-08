package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.math.Pose;

public class FieldPointsBlue {

    public static final boolean POINTS_CONFIRMED = true;

    public static final Pose START_POSE = new Pose(81.0, 129.0, Math.toRadians(270.0));

    public static final Pose SHOOT_POSE_1 = new Pose(84.0, 123.0, Math.toRadians(270.0));
    public static final Pose SHOOT_POSE_2 = new Pose(83.0, 34.4, Math.toRadians(90.0));

    public static final Pose LOW_START = new Pose(84.0, 10.0, Math.toRadians(90.0));
    public static final Pose LOW_SHOOT = new Pose(84.492, 20.382, Math.toRadians(90.0));
    public static final Pose LOW_PARK = new Pose(134.895, 26.674, Math.toRadians(90.0));
    public static final Pose LOW_PARK_VIA = new Pose(109.7, 23.5, Math.toRadians(90.0));

    public static final Pose REVERSE_START = new Pose(84.0, 10.0, Math.toRadians(270.0));
    public static final Pose UP_RACK_ENTRY = new Pose(79.018, 33.812, Math.toRadians(270.0));
    public static final Pose UP_RACK_EXIT = new Pose(79.018, 106.517, Math.toRadians(270.0));
    public static final Pose TOP_SHOOT = new Pose(84.0, 123.0, Math.toRadians(270.0));
    public static final Pose TOP_PARK_VIA_1 = new Pose(114.0, 114.0, Math.toRadians(270.0));
    public static final Pose TOP_PARK_VIA_2 = new Pose(114.0, 39.0, Math.toRadians(270.0));
    public static final Pose FLOWER_3_START = new Pose(17, 55, Math.toRadians(200.0));
    public static final Pose FLOWER_3_END = new Pose(19,40,Math.toRadians(150.0));
    public static final Pose FLOWER_4_START = new Pose(40.5, 127.5, Math.toRadians(60.0));
    public static final Pose FLOWER_4_END = new Pose(56.7,126.3, Math.toRadians(120));
    public static final Pose FLOWER_1_START = new Pose(126.0, 99.9, Math.toRadians(330.0));
    public static final Pose FLOWER_1_END= new Pose(126.0,84.5,Math.toRadians(30.0));
    public static final Pose FLOWER_2_START = new Pose(102.7, 14.1, Math.toRadians(240.0));
    public static final Pose FLOWER_2_END = new Pose(85.0,13.3,Math.toRadians(300.0));
    public static final Pose ANGLE_3 = new Pose(36.0,36.0,Math.toRadians(90.0));
    public static final Pose ANGLE_4 = new Pose(36.0,108.0,Math.toRadians(0.0));
    public static final Pose ANGLE_1 = new Pose(108.0,108.0,Math.toRadians(270.0));
    public static final Pose ANGLE_2 = new Pose(108.0,36.0,Math.toRadians(180.0));


    public static final Pose PARK_POSE = new Pose(131.1, 36.5, Math.toRadians(270.0));

    public static final Pose GARDEN = new Pose(133.0, 134.0, Math.toRadians(0.0));
    public static final Pose GARDEN_LOOK = new Pose(110.0, 128.0, Math.toRadians(15.0));

    public static final boolean FAR_START_CONFIRMED = true;
    public static final Pose FAR_START = LOW_START;
    public static final Pose FAR_SHOOT = LOW_SHOOT;
    public static final Pose FAR_PARK_VIA_1 = new Pose(104.0, 23.4, Math.toRadians(90.0));
    public static final Pose FAR_PARK_VIA_2 = new Pose(124.0, 25.7, Math.toRadians(90.0));
    public static final Pose FAR_PARK = new Pose(LOW_PARK.x(), LOW_PARK.y(), LOW_SHOOT.heading());

    public static final boolean GOALS_CONFIRMED = true;
    public static final Pose GOAL_SCORING = new Pose(84.75, 86.0, Math.toRadians(90.0));
    public static final Pose GOAL_AUDIENCE = new Pose(84.75, 58.0, Math.toRadians(270.0));

    public static final boolean PARK_ROUTE_CONFIRMED = true;
    public static final Pose RACK_AROUND_1 = new Pose(114.0, 114.0, Math.toRadians(270.0));
    public static final Pose RACK_AROUND_2 = new Pose(114.0, 39.0, Math.toRadians(270.0));
    public static final Pose UNDER_RACK_CONTROL_POINT_1 = new Pose(79.018, 106.517, Math.toRadians(270.0));
    public static final Pose UNDER_RACK_CONTROL_POINT_2 = new Pose(79.018, 33.812, Math.toRadians(270.0));

    public static final Pose FLOWER_1 = FieldPoints.flowerPose(FLOWER_1_START, FLOWER_1_END);
    public static final Pose FLOWER_2 = FieldPoints.flowerPose(FLOWER_2_START, FLOWER_2_END);
    public static final Pose FLOWER_3 = FieldPoints.flowerPose(FLOWER_3_START, FLOWER_3_END);
    public static final Pose FLOWER_4 = FieldPoints.flowerPose(FLOWER_4_START, FLOWER_4_END);
}
