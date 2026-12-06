package org.firstinspires.ftc.teamtestcode.other.robot.launcher;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.Range;

@Configurable
public final class RangeShot {

    public static double ANCHOR_INCHES = 47.0;
    public static double ANCHOR_VELOCITY = 1050.0;
    public static double TICKS_PER_INCH = 6.0;
    public static double FAR_TICKS_PER_INCH = 2.0;
    public static double MIN_INCHES = 40.0;
    public static double MAX_INCHES = 60.0;
    public static double DEADBAND_TICKS = 15.0;

    private RangeShot() {
    }

    public static double velocityFor(double inches) {
        if (Double.isNaN(inches) || Double.isInfinite(inches)) {
            return ANCHOR_VELOCITY;
        }
        double d = Range.clip(inches, MIN_INCHES, MAX_INCHES);
        double slope = d > ANCHOR_INCHES ? FAR_TICKS_PER_INCH : TICKS_PER_INCH;
        return Range.clip(ANCHOR_VELOCITY + slope * (d - ANCHOR_INCHES),
                Launcher.MIN_TARGET_VELOCITY, Launcher.MAX_TARGET_VELOCITY);
    }

    public static boolean outOfRange(double inches) {
        return !(inches >= MIN_INCHES && inches <= MAX_INCHES);
    }
}
