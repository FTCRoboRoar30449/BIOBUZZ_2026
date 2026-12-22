package org.firstinspires.ftc.teamcode.robot.vision;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.robot.hardware.RobotHardware;

public final class BallSeek {

    private BallSeek() {}

    public static double APPROACH_OFFSET_IN = 0.0;

    public static double MIN_TRAVEL_IN = 3.0;

    // Degenerate bearing guard: a ball this close to the robot centre
    // gives no usable approach direction.
    public static double MIN_BEARING_IN = 2.0;

    // Face the ball, then stand off along that bearing so the intake,
    // which sits INTAKE_BEHIND_IN behind the centre, lands on it.
    public static Pose approach(Pose here, BallDetector.Detection d) {
        double h = Math.atan2(d.fieldY - here.y(), d.fieldX - here.x());
        double back = RobotHardware.INTAKE_BEHIND_IN + APPROACH_OFFSET_IN;
        return new Pose(d.fieldX + back * Math.cos(h),
                        d.fieldY + back * Math.sin(h), h);
    }

    public static Pose targetFor(Pose here, BallDetector.Detection d) {
        if (d == null || Double.isNaN(d.fieldX) || Double.isNaN(d.fieldY)) return null;
        if (Math.hypot(d.fieldX - here.x(), d.fieldY - here.y()) < MIN_BEARING_IN) return null;
        Pose to = approach(here, d);
        if (Math.hypot(to.x() - here.x(), to.y() - here.y()) < MIN_TRAVEL_IN) return null;
        return to;
    }
}
