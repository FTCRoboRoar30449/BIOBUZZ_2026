package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;

/** Field-relative manual control. Angles are counterclockwise radians from field +X. */
public final class DriveController {
    private static final double PRECISION_POWER = 0.30;
    private static final double STICK_DEADBAND = 0.04;
    private double driverForward;

    public DriveController(double driverForward) {
        this.driverForward = driverForward;
    }

    public void resetForward(double heading) {
        driverForward = heading;
    }

    public static double powerLimit(double leftTrigger) {
        return 1.0 - (1.0 - PRECISION_POWER) * leftTrigger;
    }

    public DrivePowers command(double leftX, double leftY, double rightX,
                               double leftTrigger, double heading) {
        if (Math.hypot(leftX, leftY) < STICK_DEADBAND) {
            leftX = leftY = 0;
        }
        if (Math.abs(rightX) < STICK_DEADBAND) {
            rightX = 0;
        }
        double angle = heading - driverForward;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double forward = -leftY * cos - leftX * sin;
        double strafe = leftY * sin - leftX * cos;

        // The largest absolute mecanum wheel command is |forward| + |strafe| + |turn|.
        // Normalize first so a diagonal or simultaneous turn also respects the LT cap.
        double peak = Math.abs(forward) + Math.abs(strafe) + Math.abs(rightX);
        double scale = powerLimit(leftTrigger) / Math.max(1.0, peak);
        return new DrivePowers(forward * scale, strafe * scale, rightX * scale);
    }
}
