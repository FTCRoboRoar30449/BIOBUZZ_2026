package org.firstinspires.ftc.teamcode.robot.drive;

import com.pedropathing.drivetrain.DrivePowers;

/** Field-relative manual control. Angles are counterclockwise radians from field +X. */
public final class DriveController {
    private static final double STICK_DEADBAND = 0.04;
    private final double driverForward;

    public DriveController(double driverForward) {
        this.driverForward = driverForward;
    }

    public DrivePowers command(double leftX, double leftY, double rightX, double heading) {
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
        double peak = Math.abs(forward) + Math.abs(strafe) + Math.abs(rightX);
        double scale = 1.0 / Math.max(1.0, peak);
        return new DrivePowers(forward * scale, strafe * scale, rightX * scale);
    }
}
