package org.firstinspires.ftc.teamcode.robot.drive;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.pedro.HoldTuning;

/** Combine robot-relative commands with Pedro feedback before sending a single wheel update. */
public final class ActiveHold {
    private final Foresight pedro = new Foresight(HoldTuning.foresight());
    private Pose target;
    private boolean translating, turning;
    private boolean settlingPosition, settlingHeading;

    public void reset() {
        target = null;
        translating = turning = settlingPosition = settlingHeading = false;
        pedro.reset();
    }

    public Pose target() {
        return target;
    }

    public DrivePowers update(Drivetrain drive, MotionState state, DrivePowers request,
                              double powerLimit, double dt) {
        Pose p = state.pose();
        Velocity v = state.velocity();
        if (target == null) {
            target = p;
        }

        double f = request.forward();
        double s = request.strafe();
        double magnitude = Math.hypot(f, s);
        boolean move = magnitude > 0;
        boolean turn = request.turn() != 0;

        // Capture the release point immediately. Keep the other axis locked independently.
        double dx = target.x() - p.x();
        double dy = target.y() - p.y();
        if (move != translating) {
            dx = dy = 0;
            settlingPosition = false;
        }
        double vx = v.vx;
        double vy = v.vy;
        double driftSpeed = Math.hypot(vx, vy);
        if (move) {
            // Slide the target along the requested field line, retaining only cross-track error.
            double cos = Math.cos(p.heading());
            double sin = Math.sin(p.heading());
            double ux = (f * cos - s * sin) / magnitude;
            double uy = (f * sin + s * cos) / magnitude;
            double along = dx * ux + dy * uy;
            dx -= along * ux;
            dy -= along * uy;
            driftSpeed = Math.abs(vy * ux - vx * uy);

            // Pedro brakes residual motion only. A head-on push creates a speed deficit,
            // without accumulating a distance debt when the robot is blocked.
            double speed = magnitude * magnitude /
                    Math.hypot(f / HoldTuning.FORWARD_IPS, s / HoldTuning.STRAFE_IPS);
            vx -= speed * ux;
            vy -= speed * uy;
        }

        // After a large shove keep damping motion, then lock where the robot settles.
        if (settlingPosition || Math.hypot(dx, dy) >= HoldTuning.REANCHOR_INCHES) {
            dx = dy = 0;
            settlingPosition = driftSpeed > 1.0;
        }
        double heading = target.heading();
        double omega = v.omega;
        if (turn || turning) {
            heading = p.heading();
            settlingHeading = false;
        }
        if (turn && omega * request.turn() > 0) {
            omega = 0; // Allow the requested spin, damp rotation in the opposite direction.
        }
        double angle = heading - p.heading();
        if (settlingHeading || Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle)))
                >= HoldTuning.REANCHOR_RADIANS) {
            heading = p.heading();
            settlingHeading = Math.abs(omega) > Math.toRadians(5);
        }
        translating = move;
        turning = turn;
        target = new Pose(p.x() + dx, p.y() + dy, heading);
        MotionState residual = MotionState.ofVelocity(p, new Velocity(vx, vy, omega));
        DrivePowers correction = pedro.calculateHold(drive, target, residual, true, dt);
        correction = limit(correction.forward(), correction.strafe(), correction.turn(),
                HoldTuning.MAX_CORRECTION_POWER);
        return limit(f + correction.forward(), s + correction.strafe(),
                request.turn() + correction.turn(), powerLimit);
    }

    private static DrivePowers limit(double f, double s, double t, double cap) {
        double peak = Math.abs(f) + Math.abs(s) + Math.abs(t);
        double scale = peak > cap ? cap / peak : 1.0;
        return new DrivePowers(f * scale, s * scale, t * scale);
    }
}
