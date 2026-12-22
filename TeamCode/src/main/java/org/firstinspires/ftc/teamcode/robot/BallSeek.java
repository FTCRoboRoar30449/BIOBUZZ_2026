package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import java.util.List;
import java.util.Locale;

/** Tracks one field point for the rear roller. Distances in inches, times in monotonic ms. */
public final class BallSeek {
    public static final double MAX_POWER = 0.55;
    private static final double MATCH_IN = 6, MAX_RANGE_IN = 60, ARRIVAL_IN = 1;
    private static final long FRAME_MS = 250;
    private double x, y;
    private BallDetector.BallType type;
    private long lastFrame;
    private boolean locked;
    private String state = "searching";

    public void reset(String reason) {
        type = null;
        locked = false;
        lastFrame = 0;
        state = reason;
    }

    // Keep the heading, translating the centre so the rear roller reaches the ball.
    static Pose approach(Pose here, double x, double y) {
        double back = RobotHardware.INTAKE_BEHIND_IN;
        return new Pose(x + back * Math.cos(here.heading()),
                        y + back * Math.sin(here.heading()), here.heading());
    }

    private static double forward(Pose here, double x, double y) {
        return (x - here.x()) * Math.cos(here.heading()) + (y - here.y()) * Math.sin(here.heading());
    }

    public Pose target(Pose here, List<BallDetector.Detection> detections,
                       int alliance, boolean allowNectar, long now) {
        BallDetector.BallType nectar = alliance == 2 ? BallDetector.BallType.NECTAR_RED
                                                    : BallDetector.BallType.NECTAR_BLUE;
        if (type != null && !allowNectar && type != BallDetector.BallType.POLLEN) reset("nectar full");
        if (type != null) {
            // The rear camera loses sight just before contact. Finish only a short
            // known approach using odometry. Never coast indefinitely on stale data.
            double gap = Math.hypot(x - here.x(), y - here.y()) - RobotHardware.INTAKE_BEHIND_IN;
            if (now - lastFrame > (locked && gap < 11 ? 750 : 300)) reset("lost");
        }
        BallDetector.Detection best = null;
        double score = Double.POSITIVE_INFINITY;
        for (BallDetector.Detection d : detections) {
            if (d.type != BallDetector.BallType.POLLEN && (!allowNectar || d.type != nectar)) continue;
            if (d.frameMs <= lastFrame || now - d.frameMs > FRAME_MS || d.frameMs > now) continue;
            if (!(d.fieldX >= 0 && d.fieldX <= 144 && d.fieldY >= 0 && d.fieldY <= 144)) continue;
            double distance = Math.hypot(d.fieldX - here.x(), d.fieldY - here.y());
            if (distance > MAX_RANGE_IN || forward(here,d.fieldX,d.fieldY) > -RobotHardware.INTAKE_BEHIND_IN) continue;
            double error = type == null ? distance : Math.hypot(d.fieldX - x, d.fieldY - y);
            if (type != null && (d.type != type || error > MATCH_IN)) continue;
            if (error < score) { best = d; score = error; }
        }
        if (best != null) {
            locked = type != null;
            x = locked ? 0.65 * x + 0.35 * best.fieldX : best.fieldX;
            y = locked ? 0.65 * y + 0.35 * best.fieldY : best.fieldY;
            type = best.type;
            lastFrame = best.frameMs;
            state = locked ? "tracking" : "confirming";
        }
        if (!locked) return null;
        Pose to = approach(here, x, y);
        if (forward(here, to.x(), to.y()) > 0 ||
                Math.hypot(to.x() - here.x(), to.y() - here.y()) <= ARRIVAL_IN) {
            reset("at roller");
            return null;
        }
        if (best == null && now - lastFrame > FRAME_MS) state = "finishing";
        return to;
    }

    public static DrivePowers command(Pose here, Pose to, double limit) {
        double f = forward(here, to.x(), to.y());
        double s = -(to.x() - here.x()) * Math.sin(here.heading())
                + (to.y() - here.y()) * Math.cos(here.heading());
        double distance = Math.hypot(f, s);
        if (!Double.isFinite(distance) || distance <= ARRIVAL_IN) return DrivePowers.zero();
        double power = Math.min(limit, Math.min(MAX_POWER, 0.12 + distance * 0.025));
        double scale = power / (Math.abs(f) + Math.abs(s));
        return new DrivePowers(f * scale, s * scale, 0);
    }

    public String status(long now) {
        if (type == null) return state;
        return String.format(Locale.US, "%s %s (%.1f,%.1f) age %d ms", state, type, x, y, now - lastFrame);
    }
}
