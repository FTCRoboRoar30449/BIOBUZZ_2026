package org.firstinspires.ftc.teamcode.calibration;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.field.RedStations;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;

/** Robot-center poses in the 144-inch Pedro field, including the ten-mat setup. */
final class ShotRoute {
    final ShotPlanner.Alliance alliance;
    final ShotPlanner.Target side;
    final Pose start;
    final Pose[] stops;
    final boolean practice, fixed;
    final boolean guided;
    final int fixedNumber;
    final double targetX, targetY;
    static final double INTAKE_LEFT_IN = 192.0 / 25.4;
    static final double WALL_TO_CENTER_IN = 291.75 / 25.4;
    private static final double PIVOT_Y = 24;
    private long stillSince = -1;

    // Measured Pedro robot center. No wall or intake offsets apply at this station.
    ShotRoute(boolean blue) {
        this(blue, 1);
    }

    // Fixed routes expose one pose only, even when selected from the full Red list.
    ShotRoute(boolean blue, int number) {
        if (number < 1 || number > (blue ? 2 : RedStations.size())) throw new IllegalArgumentException("Unknown fixed station");
        fixedNumber = number;
        guided = false;
        fixed = true;
        practice = true;
        alliance = blue ? ShotPlanner.Alliance.BLUE : ShotPlanner.Alliance.RED;
        side = ShotPlanner.Target.AUDIENCE_SIDE;
        start = RedStations.pose(number);
        stops = new Pose[] { start };
        ShotPlanner planner = new ShotPlanner(alliance);
        targetX = planner.goalX(side);
        targetY = planner.goalY(side);
    }

    // Separate from the wall-starting ten-mat route. The first pose is
    // physically set by the driver before INIT. Every leg keeps +Y forward.
    static ShotRoute redDrive() {
        Pose[] stops = new Pose[RedStations.size()];
        for (int i=0; i<stops.length; i++) stops[i]=RedStations.pose(i+1);
        return new ShotRoute(stops);
    }

    private ShotRoute(Pose[] points) {
        guided = practice = true;
        fixed = false;
        fixedNumber = 0;
        alliance = ShotPlanner.Alliance.RED;
        side = ShotPlanner.Target.AUDIENCE_SIDE;
        stops = points;
        start = stops[0];
        ShotPlanner planner = new ShotPlanner(alliance);
        targetX = planner.goalX(side);
        targetY = planner.goalY(side);
    }

    ShotRoute(boolean blue, boolean scoring, double startX, double startY) {
        guided = false;
        fixedNumber = 0;
        alliance = blue ? ShotPlanner.Alliance.BLUE : ShotPlanner.Alliance.RED;
        side = scoring ? ShotPlanner.Target.SCORING_SIDE : ShotPlanner.Target.AUDIENCE_SIDE;
        double heading = scoring ? -Math.PI / 2 : Math.PI / 2;
        start = new Pose(startX, startY, heading);
        ShotPlanner planner = new ShotPlanner(alliance);
        double center = planner.goalX(side);
        fixed = false;
        practice = false;
        targetX = center;
        targetY = planner.goalY(side);
        double[][] points = {
                {-12, 22}, {-15, 30}, {0, 32}, {15, 30}, {12, 22}, {0, 24}, {0, 17}
        };
        stops = new Pose[points.length];
        for (int i = 0; i < points.length; i++) {
            double[] p = points[i];
            stops[i] = new Pose(center + (blue ? -p[0] : p[0]), scoring ? 144 - p[1] : p[1], heading);
        }
    }

    ShotRoute(boolean blue, double intakeLeft, double wallToCenter) {
        guided = false;
        fixedNumber = 0;
        fixed = false;
        practice = true;
        alliance = blue ? ShotPlanner.Alliance.BLUE : ShotPlanner.Alliance.RED;
        side = ShotPlanner.Target.AUDIENCE_SIDE;
        // Left end of the rear intake at X=48, rear against the Y=0 wall, facing +Y.
        start = new Pose(48 + intakeLeft, wallToCenter, Math.PI / 2);
        ShotPlanner planner = new ShotPlanner(alliance);
        targetX = planner.goalX(side);
        targetY = planner.goalY(side);
        // Stay on the two complete rows. No drive or turn under the Hive.
        // Two passes at different ranges, then repeat headings from both directions.
        double lat = ShooterRed.AXIS_LAT;
        double sign = blue ? -1 : 1;
        stops = new Pose[] {
                new Pose(start.x(), 24, start.heading()),
                straight(-16 * sign, 27), straight(-lat * sign, 29),
                straight(lat * sign, 29), straight(16 * sign, 27),
                straight(15 * sign, 23), straight(10 * sign, 19),
                straight(0, 18), straight(-11 * sign, 21),
                turn(0), turn(45), turn(90), turn(45),
                turn(0), turn(-45), turn(-90), turn(-45), turn(0)
        };
    }

    private Pose straight(double dx, double y) {
        return new Pose(targetX + dx, y, Math.PI / 2);
    }

    private Pose turn(double turret) {
        // Aim the midpoint of the two pivots. At +/-90 both lanes are collinear.
        double t = Math.toRadians(turret);
        double yaw = Math.PI / 2 + t - Math.asin(ShooterRed.AXIS_FWD * Math.sin(t) / (targetY - PIVOT_Y));
        return new Pose(targetX, PIVOT_Y, yaw);
    }

    // The launch corridor is the only exception to the 14.25 in swept CAD radius.
    // Keep the body straight until it clears the wall. All turns are near Y=24.
    boolean inside(Pose p) {
        if (!Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading())) return false;
        if (!practice) return true;
        if (fixed) return near(p, start, 1.25, 3);
        if (guided) return p.x() >= 40 && p.x() <= 86.5 && p.y() >= 16.5 && p.y() <= 31.5
                && Math.abs(ShotPlanner.wrap180(Math.toDegrees(p.heading()) - 90)) <= 10;
        if (p.x() < 40 || p.x() > 103 || p.y() > 31.5) return false;
        if (p.y() >= 16) return true;
        return p.y() >= start.y() - .5 && Math.abs(p.x() - start.x()) <= 1.5
                && Math.abs(ShotPlanner.wrap180(Math.toDegrees(p.heading()) - 90)) <= 4;
    }

    // A brake leaves both endpoints intact. RB retries the destination and
    // LB goes back to the departure point, even on a reverse leg.
    int destination(Phase phase, int station, int from, boolean next) {
        if (!guided || station < 0 || station >= stops.length) return -1;
        if (phase == Phase.STOPPED && from >= 0 && from < stops.length
                && Math.abs(station - from) == 1) return next ? station : from;
        if (phase != Phase.READY || from >= 0) return -1;
        int target = station + (next ? 1 : -1);
        return target >= 0 && target < stops.length ? target : -1;
    }

    boolean onLeg(Pose p, int from, int to) {
        if (!guided || !inside(p) || from < 0 || to < 0 || from >= stops.length
                || to >= stops.length || Math.abs(from - to) != 1) return false;
        Pose a = stops[from], b = stops[to];
        double dx = b.x() - a.x(), dy = b.y() - a.y();
        double progress = ((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / (dx*dx + dy*dy);
        progress = Math.max(0, Math.min(1, progress));
        return Math.hypot(p.x() - a.x() - progress*dx, p.y() - a.y() - progress*dy) <= 2.5;
    }

    // Require progress toward the commanded stop, not just encoder noise or drift.
    private double previousRange;
    private long progressTime;
    static final double CRUISE_LIMIT = .30;
    // Pedro 3.0.2 requests about .752 at this path fraction on the 12-inch strafe.
    static final double STRAFE_START_LIMIT = .61;
    static final double MAX_WHEEL_POWER = .75;

    static DrivePowers limitDrivePower(DrivePowers input) {
        // Largest absolute mecanum wheel sum, including heading correction.
        double peak = Math.abs(input.forward()) + Math.abs(input.strafe()) + Math.abs(input.turn());
        if (!Double.isFinite(peak)) return DrivePowers.zero();
        if (peak <= MAX_WHEEL_POWER) return input;
        double scale = MAX_WHEEL_POWER / peak;
        return new DrivePowers(input.forward() * scale, input.strafe() * scale, input.turn() * scale);
    }

    private Pose strafeStart;
    private long strafeStartMs;

    void startLeg(Pose pose, int to, long now) {
        previousRange = rangeTo(pose, to);
        progressTime = now;
        // Only long lateral starts. Short retries and forward/backward legs keep cruise speed.
        strafeStart = guided && Math.abs(stops[to].x() - pose.x()) >= 5
                && Math.abs(stops[to].y() - pose.y()) <= 1.25 ? pose : null;
        strafeStartMs = now;
    }

    // Pedro path speed fraction, not direct wheel power. Never restart on a stall.
    double travelLimit(Pose pose, long now) {
        if (strafeStart == null) return CRUISE_LIMIT;
        if (now >= strafeStartMs && now - strafeStartMs < 300
                && Math.hypot(pose.x() - strafeStart.x(), pose.y() - strafeStart.y()) < .25)
            return STRAFE_START_LIMIT;
        strafeStart = null;
        return CRUISE_LIMIT;
    }

    double rangeTo(Pose pose, int to) {
        return Math.hypot(pose.x() - stops[to].x(), pose.y() - stops[to].y());
    }

    boolean stalled(Pose pose, int to, long now) {
        double range = rangeTo(pose, to);
        if (range <= 1.25 || range <= previousRange - .25) {
            previousRange = range;
            progressTime = now;
        }
        return now - progressTime >= 850;
    }

    static boolean reachable(ShotPlanner.Shot s, double limit) {
        return s.valid && Math.abs(s.turretDeg) <= Math.min(105, limit)
                && s.rpm > 0 && s.rpm <= 6500 && s.hoodDeg >= 55 && s.hoodDeg <= 80;
    }

    static boolean near(Pose here, Pose target, double inches, double degrees) {
        return Math.hypot(here.x() - target.x(), here.y() - target.y()) <= inches
                && Math.abs(ShotPlanner.wrap180(Math.toDegrees(here.heading() - target.heading()))) <= degrees;
    }

    boolean settled(int stop, Pose pose, boolean stopped, long now) {
        // STOPPED has no selected stop before RB. The fixed station still
        // has a known pose, so retain the normal position and stillness gate.
        if (fixed && stop == -1) stop = 0;
        if (!stopped || stop < 0 || stop >= stops.length || !near(pose, stops[stop], 1.25, 3)) {
            stillSince = -1;
            return false;
        }
        if (stillSince < 0) stillSince = now;
        return now - stillSince >= 350;
    }

    void reset() { stillSince = -1; }

    int stationNumber(int index) { return fixed ? fixedNumber : index + 1; }

    boolean manualShots() { return fixed || guided; }

    boolean hasShotLoad(Phase phase, ShotPlanner.Ball lane, int declared, boolean counted) {
        if (phase == Phase.CHUTE)
            return manualShots() && (declared == 1 || (lane == ShotPlanner.Ball.POLLEN && declared == 4));
        return phase == Phase.READY && counted;
    }

    boolean driveEnabled(Phase phase) { return guided ? phase == Phase.TRAVEL : !fixed; }

    enum Result { PENDING, HIT, MISS, HIGH, LOW, LEFT, RIGHT, VOLLEY, NO_FEED, ABORTED, TIMEOUT, FAILED }
    enum Phase { STOPPED, TRAVEL, READY, CHUTE, FIRING, GRADE }

    boolean canReverse(Phase phase) {
        return manualShots() && (phase == Phase.STOPPED || phase == Phase.READY || phase == Phase.GRADE);
    }

    boolean intakeHeld(int held) {
        return manualShots() ? held == X : (held & Y) != 0;
    }

    // Only one new button per result. A held fire button can never grade a shot.
    static final int X = 1, Y = 2, UP = 4, DOWN = 8, LEFT = 16, RIGHT = 32, BACK = 64;
    static Result grade(int button) {
        switch (button) {
            case X: return Result.HIT;
            case Y: return Result.MISS;
            case UP: return Result.HIGH;
            case DOWN: return Result.LOW;
            case LEFT: return Result.LEFT;
            case RIGHT: return Result.RIGHT;
            case BACK: return Result.NO_FEED;
            default: return null;
        }
    }
}
