package org.firstinspires.ftc.teamcode.calibration;

import org.firstinspires.ftc.teamcode.robot.HoodMap;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Ball;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Shot;

/** Absolute setpoints for one lane at one stop. A neutral stick holds the last selection. */
final class ShotAdjust {
    static final int RPM_STEP = 5;
    private static final int MAX_TRIM = 300;
    private static final int MIN_RPM = 2500, MAX_RPM = 3500;
    private final Axis yaw = new Axis(), elevation = new Axis();
    private final Ball lane;
    private boolean active;
    private double turret, hood;
    private double rpmDelta;
    private double repeatRpm = Double.NaN;

    ShotAdjust(Ball lane) { this.lane = lane; }

    static boolean moving(double rightX, double leftY) {
        return Math.abs(rightX) >= .3 || Math.abs(leftY) >= .3;
    }

    boolean active() { return active; }
    double turret() { return turret; }
    double hood() { return hood; }
    int rpmDelta() { return (int) Math.round(rpmDelta); }

    void release() { yaw.sign = elevation.sign = 0; }
    void clear() { active = false; rpmDelta = 0; repeatRpm = Double.NaN; release(); }

    // Preserve the accepted settings even if the next pose sample moves slightly.
    void remember(Shot shot) {
        turret = shot.turretDeg;
        hood = shot.hoodDeg;
        repeatRpm = shot.rpm;
        active = true;
    }

    // Set the fixed Red target independently of the D-pad increment. The model
    // returns fractional RPM, so keep full precision until formatting telemetry.
    void stationTrial(Shot base, int stationNumber) {
        stationTrial(base, stationNumber, false);
    }

    void stationTrial(Shot base, int stationNumber, boolean main) {
        clear();
        if (base == null || !base.valid
                || !Double.isFinite(base.turretDeg) || !Double.isFinite(base.hoodDeg)
                || !Double.isFinite(base.rpm)) return;
        boolean nectar = lane == Ball.NECTAR;
        double presetTurret = base.turretDeg, presetHood, presetRpm;
        if (main) {
            ShotRoute station = new ShotRoute(false, stationNumber);
            Shot tuned = ShotPlanner.forTeleop(station.alliance).solve(lane, station.side,
                    station.start.x(), station.start.y(), 90);
            if (!tuned.valid) return;
            presetTurret = tuned.turretDeg;
            presetHood = tuned.hoodDeg;
            presetRpm = tuned.rpm;
        } else if (nectar) {
            // Driver-approved Red (48,24,90) Nectar, session 1797993105884, attempt 3.
            if (stationNumber == 1) {
                presetTurret = 20.14;
                presetHood = 71;
                presetRpm = 3200.30;
            } else if (stationNumber == 2) {
                // Unverified. Transfer the station 1 differences from its model, not its bearing.
                presetTurret = base.turretDeg - 8.20;
                presetHood = base.hoodDeg - 1;
                presetRpm = Math.round((base.rpm + 200.18) / RPM_STEP) * RPM_STEP;
            } else return;
        } else if (stationNumber == 1) {
            presetTurret = 28.4;
            presetHood = 72;
            presetRpm = 3245;
        } else {
            presetHood = stationNumber == 2 ? 70 : base.hoodDeg - 3;
            presetRpm = stationNumber == 2 ? 3035 : Math.round((base.rpm + 60) / RPM_STEP) * RPM_STEP;
        }
        if (presetHood < HoodMap.HOOD_MIN_DEG
                || presetHood > Math.min(HoodMap.HOOD_MAX_DEG, nectar ? HoodMap.NECTAR_MAX_DEG : HoodMap.POLLEN_MAX_DEG)
                || presetRpm < MIN_RPM || presetRpm > MAX_RPM || Math.abs(presetRpm - base.rpm) > MAX_TRIM)
            return;
        turret = presetTurret;
        hood = presetHood;
        rpmDelta = presetRpm - base.rpm;
        repeatRpm = presetRpm;
        active = true;
    }

    // Called for a single D-pad edge in READY. Do not let an RPM edit enable an invalid shot.
    boolean updateRPM(Shot base, int steps) {
        if (base == null || !base.valid || !Double.isFinite(base.rpm)
                || base.rpm < MIN_RPM || base.rpm > MAX_RPM || steps == 0) return false;
        double nextRpm = apply(base).rpm + Integer.signum(steps) * RPM_STEP;
        double next = nextRpm - base.rpm;
        if (Math.abs(next) > MAX_TRIM || base.rpm + next < MIN_RPM || base.rpm + next > MAX_RPM)
            return false;
        if (!active) {
            turret = base.turretDeg;
            hood = base.hoodDeg;
            active = true;
        }
        rpmDelta = next;
        repeatRpm = nextRpm;
        return true;
    }

    // With no valid baseline, permit a stationary servo check only.
    void update(long now, double rightX, double leftY, boolean reset, Shot base,
                double currentTurret, double limit) {
        if (reset) clear();
        if (!active && !reset && !moving(rightX, leftY)) return;
        double maxHood = Math.min(HoodMap.HOOD_MAX_DEG, lane == Ball.POLLEN
                ? HoodMap.POLLEN_MAX_DEG : HoodMap.NECTAR_MAX_DEG);
        double travel = Math.min(105, limit);
        if (!(travel > 0) || !(maxHood >= HoodMap.HOOD_MIN_DEG)) { clear(); return; }
        if (!active) {
            turret = base != null && base.valid ? base.turretDeg : (reset ? 0 : currentTurret);
            hood = base != null && base.valid ? base.hoodDeg : 65;
        }
        turret = Math.max(-travel, Math.min(travel, turret + yaw.step(now, rightX)));
        hood = Math.max(HoodMap.HOOD_MIN_DEG, Math.min(maxHood, hood + elevation.step(now, -leftY)));
        active = Double.isFinite(turret) && Double.isFinite(hood);
    }

    Shot apply(Shot base) {
        if (!active || !base.valid) return base;
        double rpm = Double.isFinite(repeatRpm) ? repeatRpm : base.rpm + rpmDelta;
        // A new solve at feed time may have crossed a table boundary after the edit.
        boolean valid = !Double.isFinite(repeatRpm) || (rpm >= MIN_RPM && rpm <= MAX_RPM
                && Math.abs(rpm - base.rpm) <= MAX_TRIM);
        return new Shot(valid, turret, hood, rpm, base.rangeIn, base.bearingDeg, base.confidencePct);
    }

    private static final class Axis {
        int sign;
        long repeatAt;
        double step(long now, double input) {
            int dir = input >= .3 ? 1 : input <= -.3 ? -1 : 0;
            if (dir == 0) { sign = 0; return 0; }
            if (dir == sign && now < repeatAt) return 0;
            // Immediate tap, then hold for fine or fast repeat. Never replay missed loop time.
            repeatAt = now + (dir != sign ? 320 : Math.abs(input) > .8 ? 40 : 125);
            sign = dir;
            return .5 * dir;
        }
    }
}
