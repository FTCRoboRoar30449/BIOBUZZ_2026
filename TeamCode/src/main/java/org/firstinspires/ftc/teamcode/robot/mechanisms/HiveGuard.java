package org.firstinspires.ftc.teamcode.robot.mechanisms;

import org.firstinspires.ftc.teamcode.robot.shooter.ShooterAdapter;

/** Hardware-independent checks. Keep geometric solutions intact for diagnostics. */
final class HiveGuard {
    static boolean reachable(ShooterAdapter.FirePlan p, double limit) {
        if (p == null || !p.valid || !(limit > 0) || !Double.isFinite(limit)) return false;
        if (p.mode == ShooterAdapter.FireMode.SIMULTANEOUS)
            return Math.abs(p.sharedTurretDeg) <= limit;
        // A sequential volley must be able to complete both loaded lanes.
        return (p.pollen.valid || p.nectar.valid)
                && (!p.pollen.valid || Math.abs(p.pollen.turretDeg) <= limit)
                && (!p.nectar.valid || Math.abs(p.nectar.turretDeg) <= limit);
    }

    static boolean atSpeed(double actual, double target, double fraction) {
        return Double.isFinite(actual) && Double.isFinite(target) && target > 0
                && fraction > 0 && actual >= target * fraction;
    }

    private long steadySince = -1, readySince = -1;
    private int lanes;

    void reset() {
        steadySince = readySince = -1;
        lanes = 0;
    }

    String hold(long now, int selected, boolean moving, boolean settled,
                boolean pollenReady, boolean nectarReady, long steadyMs, long readyMs) {
        if (selected < 1 || selected > 3) { reset(); return "No active lane"; }
        if (moving || now < steadySince) reset();
        if (moving) return "Stop drive";
        if (steadySince < 0) steadySince = now;
        if (selected != lanes || !settled || now < readySince) readySince = -1;
        lanes = selected;
        String why = !settled ? "Waiting for turret"
                : (selected & 1) != 0 && !pollenReady ? "Waiting for pollen RPM"
                : (selected & 2) != 0 && !nectarReady ? "Waiting for nectar RPM" : null;
        if (why != null) { readySince = -1; return why; }
        if (readySince < 0) readySince = now;
        if (now - steadySince < steadyMs) return "Waiting for chassis";
        if (now - readySince < readyMs) return "Confirming RPM";
        return null;
    }
}
