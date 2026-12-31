package org.firstinspires.ftc.teamcode.robot;

/** Hardware-independent checks. Keep geometric solutions intact for diagnostics. */
final class HiveGuard {
    // Waiting inventory must not disable the lane currently preparing to feed.
    // A shared two-lane aim needs its own overlap check, not a single-lane trim.
    static ShotPlanner.Ball singleAimLane(boolean pollen, boolean nectar, int storedPollen, int storedNectar) {
        if (pollen==nectar) return null;
        if (pollen) return storedPollen>0 ? ShotPlanner.Ball.POLLEN : null;
        return storedNectar>0 ? ShotPlanner.Ball.NECTAR : null;
    }

    // Recovery is allowed before first feed and between shots. A historical
    // travel anchor must never permanently disqualify a stopped conveyor.
    static boolean aimCorrectionAllowed(boolean feeding,boolean loading,boolean moving) {
        return !feeding && !loading && !moving;
    }

    static boolean preparedMotionAllowed(boolean feeding,boolean finiteSpeeds,long now,long bedsReadyAt) {
        return !feeding && finiteSpeeds && now>=bedsReadyAt;
    }

    static boolean multiNectarBedSeated(double leftMm,double rightMm) {
        return Double.isFinite(leftMm) && Double.isFinite(rightMm)
                && leftMm<=20 && rightMm<=20;
    }

    static boolean cellBedSeated(double leftMm,double rightMm) {
        return Double.isFinite(leftMm) && Double.isFinite(rightMm)
                && leftMm>=0 && rightMm>=0 && leftMm<=40 && rightMm<=40;
    }

    static boolean checkMultiNectarBed(boolean adaptiveVolley,int nectarCount) {
        return adaptiveVolley && nectarCount>=2;
    }

    // First feed requires full speed after the near-target dwell.
    static boolean nearTrialSpeed(double actual, double target) {
        return atSpeed(actual, target, .985);
    }

    static boolean reachedTrialSpeed(double actual, double target) {
        return atSpeed(actual, target, 1.0);
    }

    static boolean firstPracticeFeedSpeed(double actual, double target, boolean stationAverageTrial) {
        return stationAverageTrial ? nearTrialSpeed(actual, target) : reachedTrialSpeed(actual, target);
    }

    // The first low-RPM, high-hood Nectar feed can pull the wheel down before
    // launch. Keep a small reserve on that first pitch; fade it out across the
    // range where the measured station shots already work without it.
    static double armedFirstNectarReserve(double rpm,double hoodDeg,boolean armed,
                                          boolean nectarOnly,int nectarExits) {
        if (!armed || !nectarOnly || nectarExits>0 || !Double.isFinite(rpm)
                || !Double.isFinite(hoodDeg)) return 0;
        double lowRpm=Math.max(0,Math.min(1,(3050-rpm)/150));
        double highHood=Math.max(0,Math.min(1,(hoodDeg-74)/4));
        return 75*lowRpm*highHood;
    }

    static long setupReadyMs(boolean fixedStation, boolean feedStarted) {
        if (!fixedStation) return 120L;
        return feedStarted ? 80L : 370L;
    }

    // Subsequent pitches may restart at running speed. The first still needs full RPM.
    static boolean indexReady(double actual, double target, boolean repeat) {
        return repeat ? atSpeed(actual, target, .95) : reachedTrialSpeed(actual, target);
    }

    static boolean reachable(ShotPlanner.FirePlan p, double limit) {
        if (p == null || !p.valid || !(limit > 0) || !Double.isFinite(limit)) return false;
        if (p.mode == ShotPlanner.FireMode.SIMULTANEOUS)
            return Math.abs(p.sharedTurretDeg) <= limit;
        // A sequential volley must be able to complete both loaded lanes.
        return (p.pollen.valid || p.nectar.valid)
                && (!p.pollen.valid || Math.abs(p.pollen.turretDeg) <= limit)
                && (!p.nectar.valid || Math.abs(p.nectar.turretDeg) <= limit);
    }

    static boolean armedPracticePlan(ShotPlanner.FirePlan plan,int pollen,int nectar) {
        if(plan==null || !plan.valid || pollen<0 || nectar<0 || pollen+nectar==0)return false;
        if(pollen>0 && nectar>0) {
            if(plan.mode==ShotPlanner.FireMode.SIMULTANEOUS)
                return plan.stationAverageTrial
                        && Double.isFinite(PreparedTurretAim.pulse(plan.sharedTurretDeg));
            return plan.mode==ShotPlanner.FireMode.SEQUENTIAL
                    && plan.pollen.valid && plan.nectar.valid
                    && Double.isFinite(PreparedTurretAim.pulse(plan.pollen.turretDeg))
                    && Double.isFinite(PreparedTurretAim.pulse(plan.nectar.turretDeg));
        }
        ShotPlanner.Shot lane=pollen>0?plan.pollen:plan.nectar;
        return plan.mode==ShotPlanner.FireMode.SEQUENTIAL && lane.valid
                && Double.isFinite(PreparedTurretAim.pulse(lane.turretDeg));
    }

    static boolean atSpeed(double actual, double target, double fraction) {
        return Double.isFinite(actual) && Double.isFinite(target) && target > 0
                && fraction > 0 && actual >= target * fraction;
    }

    static boolean bothAligned(ShotPlanner.FirePlan plan, double encoder) {
        if (plan != null && plan.stationAverageTrial)
            return plan.valid && plan.mode == ShotPlanner.FireMode.SIMULTANEOUS
                    && plan.pollen.valid && plan.nectar.valid
                    && Double.isFinite(plan.sharedTurretDeg)
                    && Math.abs(encoder - plan.sharedTurretDeg) <= 1.0;
        return plan != null && plan.valid && plan.mode == ShotPlanner.FireMode.SIMULTANEOUS
                && plan.pollen.valid && plan.nectar.valid
                && Math.abs(encoder - plan.pollen.turretDeg) <= 2
                && Math.abs(encoder - plan.nectar.turretDeg) <= 2.10;
    }

    private long steadySince = -1, readySince = -1;
    private int lanes;

    void reset() {
        steadySince = readySince = -1;
        lanes = 0;
    }

    String hold(long now, int selected, boolean moving, boolean settled,
                boolean pollenReady, boolean nectarReady, long steadyMs, long readyMs) {
        return hold(now, selected, moving, settled, pollenReady, nectarReady, steadyMs, readyMs, false);
    }

    String hold(long now, int selected, boolean moving, boolean settled,
                boolean pollenReady, boolean nectarReady, long steadyMs, long readyMs,
                boolean repeatPollen) {
        if (selected < 1 || selected > 3) { reset(); return "No active lane"; }
        if (moving || now < steadySince) reset();
        if (moving) return "Stop drive";
        if (steadySince < 0) steadySince = now;
        if (selected != lanes || !settled || now < readySince) readySince = -1;
        lanes = selected;
        String why = !settled ? "Waiting for turret"
                : (selected & 1) != 0 && !pollenReady ? "Waiting for pollen RPM"
                : (selected & 2) != 0 && !nectarReady ? "Waiting for nectar RPM" : null;
        // During a fixed Pollen burst, keep checking aim through an RPM dip.
        // Block the belt while slow, but don't restart the aim timer on recovery.
        boolean trackAim = repeatPollen && selected == 1 && settled;
        if (why != null && !trackAim) { readySince = -1; return why; }
        if (readySince < 0) readySince = now;
        if (why != null) return why;
        if (now - steadySince < steadyMs) return "Waiting for chassis";
        if (now - readySince < readyMs) return trackAim ? "Confirming aim" : "Confirming RPM";
        return null;
    }
}
