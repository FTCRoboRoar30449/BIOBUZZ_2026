package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.field.ShooterBlue;
import org.firstinspires.ftc.teamcode.field.ShooterRed;

public final class ShotPlanner {

    public enum Alliance { RED, BLUE }
    public enum Ball { POLLEN, NECTAR }
    public enum Target { SCORING_SIDE, AUDIENCE_SIDE }
    public enum FireMode { SIMULTANEOUS, SEQUENTIAL }

    public static final class Shot {
        public final boolean valid;
        public final double turretDeg, hoodDeg, rpm, rangeIn, bearingDeg, confidencePct;
        public Shot(boolean v, double t, double h, double r, double rng, double b, double c) {
            valid = v; turretDeg = t; hoodDeg = h; rpm = r; rangeIn = rng;
            bearingDeg = b; confidencePct = c;
        }
        static Shot invalid() { return new Shot(false, 0, 0, 0, 0, 0, 0); }
    }

    public static final class FirePlan {
        public final boolean valid;
        public final FireMode mode;
        public final double yawDeg;
        public final double sharedTurretDeg;
        public final Shot pollen, nectar;
        public final boolean stationAverageTrial;
        FirePlan(boolean v, FireMode m, double yaw, double turret, Shot p, Shot n) {
            this(v, m, yaw, turret, p, n, false);
        }
        FirePlan(boolean v, FireMode m, double yaw, double turret, Shot p, Shot n, boolean trial) {
            valid = v; mode = m; yawDeg = yaw; sharedTurretDeg = turret; pollen = p; nectar = n;
            stationAverageTrial = trial;
        }
        static FirePlan invalid() {
            return new FirePlan(false, null, Double.NaN, Double.NaN,
                                Shot.invalid(), Shot.invalid());
        }
    }

    // ---- auto-aim zones, PEDRO inches ------------------------------------
    public static final class Zone {
        public final double x0, y0, x1, y1;
        public final double targetX, targetY;
        Zone(double x0, double y0, double x1, double y1, double tx, double ty) {
            this.x0 = x0; this.y0 = y0; this.x1 = x1; this.y1 = y1;
            this.targetX = tx; this.targetY = ty;
        }
        public boolean contains(double x, double y) {
            return x >= x0 && x <= x1 && y >= y0 && y <= y1;
        }
    }

    private final Alliance alliance;
    private final boolean calibrated;
    private boolean practice;
    private boolean sharedAllowed;
    private boolean sequentialLocked;
    private boolean stationAverageTrial;
    private boolean cellSharedTrial;
    private boolean cellPracticeRegion;
    private double trialStationX, trialStationY;
    // Only the adaptive OpMode installs these. Hold the settings through a
    // volley, including lane switches, without changing the shared solver.
    private Shot[] adaptiveShots;
    private int[] recoveryMs;
    private boolean trackPracticeMotion;
    private double practiceAnchorX, practiceAnchorY, practiceAnchorYaw, practiceVoltage;
    private AdaptiveShotModel practiceMotionModel;

    void freezePractice(Shot[] shots, int[] recovery) {
        if (!practice) throw new IllegalStateException("Practice only");
        adaptiveShots = shots.clone();
        recoveryMs = recovery.clone();
    }

    void trackPracticeMotion(double x, double y, double yawDeg,
                             double volts, AdaptiveShotModel model) {
        if (!practice || adaptiveShots == null || model==null)
            throw new IllegalStateException("Frozen practice shot and model required");
        practiceAnchorX=x; practiceAnchorY=y; practiceAnchorYaw=yawDeg;
        practiceVoltage=volts;
        practiceMotionModel=model;
        trackPracticeMotion=true;
    }

    void releasePractice() {
        adaptiveShots = null; recoveryMs = null;
        trackPracticeMotion=false; practiceMotionModel=null;
    }
    boolean adaptiveVolley() { return adaptiveShots != null; }
    int recoveryWait(boolean pollen, boolean nectar) {
        return recoveryMs == null ? 0 : Math.max(pollen ? recoveryMs[0] : 0, nectar ? recoveryMs[1] : 0);
    }

    public static ShotPlanner forPractice() {
        ShotPlanner planner = forTeleop(Alliance.RED);
        planner.practice = true;
        planner.sharedAllowed = true;
        return planner;
    }

    boolean practice() { return practice; }
    void resetPracticePair() { sharedAllowed = !sequentialLocked; }
    void sequentialOnly() { sharedAllowed = false; }
    void lockSequential() { sequentialLocked = true; sharedAllowed = false; }
    void unlockSequential() { sequentialLocked = false; sharedAllowed = true; }
    void stationAverageTrial(boolean enabled, double stationX, double stationY) {
        if (!practice && enabled) throw new IllegalStateException("Practice only");
        stationAverageTrial = enabled;
        trialStationX = stationX;
        trialStationY = stationY;
    }

    void cellSharedTrial(boolean enabled) {
        if (!practice && enabled) throw new IllegalStateException("Practice only");
        cellSharedTrial = enabled;
    }

    void cellPracticeRegion(boolean enabled) {
        if (!practice && enabled) throw new IllegalStateException("Practice only");
        cellPracticeRegion = enabled;
    }

    public static ShotPlanner forTeleop(Alliance alliance) {
        return new ShotPlanner(alliance, alliance == Alliance.RED);
    }

    boolean calibratedRed() { return calibrated; }

    public boolean usesShotMap(Target t, double x, double y, double yaw) {
        return calibrated && t == Target.AUDIENCE_SIDE && RedShotMap.weight(x,y,yaw)>0;
    }

    private final Zone[] flowerZones;
    private final Zone[] hiveZones;

    public ShotPlanner(Alliance alliance) { this(alliance, false); }

    private ShotPlanner(Alliance alliance, boolean calibrated) {
        this.calibrated = calibrated;
        this.alliance = alliance;

        flowerZones = new Zone[] {
            new Zone(0,   0,  48,  96,    4,  48),
            new Zone(0,  96,  96, 144,   48, 140),
            new Zone(48,  0, 144,  48,   96,   4),
            new Zone(96, 48, 144, 144,  140,  96)
        };

        if (alliance == Alliance.RED) {
            hiveZones = new Zone[] {
                new Zone(24, 108, 96, 144, ShooterRed.goalX(ShooterRed.Target.SCORING_SIDE),
                                            ShooterRed.goalY(ShooterRed.Target.SCORING_SIDE)),
                new Zone(24,   0, 96,  36, ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE),
                                            ShooterRed.goalY(ShooterRed.Target.AUDIENCE_SIDE))
            };
        } else {
            hiveZones = new Zone[] {
                new Zone(48, 108, 120, 144, ShooterBlue.goalX(ShooterBlue.Target.SCORING_SIDE),
                                             ShooterBlue.goalY(ShooterBlue.Target.SCORING_SIDE)),
                new Zone(48,   0, 120,  36, ShooterBlue.goalX(ShooterBlue.Target.AUDIENCE_SIDE),
                                             ShooterBlue.goalY(ShooterBlue.Target.AUDIENCE_SIDE))
            };
        }
    }

    public Alliance getAlliance() { return alliance; }

    public int allianceNectarColorId() { return alliance == Alliance.RED ? 2 : 3; }

    // ---- target identification -------------------------------------------

    public Target targetForTagId(int id) {
        if (alliance == Alliance.RED) {
            ShooterRed.Target t = ShooterRed.targetForTagId(id);
            return t == null ? null : (t == ShooterRed.Target.SCORING_SIDE
                    ? Target.SCORING_SIDE : Target.AUDIENCE_SIDE);
        }
        ShooterBlue.Target t = ShooterBlue.targetForTagId(id);
        return t == null ? null : (t == ShooterBlue.Target.SCORING_SIDE
                ? Target.SCORING_SIDE : Target.AUDIENCE_SIDE);
    }

    // Only Robot Setup sets these on its own adapter. Never shared with match op modes.
    private Target setupTarget;
    private Ball setupLane;
    private Shot setupShot;

    public void setupTrial(Target target, Ball lane, Shot shot) {
        setupTarget = target;
        setupLane = lane;
        setupShot = shot;
    }

    public Target hiveTargetForPosition(double x, double y) {
        if (setupTarget != null) return setupTarget;
        if (hiveZones[0].contains(x, y)) return Target.SCORING_SIDE;
        if (inHiveZone(Target.AUDIENCE_SIDE,x,y)) return Target.AUDIENCE_SIDE;
        return null;
    }

    public double[] nearestFlowerTarget(double x, double y) {
        double[] best = null;
        double bestD2 = Double.MAX_VALUE;
        for (Zone z : flowerZones) {
            double dx = z.targetX - x, dy = z.targetY - y;
            double d2 = dx * dx + dy * dy;
            if (d2 < bestD2) { bestD2 = d2; best = new double[] { z.targetX, z.targetY }; }
        }
        return best;
    }

    public double[] hiveZoneCentre(Target t) {
        Zone z = hiveZones[t == Target.SCORING_SIDE ? 0 : 1];
        return new double[] { (z.x0 + z.x1) / 2.0, (z.y0 + z.y1) / 2.0 };
    }

    public boolean inHiveZone(Target t, double x, double y) {
        // Explicit armed RED practice may use the near-audience strip. Keep
        // normal TeleOp and unarmed practice inside the established zone.
        if (t == Target.AUDIENCE_SIDE && alliance == Alliance.RED
                && practice && ((trackPracticeMotion && adaptiveShots != null) || cellPracticeRegion)
                && x >= 24 && x <= 96 && y >= 0 && y <= 46) return true;
        return hiveZones[t == Target.SCORING_SIDE ? 0 : 1].contains(x, y);
    }

    public boolean inFlowerZone(double x, double y) {
        for (Zone z : flowerZones) if (z.contains(x, y)) return true;
        return false;
    }

    public double[] flowerTargetForPosition(double x, double y) {
        double[] best = null;
        double bestD2 = Double.MAX_VALUE;
        for (Zone z : flowerZones) {
            if (!z.contains(x, y)) continue;
            double dx = z.targetX - x, dy = z.targetY - y;
            double d2 = dx * dx + dy * dy;
            if (d2 < bestD2) { bestD2 = d2; best = new double[] { z.targetX, z.targetY }; }
        }
        return best;
    }

    public double goalX(Target t) {
        return alliance == Alliance.RED ? ShooterRed.goalX(red(t)) : ShooterBlue.goalX(blue(t));
    }
    public double goalY(Target t) {
        return alliance == Alliance.RED ? ShooterRed.goalY(red(t)) : ShooterBlue.goalY(blue(t));
    }

    // ---- planning ---------------------------------------------------------

    public FirePlan plan(Target t, double x, double y, double yawDeg) {
        if (alliance == Alliance.RED) {
            FirePlan plan = convert(ShooterRed.plan(red(t), x, y, yawDeg));
            return plan.valid && usesShotMap(t,x,y,plan.yawDeg) ? planHere(t,x,y,plan.yawDeg) : plan;
        }
        return convert(ShooterBlue.plan(blue(t), x, y, yawDeg));
    }

    // The barrels sit on opposite sides of the turret. At the same pose only
    // one barrel may be inside its calibrated range.
    public FirePlan planForLoad(Target t, double x, double y, double yawDeg,
                                int pollenCount, int nectarCount) {
        boolean pollen = pollenCount > 0, nectar = nectarCount > 0;
        if ((!pollen && !nectar) || t == null || !Double.isFinite(x)
                || !Double.isFinite(y) || !Double.isFinite(yawDeg)) return FirePlan.invalid();
        // A tag on the other side must never redirect a calibration shot.
        if (setupTarget != null && t != setupTarget) return FirePlan.invalid();
        if (setupShot != null && (pollen == nectar || setupLane != (pollen ? Ball.POLLEN : Ball.NECTAR)))
            return FirePlan.invalid();
        if (pollen && nectar) return planHere(t, x, y, yawDeg);
        Shot s = solve(nectar ? Ball.NECTAR : Ball.POLLEN, t, x, y, yawDeg);
        if (!s.valid || !Double.isFinite(s.rpm) || s.rpm <= 0
                || !Double.isFinite(s.turretDeg) || !Double.isFinite(s.hoodDeg)) return FirePlan.invalid();
        // Preserve the normal range and confidence check above, even in manual mode.
        if (setupShot != null) {
            if (!setupShot.valid || !(setupShot.rpm >= 100 && setupShot.rpm <= 6500)
                    || !Double.isFinite(setupShot.turretDeg)
                    || !(setupShot.hoodDeg >= HoodMap.HOOD_MIN_DEG && setupShot.hoodDeg <= HoodMap.HOOD_MAX_DEG))
                return FirePlan.invalid();
            s = setupShot;
        }
        return new FirePlan(true, FireMode.SEQUENTIAL, yawDeg, Double.NaN,
                pollen ? s : Shot.invalid(), nectar ? s : Shot.invalid());
    }

    public FirePlan planHere(Target t, double x, double y, double yawDeg) {
        Shot p = solve(Ball.POLLEN, t, x, y, yawDeg);
        Shot n = solve(Ball.NECTAR, t, x, y, yawDeg);
        if (!p.valid || !n.valid) return FirePlan.invalid();

        // Only the data collection mode permits a trial of a shared fitted aim.
        if (practice) {
            double gap = wrap180(n.turretDeg - p.turretDeg);
            double center = p.turretDeg + .5 * gap;
            if (cellSharedTrial && sharedAllowed && t == Target.AUDIENCE_SIDE
                    && Math.abs(gap) <= 15 && Math.abs(center) <= 105
                    && Math.abs(p.turretDeg) <= 105 && Math.abs(n.turretDeg) <= 105)
                return new FirePlan(true, FireMode.SIMULTANEOUS, yawDeg, center, p, n, true);
            // Explicit selected-station data trial. Normal dual geometry
            // remains limited to three degrees.
            if (stationTrialAtPose(t,x,y,yawDeg) && y<=42 && sharedAllowed
                    && Math.abs(gap)<=15 && Math.abs(center)<=105)
                return new FirePlan(true, FireMode.SIMULTANEOUS, yawDeg, center, p, n, true);
            if (sharedAllowed && t == Target.AUDIENCE_SIDE && RedShotMap.weight(x,y,yawDeg)==1
                    && Math.abs(gap)<=3 && Math.abs(center)<=105
                    && Math.abs(p.turretDeg)<=105 && Math.abs(n.turretDeg)<=105)
                return new FirePlan(true, FireMode.SIMULTANEOUS, yawDeg, center, p, n);
            return new FirePlan(true, FireMode.SEQUENTIAL, yawDeg, Double.NaN, p, n);
        }
        // Independent lane fits cannot certify a shared turret angle.
        if (usesShotMap(t,x,y,yawDeg))
            return new FirePlan(true, FireMode.SEQUENTIAL, yawDeg, Double.NaN, p, n);
        boolean dual = alliance == Alliance.RED
                ? ShooterRed.inDualZone(red(t), x, y, yawDeg)
                : ShooterBlue.inDualZone(blue(t), x, y, yawDeg);

        double shared = Double.NaN;
        if (dual) {
            shared = alliance == Alliance.RED
                    ? ShooterRed.dualTurretDeg(red(t), x, y, yawDeg)
                    : ShooterBlue.dualTurretDeg(blue(t), x, y, yawDeg);
            if (Double.isNaN(shared)) dual = false;
        }
        return new FirePlan(true, dual ? FireMode.SIMULTANEOUS : FireMode.SEQUENTIAL,
                            yawDeg, shared, p, n);
    }

    private boolean stationTrialAtPose(Target t,double x,double y,double yawDeg) {
        return practice && stationAverageTrial && t==Target.AUDIENCE_SIDE
                && Double.isFinite(trialStationX) && Double.isFinite(trialStationY)
                && (trackPracticeMotion && adaptiveShots!=null
                    ? Math.hypot(x-practiceAnchorX,y-practiceAnchorY)<=8
                        && Math.abs(wrap180(yawDeg-practiceAnchorYaw))<=12
                        && inHiveZone(t,x,y)
                    : Math.abs(x-trialStationX)<=1 && Math.abs(y-trialStationY)<=1
                        && Math.abs(wrap180(yawDeg-90))<=2
                        && RedShotMap.weight(x,y,yawDeg)>=.90);
    }

    private double stationTrialWeight(double x,double y,double yawDeg) {
        if (!trackPracticeMotion) return 1;
        double distance=Math.hypot(x-trialStationX,y-trialStationY);
        double heading=Math.abs(wrap180(yawDeg-90));
        double positionWeight=1-Math.max(0,Math.min(1,(distance-1)/4));
        double headingWeight=1-Math.max(0,Math.min(1,(heading-2)/10));
        return positionWeight*headingWeight;
    }

    private static Shot trialPollen(Shot s, boolean stationTwo, boolean movingPose,
                                    double weight) {
        return !s.valid ? s : new Shot(true,s.turretDeg,
                stationTwo?(movingPose?s.hoodDeg-2*weight:
                        s.hoodDeg+(68-s.hoodDeg)*weight):s.hoodDeg,
                s.rpm+75*weight,
                s.rangeIn,s.bearingDeg,s.confidencePct);
    }

    private static Shot trialNectarHood(Shot s,double weight) {
        return !s.valid ? s : new Shot(true,s.turretDeg,s.hoodDeg+weight,s.rpm,
                s.rangeIn,s.bearingDeg,s.confidencePct);
    }

    private static Shot trialStationThreeNectarAim(Shot s,double weight) {
        return !s.valid ? s : new Shot(true,s.turretDeg+2.2*weight,s.hoodDeg,s.rpm,
                s.rangeIn,s.bearingDeg,s.confidencePct);
    }

    public double divergenceDeg(Target t, double x, double y, double yawDeg) {
        return alliance == Alliance.RED
                ? ShooterRed.divergenceDeg(red(t), x, y, yawDeg)
                : ShooterBlue.divergenceDeg(blue(t), x, y, yawDeg);
    }

    public FirePlan planFor(Target t, FireMode m, double x, double y, double yawDeg) {
        if (alliance == Alliance.RED) {
            FirePlan plan = convert(ShooterRed.planFor(red(t), redMode(m), x, y, yawDeg));
            if (!plan.valid || !usesShotMap(t,x,y,plan.yawDeg)) return plan;
            return m == FireMode.SEQUENTIAL ? planHere(t,x,y,plan.yawDeg) : FirePlan.invalid();
        }
        return convert(ShooterBlue.planFor(blue(t), blueMode(m), x, y, yawDeg));
    }

    public Shot solve(Ball b, Target t, double x, double y, double yawDeg) {
        if (alliance == Alliance.RED) {
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yawDeg)) return Shot.invalid();
            if (adaptiveShots != null && t == Target.AUDIENCE_SIDE) {
                Shot frozen=adaptiveShots[b.ordinal()];
                if (!trackPracticeMotion || !frozen.valid) return frozen;
                Shot live=solveUnfrozenRed(b,t,x,y,yawDeg);
                return ShotFeedback.adjust(live,practiceMotionModel.predict(b.ordinal(),x,y,yawDeg,practiceVoltage),
                        b.ordinal());
            }
            return solveUnfrozenRed(b,t,x,y,yawDeg);
        }
        return convert(ShooterBlue.solve(blueBall(b), blue(t), x, y, yawDeg));
    }

    private Shot solveUnfrozenRed(Ball b,Target t,double x,double y,double yawDeg) {
            Shot raw = convert(trackPracticeMotion
                    ? ShooterRed.solveContinuous(redBall(b),red(t),x,y,yawDeg)
                    : ShooterRed.solve(redBall(b), red(t), x, y, yawDeg));
            Shot mapped = raw;
            if (trackPracticeMotion && t==Target.AUDIENCE_SIDE && RedShotMap.spatialWeight(x,y)>0)
                mapped = RedShotMap.interpolateTracked(raw,b,x,y,yawDeg);
            else if (usesShotMap(t,x,y,yawDeg)) mapped = RedShotMap.interpolate(raw,b,x,y,yawDeg,-1);
            else if (calibrated && t == Target.AUDIENCE_SIDE && b == Ball.NECTAR)
                mapped = RedShotMap.nectarBounceTrial(raw,x,y,yawDeg);
            else if (calibrated && t == Target.AUDIENCE_SIDE && b == Ball.POLLEN)
                mapped = RedShotMap.lowRimTrial(raw,x,y,yawDeg);
            if (trackPracticeMotion && t == Target.AUDIENCE_SIDE && b == Ball.NECTAR)
                mapped = RedShotMap.nectarShortTrial(mapped,x,y,yawDeg);
            if (trackPracticeMotion && t == Target.AUDIENCE_SIDE && b == Ball.POLLEN)
                mapped = RedShotMap.nearHivePollenShortTrial(mapped,x,y,yawDeg);
            if (stationTrialAtPose(t,x,y,yawDeg)) {
                double trialWeight=stationTrialWeight(x,y,yawDeg);
                boolean stationTwo=Math.abs(trialStationX-60)<.01
                        && Math.abs(trialStationY-24)<.01;
                if (b == Ball.POLLEN) return trialPollen(mapped,stationTwo,trackPracticeMotion,trialWeight);
                if (stationTwo)
                    return trialNectarHood(mapped,trialWeight);
                if (Math.abs(trialStationX-72)<.01 && Math.abs(trialStationY-24)<.01)
                    return trialStationThreeNectarAim(mapped,trialWeight);
            }
            return mapped;
    }

    public double yawForModeDeg(Target t, FireMode m, double x, double y, double currentYawDeg) {
        if (alliance == Alliance.RED) {
            return ShooterRed.yawForModeDeg(red(t), redMode(m), x, y, currentYawDeg);
        }
        return ShooterBlue.yawForModeDeg(blue(t), blueMode(m), x, y, currentYawDeg);
    }

    public boolean tagInView(Target t, double x, double y, double yawDeg, double turretDeg) {
        if (alliance == Alliance.RED) {
            return ShooterRed.tagInView(red(t), x, y, yawDeg, turretDeg);
        }
        return ShooterBlue.tagInView(blue(t), x, y, yawDeg, turretDeg);
    }

    public static double turretDegToPoint(double x, double y, double yawDeg,
                                          double targetX, double targetY) {
        double bearing = Math.toDegrees(Math.atan2(targetY - y, targetX - x));
        return wrap180(ShooterRed.AIM_SIGN * (yawDeg - bearing));
    }

    public static double wrap180(double deg) {
        double a = (deg + 180.0) % 360.0;
        if (a < 0) a += 360.0;
        return a - 180.0;
    }

    // ---- conversions ------------------------------------------------------

    private static ShooterRed.Target  red(Target t)  {
        return t == Target.SCORING_SIDE ? ShooterRed.Target.SCORING_SIDE : ShooterRed.Target.AUDIENCE_SIDE;
    }
    private static ShooterBlue.Target blue(Target t) {
        return t == Target.SCORING_SIDE ? ShooterBlue.Target.SCORING_SIDE : ShooterBlue.Target.AUDIENCE_SIDE;
    }
    private static ShooterRed.Ball  redBall(Ball b)  {
        return b == Ball.POLLEN ? ShooterRed.Ball.POLLEN : ShooterRed.Ball.NECTAR;
    }
    private static ShooterBlue.Ball blueBall(Ball b) {
        return b == Ball.POLLEN ? ShooterBlue.Ball.POLLEN : ShooterBlue.Ball.NECTAR;
    }
    private static ShooterRed.FireMode  redMode(FireMode m)  {
        return m == FireMode.SIMULTANEOUS
                ? ShooterRed.FireMode.SIMULTANEOUS : ShooterRed.FireMode.SEQUENTIAL;
    }
    private static ShooterBlue.FireMode blueMode(FireMode m) {
        return m == FireMode.SIMULTANEOUS
                ? ShooterBlue.FireMode.SIMULTANEOUS : ShooterBlue.FireMode.SEQUENTIAL;
    }

    private static Shot convert(ShooterRed.Shot s) {
        return s.valid ? new Shot(true, s.turretDeg, s.hoodDeg, s.rpm, s.rangeIn,
                                  s.bearingDeg, s.confidencePct) : Shot.invalid();
    }
    private static Shot convert(ShooterBlue.Shot s) {
        return s.valid ? new Shot(true, s.turretDeg, s.hoodDeg, s.rpm, s.rangeIn,
                                  s.bearingDeg, s.confidencePct) : Shot.invalid();
    }
    private static FirePlan convert(ShooterRed.FirePlan p) {
        if (!p.valid) return FirePlan.invalid();
        return new FirePlan(true,
                p.mode == ShooterRed.FireMode.SIMULTANEOUS
                        ? FireMode.SIMULTANEOUS : FireMode.SEQUENTIAL,
                p.yawDeg, p.sharedTurretDeg, convert(p.pollen), convert(p.nectar));
    }
    private static FirePlan convert(ShooterBlue.FirePlan p) {
        if (!p.valid) return FirePlan.invalid();
        return new FirePlan(true,
                p.mode == ShooterBlue.FireMode.SIMULTANEOUS
                        ? FireMode.SIMULTANEOUS : FireMode.SEQUENTIAL,
                p.yawDeg, p.sharedTurretDeg, convert(p.pollen), convert(p.nectar));
    }
}
