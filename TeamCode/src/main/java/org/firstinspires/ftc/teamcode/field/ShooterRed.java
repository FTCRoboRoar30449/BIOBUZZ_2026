package org.firstinspires.ftc.teamcode.field;

import org.firstinspires.ftc.teamcode.robot.HoodMap;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

public final class ShooterRed {

    private ShooterRed() {}

    public enum Ball { POLLEN, NECTAR }

    public enum Target {
        SCORING_SIDE,
        AUDIENCE_SIDE
    }

    // ---- coordinate frames ------------------------------------------------
    public static final double PEDRO_OFFSET_IN = 72.0;

    public static double diagramToPedro(double diagramIn) { return diagramIn + PEDRO_OFFSET_IN; }
    public static double pedroToDiagram(double pedroIn)   { return pedroIn - PEDRO_OFFSET_IN; }

    // ---- targets, PEDRO inches -------------------------------------------
    private static final double[] GOAL_X = { 59.242, 59.242 };
    private static final double[] GOAL_Y = { 87.777, 56.223 };
    private static final double[] TAG_X  = { 59.25, 59.25 };
    private static final double[] TAG_Y  = { 84.89, 59.11 };
    private static final int[][]  TAG_ID = { {30, 31, 32, 33}, {34, 35, 36, 37} };

    public static final double GOAL_Z = 59.537;
    public static final double TAG_Z  = 49.662;

    public static double goalX(Target t) { return GOAL_X[t.ordinal()]; }
    public static double goalY(Target t) { return GOAL_Y[t.ordinal()]; }
    public static double tagX(Target t)  { return TAG_X[t.ordinal()]; }
    public static double tagY(Target t)  { return TAG_Y[t.ordinal()]; }
    public static int[] tagIds(Target t) { return TAG_ID[t.ordinal()].clone(); }

    public static Target targetForTagId(int id) {
        if (id >= 30 && id <= 33) return Target.SCORING_SIDE;
        if (id >= 34 && id <= 37) return Target.AUDIENCE_SIDE;
        return null;
    }

    // ---- turret rings, ROBOT frame, inches ------------------------------
    public static final double AXIS_FWD = 105.0 / 25.4;
    public static final double AXIS_LAT = 100.0 / 25.4;

    // ---- flywheel --------------------------------------------------------

    public static final double TABLE_MIN_IN = 15.0;
    public static final double TABLE_MAX_IN = 46.0;

    // ---- Limelight 3A, turret-mounted ------------------------------------

    // ---- tables, one entry per inch of range from 15 in -------------------
    // Solved for a 30 deg entry, CAD exit height, speeds x1.00982 for drag.
    // 30 rpm rms against the four Step3 stands.
    private static final double[] POLLEN_HOOD = {
            81, 80, 80, 79, 79, 78, 78, 77, 77, 76, 76, 75, 75,
            74, 74, 73, 73, 73, 72, 72, 71, 71, 71, 70, 70, 69,
            69, 69, 68, 68, 68, 67 };
    private static final double[] POLLEN_V = {
            4.683, 4.694, 4.704, 4.716, 4.727, 4.739, 4.752, 4.764, 4.778,
            4.791, 4.805, 4.819, 4.833, 4.848, 4.863, 4.878, 4.893, 4.909,
            4.925, 4.941, 4.958, 4.974, 4.991, 5.008, 5.025, 5.042, 5.059,
            5.077, 5.094, 5.112, 5.130, 5.148 };
    // Validity flag, not a measured rate: 95 = hood inside 55-80, 50 = not.
    private static final double[] POLLEN_MAKE = {
            50.0, 50.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0,
            95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0,
            95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0 };

    private static final double[] NECTAR_HOOD = {
            81, 80, 79, 79, 78, 78, 77, 77, 76, 76, 75, 75, 75,
            74, 74, 73, 73, 72, 72, 71, 71, 71, 70, 70, 70, 69,
            69, 68, 68, 68, 67, 67 };
    private static final double[] NECTAR_V = {
            4.638, 4.649, 4.660, 4.671, 4.683, 4.695, 4.708, 4.721, 4.735,
            4.749, 4.763, 4.777, 4.792, 4.807, 4.822, 4.838, 4.854, 4.870,
            4.886, 4.902, 4.919, 4.936, 4.953, 4.970, 4.988, 5.005, 5.023,
            5.041, 5.059, 5.077, 5.095, 5.113 };
    private static final double[] NECTAR_MAKE = {
            50.0, 50.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0,
            95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0,
            95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0, 95.0 };

    public static double setbackIn(Ball ball, double hoodDeg) {
        double a55 = (ball == Ball.NECTAR) ?  6.208 :  5.323;
        double a80 = (ball == Ball.NECTAR) ? 19.579 : 17.011;
        return (a55 + (hoodDeg - 55.0) * (a80 - a55) / 25.0) / 25.4;
    }

    /**
     * Which Pollen flywheel speed the solver uses. Cycled on the field with gamepad 2's right stick
     * button in TeleopMech, so the three can be compared by shooting rather than by arguing.
     *
     * <ul>
     *   <li>{@code MEASURED} - the {@code POLLEN_V} table. The robot's own calibration.
     *   <li>{@code SIM_RAW} - the simulator's minimum-power speed, intercept 2576. <b>Known to fall
     *       well short</b>; kept so the failure can be reproduced deliberately.
     *   <li>{@code FIELD_FITTED} - the simulator's slope with the intercept fitted to 20 graded
     *       hits, intercept 2731. About 55 rpm above MEASURED at mid range.
     *   <li>{@code CAD_CALIBRATED} - re-derived on the CAD flywheel axle after finding the
     *       simulator had been releasing the ball 96 mm too high. Window midpoints, mean
     *       +152 rpm over MEASURED. The best-supported of the four.
     * </ul>
     *
     * Nectar, the hood, the turret and the RedShotMap pocket are unaffected by all three.
     */
    public enum PollenRpmSource { MEASURED, SIM_RAW, FIELD_FITTED, CAD_CALIBRATED }

    public static PollenRpmSource POLLEN_RPM_SOURCE = PollenRpmSource.MEASURED;

    public static double MIN_CONFIDENCE_PCT = 89.0;

    // Pedro heading increases CCW. A positive turret command turns clockwise (right).
    public static int AIM_SIGN = +1;

    public static double AIM_TRIM_DEG = 0.0;

    /**
     * Pollen hood correction, degrees, added to POLLEN_HOOD on every shot.
     *
     * <p>Measured on the field 31 Dec. Outside the RedShotMap pocket, where the raw table is what
     * the robot actually uses, the hood that scores is consistently flatter than POLLEN_HOOD says:
     *
     * <pre>
     *   turret  +3.9 deg   table 75.0   scored at 68.5   trim -6.5
     *   turret -47.9 deg   table 72.0   scored at 66.5   trim -5.5
     *   turret -64.2 deg   table 72.0   scored at 64.5   trim -7.5
     * </pre>
     *
     * <p>Mean -6.5, sd 0.8, with no dependence on turret angle (R^2 0.05 against turret across a
     * 68 degree span). A flat offset is also what the geometry predicts: POLLEN_HOOD was solved for
     * a release height about 96 mm above the real one - CAD puts the Pollen flywheel axle at
     * 372.6 mm and the ball leaves the rim near 400 mm, while the table assumed ~493 mm.
     *
     * <p>This is why shots worked inside the pocket and failed outside it. RedShotMap's seven
     * measured points already carry hoods of 65-70 degrees; the raw table does not.
     *
     * <p><b>Provisional.</b> Three poses, and one shot at 68.5 overshot while two scored, so there
     * is about +-1 degree of real uncertainty. Set to 0.0 to revert. The speed table POLLEN_V is
     * NOT changed: it validated against 20 graded hits to within single-digit rpm.
     */
    public static double HOOD_TRIM_POLLEN = -7.6;
    // Extended from -6.5 on 1 Jan 2027. Across the 91 POLLEN balls that scored in ShotTuner RED,
    // the additional hood trim in force averaged -1.09 deg (SE 0.12) on top of the -6.5 already
    // here. Split by whether the hood was trimmed at all, the gap is stark: 21/51 (41%) at zero
    // trim against 17/20 (85%) trimmed, intervals that do not overlap.
    //
    // -1.1 is taken rather than the -2.5 of the single best-scoring cell, for two reasons. The
    // -2.5 and -5.0 cells carry four balls each and cannot be told apart from one another. And the
    // -6.5 underneath was itself provisional - three poses, about +-1 deg - so stacking a
    // thinly-sampled extension on an uncertain base compounds two guesses. -1.1 is the estimate
    // with 91 balls behind it.
    //
    // This also overturns what the simulator said. Its sensitivity table put hood at -7 mm of
    // arrival height per degree at 30 in, which is why grades were wired to rpm instead. That
    // number is not wrong about arrival height - it is wrong about what matters, because hood sets
    // entry angle and entry angle decides whether a ball that arrives in the right place stays.
    /**
     * Nectar hood correction, degrees, added to {@code NECTAR_HOOD} on every shot.
     *
     * <p>Measured 1 Jan 2027 from 390 graded balls in ShotTuner RED. Across the 112 NECTAR balls
     * that scored, the hood trim in force averaged <b>-0.79 deg, SE 0.17</b> - 4.6 sigma from zero -
     * against -0.24 on the balls that missed. So the shots that worked were running about half a
     * degree flatter than this table asks for, consistently.
     *
     * <p>Far smaller than Pollen's correction, which is the interesting part: the two barrels are
     * not mirror images and CAD says Nectar's axle sits 10.2 mm higher, so it needs less flattening.
     * Set to 0.0 to revert.
     */
    public static double HOOD_TRIM_NECTAR = -0.8;

    /**
     * Flywheel speed corrections, rpm, added to the table lookup on every shot.
     *
     * <p>Also measured 1 Jan 2027 from the same 390 balls. Averaged over the balls that scored, the
     * speed trim in force was <b>-78 rpm (SE 9) for NECTAR</b> and <b>-122 rpm (SE 10) for POLLEN</b>.
     * Every converged bucket on the robot carries a negative offset, from -54 to -259, so both
     * tables ask for more speed than the robot needs at every range from 22 to 36 in.
     *
     * <p><b>Applied as a constant, not a slope, deliberately.</b> The per-bucket offsets do vary with
     * range, but not monotonically once both lanes are separated, and fitting a slope to seven cells
     * whose ranges were chosen by where the robot happened to stand would be reading precision into
     * an operator's walking route. A constant is what the data supports.
     *
     * <p>These are the first numbers from the tuner applied to live play. Set both to 0.0 to revert
     * to the untouched tables.
     */
    public static double SPEED_TRIM_NECTAR_RPM = -78.0;
    public static double SPEED_TRIM_POLLEN_RPM = -122.0;

    /** Speed trim for a lane, converted from rpm to the m/s the solver works in. */
    private static double speedTrimMs(Ball ball) {
        double rpm = ball == Ball.NECTAR ? SPEED_TRIM_NECTAR_RPM : SPEED_TRIM_POLLEN_RPM;
        return rpm * Math.PI * RobotHardware.SHOOTER_WHEEL_DIA_M
                * RobotHardware.shooterEfficiency(ball == Ball.NECTAR) / 60.0;
    }

    public static double hoodTrim(Ball b) {
        return b == Ball.NECTAR ? HOOD_TRIM_NECTAR : HOOD_TRIM_POLLEN;
    }

    public static final class Shot {
        public final boolean valid;
        public final double turretDeg;
        public final double hoodDeg;
        public final double rpm;
        public final double rangeIn;
        public final double bearingDeg;
        public final double confidencePct;

        private Shot(boolean v, double t, double h, double r, double rng, double b, double c) {
            valid = v; turretDeg = t; hoodDeg = h; rpm = r; rangeIn = rng; bearingDeg = b;
            confidencePct = c;
        }
        static Shot invalid() { return new Shot(false, 0, 0, 0, 0, 0, 0); }
    }

    public static Shot solve(Ball ball, Target tgt, double x, double y, double robotYawDeg) {
        return solveInternal(ball,tgt,x,y,robotYawDeg,false,false);
    }

    /** Smooth range lookup for an explicitly armed, pose-tracked practice shot. */
    public static Shot solveContinuous(Ball ball, Target tgt, double x, double y, double robotYawDeg) {
        return solveInternal(ball,tgt,x,y,robotYawDeg,false,true);
    }

    /** Angle-only lookup. The table index clamps at either end. Never authorizes feed. */
    public static Shot preview(Ball ball, Target tgt, double x, double y, double robotYawDeg) {
        return solveInternal(ball,tgt,x,y,robotYawDeg,true,false);
    }

    private static double betweenEntries(double[] table,double rangeIn) {
        double index=Math.max(0,Math.min(table.length-1,rangeIn-TABLE_MIN_IN));
        int low=(int)Math.floor(index),high=Math.min(table.length-1,low+1);
        return table[low]+(table[high]-table[low])*(index-low);
    }

    private static Shot solveInternal(Ball ball, Target tgt, double x, double y, double robotYawDeg,
                                      boolean preview,boolean continuous) {
        final double psi = Math.toRadians(robotYawDeg);
        final double lat = (ball == Ball.POLLEN) ? -AXIS_LAT : AXIS_LAT;

        final double ax = x + AXIS_FWD * Math.cos(psi) - lat * Math.sin(psi);
        final double ay = y + AXIS_FWD * Math.sin(psi) + lat * Math.cos(psi);

        final double dx = goalX(tgt) - ax, dy = goalY(tgt) - ay;
        final double dAxis = Math.hypot(dx, dy);
        if (dAxis < 1e-6) return Shot.invalid();

        final double bearing = Math.atan2(dy, dx);

        double range = dAxis + setbackIn(ball, 70.0);
        double hood  = hoodAt(ball, index(range));
        range = dAxis + setbackIn(ball, hood);
        if(continuous) {
            hood=betweenEntries(ball==Ball.POLLEN?POLLEN_HOOD:NECTAR_HOOD,range);
            range=dAxis+setbackIn(ball,hood);
        }
        if (!preview && (range < TABLE_MIN_IN || range > TABLE_MAX_IN)) return Shot.invalid();

        final int i = index(range);
        hood = continuous?betweenEntries(ball==Ball.POLLEN?POLLEN_HOOD:NECTAR_HOOD,range):hoodAt(ball,i);
        double vLookup = continuous?betweenEntries(ball==Ball.POLLEN?POLLEN_V:NECTAR_V,range):speedAt(ball,i);
        // A/B: Pollen flywheel speed may come from SimShotMap instead of POLLEN_V. Speed only -
        // the hood keeps its measured value either way, because the graded hits the fitted speed
        // rests on were all taken at 69-70 degrees and cannot justify moving the hood.
        if (ball == Ball.POLLEN && POLLEN_RPM_SOURCE != PollenRpmSource.MEASURED) {
            double rpmWanted;
            switch (POLLEN_RPM_SOURCE) {
                case SIM_RAW:        rpmWanted = SimShotMap.simRpmFor(range); break;
                case CAD_CALIBRATED: rpmWanted = SimShotMap.cadRpmFor(range); break;
                default:             rpmWanted = SimShotMap.rpmFor(range);    break;
            }
            vLookup = rpmWanted * Math.PI * RobotHardware.SHOOTER_WHEEL_DIA_M
                    * RobotHardware.shooterEfficiency(false) / 60.0;
        }
        // Field-measured speed correction, after the A/B source selection so it applies either way.
        vLookup += speedTrimMs(ball);
        final double v = vLookup;
        final double conf = (ball == Ball.POLLEN) ? POLLEN_MAKE[i] : NECTAR_MAKE[i];
        if (!preview && conf < MIN_CONFIDENCE_PCT) return Shot.invalid();

        final double eff = RobotHardware.shooterEfficiency(ball == Ball.NECTAR);
        double rpm = 60.0 * v / (Math.PI * RobotHardware.SHOOTER_WHEEL_DIA_M * eff);
        final double bearingDeg = Math.toDegrees(bearing);
        double pivot = ShooterRed.AIM_SIGN * wrap180(robotYawDeg - bearingDeg);
        boolean nectar = ball == Ball.NECTAR;
        if (preview) {
            hood = HoodMap.clampHood(hood + (nectar ? ShooterRed.HOOD_TRIM_NECTAR : ShooterRed.HOOD_TRIM_POLLEN));
            return new Shot(false,wrap180(pivot + ShooterRed.AIM_TRIM_DEG),hood,0,range,bearingDeg,conf);
        }
        hood = HoodMap.clampHood(hood + (nectar ? ShooterRed.HOOD_TRIM_NECTAR : ShooterRed.HOOD_TRIM_POLLEN));
        return new Shot(true,wrap180(pivot + ShooterRed.AIM_TRIM_DEG),hood,rpm,range,bearingDeg,conf);
    }

    public static double[] sidewaysYawDeg(Target tgt, double x, double y) {
        final double dx = goalX(tgt) - x, dy = goalY(tgt) - y;
        final double d = Math.hypot(dx, dy);
        if (d <= AXIS_FWD) return null;
        final double beta = Math.atan2(dy, dx);
        final double half = Math.acos(AXIS_FWD / d);
        return new double[] { Math.toDegrees(beta + half), Math.toDegrees(beta - half) };
    }

    public static final double NEAR_SLOT_SWAP_IN = 25.0;

    public static double bestSidewaysYawDeg(Target tgt, double x, double y, double currentYawDeg) {
        double[] opts = sidewaysYawDeg(tgt, x, y);
        if (opts == null) return Double.NaN;

        int pollenNear = -1, anyValid = -1;
        double nearRange = Double.NaN;
        for (int i = 0; i < 2; i++) {
            Shot p = solve(Ball.POLLEN, tgt, x, y, opts[i]);
            Shot n = solve(Ball.NECTAR, tgt, x, y, opts[i]);
            if (!p.valid || !n.valid) continue;
            anyValid = i;
            if (p.rangeIn < n.rangeIn) { pollenNear = i; nearRange = p.rangeIn; }
        }
        if (pollenNear < 0) {
            if (anyValid >= 0) return opts[anyValid];
            return Math.abs(wrap180(opts[0] - currentYawDeg))
                    <= Math.abs(wrap180(opts[1] - currentYawDeg)) ? opts[0] : opts[1];
        }
        return (nearRange < NEAR_SLOT_SWAP_IN) ? opts[pollenNear] : opts[1 - pollenNear];
    }

    public static double divergenceDeg(Target tgt, double x, double y, double robotYawDeg) {
        Shot p = solve(Ball.POLLEN, tgt, x, y, robotYawDeg);
        Shot n = solve(Ball.NECTAR, tgt, x, y, robotYawDeg);
        if (!p.valid || !n.valid) return Double.NaN;
        return Math.abs(wrap180(p.bearingDeg - n.bearingDeg));
    }

    public static final double DUAL_MAX_DIVERGENCE_DEG = 6.0;

    public static boolean inDualZone(Target tgt, double x, double y, double robotYawDeg) {
        double d = divergenceDeg(tgt, x, y, robotYawDeg);
        return !Double.isNaN(d) && d <= DUAL_MAX_DIVERGENCE_DEG;
    }

    public static double dualTurretDeg(Target tgt, double x, double y, double robotYawDeg) {
        Shot p = solve(Ball.POLLEN, tgt, x, y, robotYawDeg);
        Shot n = solve(Ball.NECTAR, tgt, x, y, robotYawDeg);
        if (!p.valid || !n.valid) return Double.NaN;
        return wrap180(AIM_SIGN * (robotYawDeg - 0.5 * (p.bearingDeg + n.bearingDeg)) + AIM_TRIM_DEG);
    }

    // ---- firing modes ----------------------------------------------------

    public enum FireMode { SIMULTANEOUS, SEQUENTIAL }

    public static double faceOnYawDeg(Target tgt, double x, double y) {
        return Math.toDegrees(Math.atan2(goalY(tgt) - y, goalX(tgt) - x));
    }

    public static double yawForModeDeg(Target tgt, FireMode mode,
                                       double x, double y, double currentYawDeg) {
        return (mode == FireMode.SIMULTANEOUS)
                ? bestSidewaysYawDeg(tgt, x, y, currentYawDeg)
                : faceOnYawDeg(tgt, x, y);
    }

    public static boolean modeAchievable(Target tgt, FireMode mode, double x, double y) {
        double yaw = yawForModeDeg(tgt, mode, x, y, 0.0);
        if (Double.isNaN(yaw)) return false;
        return solve(Ball.POLLEN, tgt, x, y, yaw).valid
                && solve(Ball.NECTAR, tgt, x, y, yaw).valid;
    }

    public static FireMode bestMode(Target tgt, double x, double y) {
        if (modeAchievable(tgt, FireMode.SIMULTANEOUS, x, y)) return FireMode.SIMULTANEOUS;
        if (modeAchievable(tgt, FireMode.SEQUENTIAL,   x, y)) return FireMode.SEQUENTIAL;
        return null;
    }

    public static final class FirePlan {
        public final boolean valid;
        public final FireMode mode;
        public final double yawDeg;
        public final double sharedTurretDeg;
        public final Shot pollen, nectar;

        private FirePlan(boolean v, FireMode m, double yaw, double turret, Shot p, Shot n) {
            valid = v; mode = m; yawDeg = yaw; sharedTurretDeg = turret; pollen = p; nectar = n;
        }
        static FirePlan invalid() {
            return new FirePlan(false, null, Double.NaN, Double.NaN, Shot.invalid(), Shot.invalid());
        }
    }

    public static FirePlan plan(Target tgt, double x, double y, double currentYawDeg) {
        FireMode mode = bestMode(tgt, x, y);
        if (mode == null) return FirePlan.invalid();
        return planFor(tgt, mode, x, y, currentYawDeg);
    }

    public static FirePlan planFor(Target tgt, FireMode mode,
                                   double x, double y, double currentYawDeg) {
        double yaw = yawForModeDeg(tgt, mode, x, y, currentYawDeg);
        if (Double.isNaN(yaw)) return FirePlan.invalid();
        Shot p = solve(Ball.POLLEN, tgt, x, y, yaw);
        Shot n = solve(Ball.NECTAR, tgt, x, y, yaw);
        if (!p.valid || !n.valid) return FirePlan.invalid();
        double shared = (mode == FireMode.SIMULTANEOUS)
                ? dualTurretDeg(tgt, x, y, yaw) : Double.NaN;
        return new FirePlan(true, mode, yaw, shared, p, n);
    }

    // ---- vision ----------------------------------------------------------

    public static double[] sdkPoseToPedro(double sdkXIn, double sdkYIn, double sdkHeadingDeg) {
        return new double[] {
                sdkYIn + PEDRO_OFFSET_IN,
                PEDRO_OFFSET_IN - sdkXIn,
                wrap180(sdkHeadingDeg - 90.0)
        };
    }

    public static double[] pedroPoseToSdk(double pedroXIn, double pedroYIn, double pedroHeadingDeg) {
        return new double[] {
                PEDRO_OFFSET_IN - pedroYIn,
                pedroXIn - PEDRO_OFFSET_IN,
                wrap180(pedroHeadingDeg + 90.0)
        };
    }

    public static double[] diagramPoseToPedro(double xIn, double yIn, double headingDeg) {
        return new double[] { xIn + PEDRO_OFFSET_IN, yIn + PEDRO_OFFSET_IN, headingDeg };
    }

    public static double tagOffsetDeg(Target tgt, double x, double y,
                                      double robotYawDeg, double turretDeg) {
        double psi = Math.toRadians(robotYawDeg);
        double cx = x - RobotHardware.LIMELIGHT_BACK_IN * Math.cos(psi);
        double cy = y - RobotHardware.LIMELIGHT_BACK_IN * Math.sin(psi);
        double bore = robotYawDeg - AIM_SIGN * turretDeg;
        double toTag = Math.toDegrees(Math.atan2(tagY(tgt) - cy, tagX(tgt) - cx));
        return wrap180(toTag - bore);
    }

    public static double tagElevationDeg(Target tgt, double x, double y, double robotYawDeg) {
        double psi = Math.toRadians(robotYawDeg);
        double cx = x - RobotHardware.LIMELIGHT_BACK_IN * Math.cos(psi);
        double cy = y - RobotHardware.LIMELIGHT_BACK_IN * Math.sin(psi);
        double d = Math.hypot(tagX(tgt) - cx, tagY(tgt) - cy);
        return Math.toDegrees(Math.atan2(TAG_Z - RobotHardware.LIMELIGHT_HEIGHT_IN, d));
    }

    public static boolean tagInView(Target tgt, double x, double y,
                                    double robotYawDeg, double turretDeg) {
        if (Math.abs(tagOffsetDeg(tgt, x, y, robotYawDeg, turretDeg)) > RobotHardware.LIMELIGHT_HFOV_HALF) return false;
        double el = tagElevationDeg(tgt, x, y, robotYawDeg);
        return Math.abs(el - RobotHardware.LIMELIGHT_PITCH_DEG) <= RobotHardware.LIMELIGHT_VFOV_HALF;
    }

    public static double expectedMakePct(Ball ball, double rangeIn) {
        int i = index(rangeIn);
        return (ball == Ball.POLLEN) ? POLLEN_MAKE[i] : NECTAR_MAKE[i];
    }

    private static double hoodAt(Ball b, int i)  { return (b == Ball.POLLEN) ? POLLEN_HOOD[i] : NECTAR_HOOD[i]; }
    private static double speedAt(Ball b, int i) { return (b == Ball.POLLEN) ? POLLEN_V[i]    : NECTAR_V[i];    }

    private static int index(double rangeIn) {
        int i = (int) Math.round(rangeIn - TABLE_MIN_IN);
        if (i < 0) i = 0;
        if (i >= POLLEN_HOOD.length) i = POLLEN_HOOD.length - 1;
        return i;
    }

    public static double wrap180(double deg) {
        double a = (deg + 180.0) % 360.0;
        if (a < 0) a += 360.0;
        return a - 180.0;
    }
}
