package org.firstinspires.ftc.teamcode.field;

/**
 * Pollen flywheel speed against range for the Red audience CELL: the simulator's slope, anchored to
 * the robot's own graded hits.
 *
 * <p><b>Live.</b> {@code ShooterRed.USE_SIM_POLLEN_TABLE} selects {@link #rpmFor} in place of the
 * {@code POLLEN_V} lookup, for Pollen only. The hood is NOT taken from here - {@code POLLEN_HOOD}
 * still sets it. Set that flag false to go back to {@code POLLEN_V} entirely.
 *
 * <p><b>History, because it matters for trusting this.</b> The simulator originally produced a
 * minimum-power solution: the lowest speed that still just cleared the CELL mouth, with a flatter
 * hood to match. Shot on the real robot it fell well short, for three compounding reasons - the
 * assumed 0.435 exit efficiency is nearer 0.413 in reality, the table was indexed to the mouth floor
 * while the solver measures range to a point 3.5 in nearer, and a minimum-power solution carries no
 * headroom at all, so any unmodelled loss puts the ball under the lip rather than merely short.
 *
 * <p>What survived that test is the <b>slope</b>, which three independent sources agree on, and
 * which is the part a simulator is actually good for. What did not survive is the absolute level,
 * now taken from the robot instead. The hood law is kept here for reference only and is not used.
 *
 * <p>Caveats that remain: the fit's ground truth spans only four distinct ranges between 28 and 41
 * in, so {@link #trusted} is generous about what counts as measured; the simulator imparts no
 * backspin and its CELL restitution is estimated; and Nectar was never swept, so nothing here
 * applies to it.
 */
public final class SimShotMap {

    private SimShotMap() {}

    /**
     * Anchored to the robot, not to the simulator.
     *
     * <p>The slope is the one three independent sources agree on: the simulator's fit over its
     * reproducible range bins gave 10.080 rpm/in, and {@code RedShotMap}'s own hand-measured local
     * correction is +10 rpm/in. The intercept is fitted to the 20 graded POLLEN HITs in
     * {@code Robot Hardware/ShotRoute/Adaptive-confirmed.csv} with the slope held fixed: intercept
     * 2731, standard deviation 23 rpm, residual rms 23 rpm and worst residual 73 rpm.
     *
     * <p>The slope is held rather than fitted because the ground truth cannot support fitting it:
     * there are only four distinct ranges, 14 of the 20 shots sit at one of them, and rpm is not
     * monotonic across them. A free two-parameter fit returns 3.3 rpm/in, which is noise.
     *
     * <p>The simulator's own intercept was 2576. Shooting that on the real robot fell well short,
     * which is what produced the 155 rpm correction now baked in here. Implied real exit efficiency
     * is about 0.413 against the 0.435 in RobotHardware.
     */
    public static final double RPM_INTERCEPT = 2731.0;
    public static final double RPM_PER_INCH = 10.080;

    /**
     * The simulator's own intercept, before the robot corrected it. Kept so the two can be compared
     * on the field rather than on paper: this is the one that fell short.
     */
    public static final double SIM_RPM_INTERCEPT = 2576.0;

    /**
     * Derived 31 Dec from the CAD geometry, constrained to a 30 degree descending entry.
     *
     * <p><b>Two corrections went into this.</b> First, every earlier simulation released the ball
     * from 0.493 m, the engine's generic {@code chassis_top + 0.31}; Robot parts.csv puts the Pollen
     * flywheel axle at 372.61 mm above the floor (Z = 0 is the floor), so the real release is near
     * 0.400 m. The team's own dimensioned drawing agrees, marking 14.192 in = 0.360 m.
     *
     * <p>Second, and larger: the first CAD pass optimised only for "the ball ends up in the CELL".
     * That accepted shots arriving flat or still rising - measured entries of -20 and +1 degrees -
     * because they happened to stay in. It produced 2881 + 8.490/in, about 125 rpm hot, and a
     * visibly too-shallow trajectory. ShooterRed's own table is solved for a 30 degree entry, and
     * the team's drawing marks 45 and 60 degree entries, so entry angle is a constraint, not a free
     * outcome. This law solves for passing through the mouth centre AND arriving 30 degrees below
     * horizontal: R^2 0.995 over 15-46 in, residual rms 5.7 rpm.
     *
     * <p>It lands only about +27 rpm above POLLEN_V, and the hood angles it implies (79.6, 76.7,
     * 74.0, 71.6, 69.4 at 18/24/30/36/42 in) match POLLEN_HOOD within about a degree everywhere.
     * That is a validation of the existing table rather than a replacement for it: the hood
     * schedule should NOT be changed on the strength of this.
     */
    public static final double CAD_RPM_INTERCEPT = 2754.0;
    public static final double CAD_RPM_PER_INCH = 8.574;

    /** CAD-geometry calibration: window-midpoint speed at this range. */
    public static double cadRpmFor(double rangeIn) {
        return CAD_RPM_INTERCEPT + CAD_RPM_PER_INCH * rangeIn;
    }

    /** The measured span. Outside 18-44 in, {@link #cadRpmFor} extrapolates. */
    public static final double CAD_MIN_IN = 18, CAD_MAX_IN = 44;

    /** The span the fit was measured over. Outside it {@link #rpmFor} is extrapolation. */
    public static final double TRUSTED_MIN_IN = 15.7;
    public static final double TRUSTED_MAX_IN = 43.3;

    /**
     * The simulator's hood-versus-range law. <b>Not used by {@code ShooterRed}</b>, which keeps its
     * own measured {@code POLLEN_HOOD} table.
     *
     * <p>It is kept only for reference. The 20 graded HITs used 69 to 70 degrees across 28 to 41
     * inches - effectively flat - so the real data cannot validate this slope or any other, and
     * commanding it was part of why the first field test fell short.
     */
    private static final double HOOD_AT_ZERO_DEG = 80.8;
    private static final double HOOD_PER_INCH = -0.435;

    /**
     * Least flywheel speed, rpm, that still arrives at this range. Monotone in range by
     * construction, unlike the raw simulation grid.
     */
    public static double rpmFor(double rangeIn) {
        return RPM_INTERCEPT + RPM_PER_INCH * rangeIn;
    }

    /** The simulator's uncorrected speed at this range, for side-by-side field comparison. */
    public static double simRpmFor(double rangeIn) {
        return SIM_RPM_INTERCEPT + RPM_PER_INCH * rangeIn;
    }

    /**
     * Launch elevation for the least-power shot, degrees. <b>This is launch elevation, not the hood
     * plate angle {@link org.firstinspires.ftc.teamcode.robot.HoodMap} works in</b>; see the class
     * comment before feeding it to {@code HoodMap.pollenPos}.
     */
    public static double launchElevationFor(double rangeIn) {
        return HOOD_AT_ZERO_DEG + HOOD_PER_INCH * rangeIn;
    }

    /** Whether this range was actually measured, rather than extrapolated from the fit. */
    public static boolean trusted(double rangeIn) {
        return rangeIn >= TRUSTED_MIN_IN && rangeIn <= TRUSTED_MAX_IN;
    }

    /**
     * Beyond about 47 in the geometry forces a flat, fast shot: arrivals climb from under 1.4 m/s
     * to 1.3-2.6 m/s and cannot be made gentle at any hood angle. Shots past here are expected to
     * bounce out more often whatever the table says.
     */
    public static final double GENTLE_ARRIVAL_MAX_IN = 47.0;

    public static boolean gentleArrivalPossible(double rangeIn) {
        return rangeIn <= GENTLE_ARRIVAL_MAX_IN;
    }
}
