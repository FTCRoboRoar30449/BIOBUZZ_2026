package org.firstinspires.ftc.teamcode.robot;

import java.util.Locale;

/**
 * The arithmetic behind {@link ShotTunerRed}: where each pose is, what a grade means, how much of a
 * low shot the battery already explains, and what correction is left over.
 *
 * <p><b>Deliberately free of every other class here.</b> It imports only {@code Locale}, so it
 * compiles and runs on the desktop under {@code java -ea} against {@code ShotTuneModelTest}.
 * {@code PreparedTurretAim}, {@code CellShotTable} and {@code ShotLoadTravel} all reach
 * {@code RobotHardware} transitively and so cannot be tested that way at all - their test files no
 * longer compile. Keep this one standing alone.
 *
 * <p><b>The one thing to understand before changing anything here.</b> A slow flywheel and a low
 * shot are the same observation. At 30 in a 3.5% speed shortfall drops the ball about 100 mm at the
 * grading plane, which is exactly the displacement a "way too low" call means - and shots on this
 * robot have been leaving at 96-97% of target on an 11.2-11.8 V pack. Correcting a graded low shot
 * without first subtracting what the measured speed already accounts for tunes the battery instead
 * of the robot, and does it worst on the last ball of a volley, where the wheel is furthest behind
 * and the data matters most. That subtraction is {@link #attributableMm}, and it is the reason
 * per-ball grading is safe at all.
 */
final class ShotTuneModel {

    // ---------------------------------------------------------------- poses

    /**
     * One station: where to drive the robot, plus the POLLEN shot from there for reference.
     *
     * <p><b>The reference values are POLLEN only.</b> The two barrels sit 200 mm apart across the
     * robot, so the same floor position is a different shot for each: at pose 1 the POLLEN range is
     * 29.6 in and the NECTAR range is 32.5. The first field run recorded exactly 32.5 for its NECTAR
     * shot, which is what caught this. Never key a correction or a telemetry readout off these
     * fields for a NECTAR shot - solve the live lane instead.
     */
    static final class Pose {
        final int index;
        final double x, y, headingDeg, rangeIn, turretDeg, hoodDeg;
        final boolean inPocket;

        Pose(int index, double x, double y, double headingDeg,
             double rangeIn, double turretDeg, double hoodDeg, boolean inPocket) {
            this.index = index;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.rangeIn = rangeIn;
            this.turretDeg = turretDeg;
            this.hoodDeg = hoodDeg;
            this.inPocket = inPocket;
        }
    }

    /**
     * Twelve stations spanning 16.8 to 43.4 in against a 15-46 in table, with the largest interior
     * gap 4.6 in - about 45 rpm at the table's 10 rpm/in, so no stretch is badly unconstrained.
     *
     * <p>Range, turret and hood are the live solver's own output at each pose, transcribed rather
     * than recomputed here. Recomputing them would put a second copy of the aim triangle in the
     * codebase, free to drift from the one that actually fires.
     *
     * <p>Five sit inside the {@code RedShotMap} pocket and seven outside it, which is the split that
     * matters: inside is where this robot scores today and outside is where it fails. Poses 6 and 7
     * are poses 1 and 2 rotated out of the pocket in opposite directions, so the pocket's own
     * correction can be isolated with range barely changed. Poses 11 and 12 are the reachable ends
     * of the table - without them a fit over the rest extrapolates 7.7 in short and 7.1 in long, and
     * extrapolating past measured ground is what produced every conclusion this work has had to
     * retract.
     */
    static final Pose[] POSES = {
            new Pose(1,  48, 24,  90, 29.6, -14.6, 73.4, true),
            new Pose(2,  60, 24,  90, 29.0,   9.5, 74.0, true),
            new Pose(3,  72, 24,  90, 33.2,  30.7, 72.0, true),
            new Pose(4,  54, 30,  90, 22.7,  -3.4, 77.0, true),
            new Pose(5,  66, 18,  90, 36.2,  17.4, 71.0, true),
            new Pose(6,  48, 24,  60, 31.7,  19.3, 73.0, false),
            new Pose(7,  60, 24, 120, 27.3, -25.5, 74.7, false),
            new Pose(8,  42, 20,  75, 36.0,  -5.4, 71.0, false),
            new Pose(9,  78, 26, 105, 33.7,  25.4, 72.0, false),
            new Pose(10, 60, 14,  90, 38.9,   7.0, 70.0, false),
            new Pose(11, 56, 36,  90, 16.8,   2.5, 80.0, false),
            new Pose(12, 40, 12,  90, 43.4, -20.9, 68.0, false),
    };

    /** The solver's own table bounds. Outside these it refuses to fire, so a grade means nothing. */
    static final double TABLE_MIN_IN = 15.0, TABLE_MAX_IN = 46.0;

    static boolean rangeUsable(double rangeIn) {
        return !Double.isNaN(rangeIn) && rangeIn >= TABLE_MIN_IN && rangeIn <= TABLE_MAX_IN;
    }

    // --------------------------------------------------------- sensitivities

    private static final double[] ANCHOR_IN = {24, 30, 36, 42};

    /**
     * Millimetres of arrival height per 50 rpm, and of arrival lateral per degree of turret, both
     * measured at the grading plane rather than assumed.
     *
     * <p>Hood has no entry here on purpose. Its effect on arrival height is weak and changes sign:
     * +22 mm/deg at 24 in, -7 at 30 and 36, -37 at 42. Raising the hood starts the ball steeper but
     * slows it horizontally and gives gravity longer to act, and past about 30 in the second effect
     * wins. Driving hood from a high/low call would therefore help at one range and fight the
     * operator at another. Hood sets entry angle; speed sets arrival height.
     */
    private static final double[] MM_PER_50_RPM = {29, 45, 47, 64};
    private static final double[] MM_PER_DEG_TURRET = {11, 13, 16, 19};

    /** Linear between the anchors, flat outside them - never extrapolated into nonsense. */
    private static double interpolate(double[] values, double rangeIn) {
        if (rangeIn <= ANCHOR_IN[0]) return values[0];
        int last = ANCHOR_IN.length - 1;
        if (rangeIn >= ANCHOR_IN[last]) return values[last];
        for (int i = 0; i < last; i++) {
            if (rangeIn <= ANCHOR_IN[i + 1]) {
                double span = ANCHOR_IN[i + 1] - ANCHOR_IN[i];
                double f = (rangeIn - ANCHOR_IN[i]) / span;
                return values[i] + f * (values[i + 1] - values[i]);
            }
        }
        return values[last];
    }

    static double mmPerRpm(double rangeIn) { return interpolate(MM_PER_50_RPM, rangeIn) / 50.0; }

    static double mmPerDegTurret(double rangeIn) { return interpolate(MM_PER_DEG_TURRET, rangeIn); }

    // ------------------------------------------------------ voltage evidence

    /**
     * Why a shot left slower than commanded - which decides what, if anything, to correct.
     *
     * <p>Ratio alone cannot tell these apart, and the first field run proved it: a NECTAR shot left
     * at 95.1% of a 3200 rpm target on a <b>12.14 V</b> pack. Graded on ratio alone that is "partly
     * the battery", and about 150 mm of any low call would have been credited to a pack that was
     * perfectly healthy. It is not sag at all - the table is asking for speed the motor does not
     * deliver. Adding rpm offset would make it worse, by commanding even more unreachable speed.
     */
    enum Band {
        /** Within 2% of target, or no reading at all: the grade is about the shot. */
        CLEAN,
        /** Slow on a sagging pack, but not badly: subtract what the speed explains, correct the rest. */
        PACK_LOW,
        /** Slow on a flat pack: this measured the battery. Correct nothing. */
        PACK_FLAT,
        /** Slow on a healthy pack: the commanded speed is unreachable. A table or mechanism fault. */
        SHORTFALL
    }

    /**
     * Below this the pack is genuinely sagging; at or above it a slow wheel is the shooter's fault,
     * not the battery's. Shots have been observed at 96-97% across 11.2-11.8 V, and at 95% on 12.14 V.
     */
    static final double PACK_LOW_V = 11.5, PACK_FLAT_V = 10.5;

    private static boolean usable(double rpm) { return !Double.isNaN(rpm) && rpm > 0; }

    /**
     * A missing reading maps to {@link Band#CLEAN}, never {@link Band#BATTERY}. Absence of evidence
     * is not evidence of a flat pack, and the opposite choice would freeze every correction the
     * first time a speed sample is dropped.
     */
    static Band band(double rpmCmd, double rpmHit, double volts) {
        if (!usable(rpmCmd) || !usable(rpmHit)) return Band.CLEAN;
        if (rpmHit / rpmCmd >= 0.98) return Band.CLEAN;
        // An unknown voltage is read as healthy, so a shortfall is never silently blamed on a pack
        // nobody measured.
        if (!usable(volts) || volts >= PACK_LOW_V) return Band.SHORTFALL;
        return volts >= PACK_FLAT_V ? Band.PACK_LOW : Band.PACK_FLAT;
    }

    /** True when this band must not move the rpm offset. */
    static boolean blocksVertical(Band b) { return b == Band.PACK_FLAT || b == Band.SHORTFALL; }

    /**
     * Plain words for the driver station, because it is read at the field mid-session. The remedies
     * differ - charge it, or fix the table - so the two slow bands must not read the same.
     */
    static String diagnosis(Band b) {
        switch (b) {
            case PACK_LOW:  return "battery low, only part of this is the shot";
            case PACK_FLAT: return "battery flat - change it, nothing tuned";
            case SHORTFALL: return "shooter cannot reach this speed - nothing tuned";
            default:        return "good";
        }
    }

    /**
     * Signed displacement at the grading plane caused by the wheel alone. Negative when the wheel
     * ran slow, which is the case that masquerades as "too low".
     */
    static double attributableMm(double rangeIn, double rpmCmd, double rpmHit) {
        if (!usable(rpmCmd) || !usable(rpmHit)) return 0;
        return (rpmHit - rpmCmd) * mmPerRpm(rangeIn);
    }

    // ------------------------------------------------------------- grading

    /** Where the ball crossed the plane, vertically. A ball cannot be both. */
    enum Vert { NONE, HIGH, LOW }

    /** Where the ball crossed the plane, laterally. */
    enum Horiz { NONE, LEFT, RIGHT }

    /** The learned correction for one bucket, carried on top of whatever the solver answers. */
    static final class Offset {
        double turretDeg, rpm;
        /**
         * Hood trim, degrees. <b>Never moved by a grade</b> - only by hand.
         *
         * <p>Hood is a weak and sign-flipping lever for arrival height: +22 mm/deg at 24 in, -7 at
         * 30 and 36, -37 at 42. Driving it from a high/low call would help at one range and fight
         * the operator at another, which is why {@link #grade} leaves it alone. But that argument is
         * against <i>automatic</i> correction, not against the operator changing it deliberately -
         * and 94 graded balls were fired at a hood that never moved, so whether 71 deg is right at
         * this pose is the one question that data cannot answer.
         */
        double hoodDeg;
    }

    /**
     * A "way too" call, in millimetres at the plane. Roughly a third of the 508 mm mouth, which is
     * what the operator means by it. Repeating a call corrects again rather than doubling the step.
     */
    static final double STEP_MM = 100;

    /**
     * Keyed by range and turret, never by pose index, because pose identity does not generalise and
     * these two do - they are what the shot tables and the simulator are both indexed on.
     *
     * <p>Heading needs no key of its own. The aim triangle is struck from the shooter cage, 105 mm
     * forward and 100 mm right of centre, so rotating in place swings the barrel about the robot's
     * origin and changes the barrel-to-target distance and the turret angle that closes it. Nothing
     * else about the shot changes: the same ball leaves the same barrel at the same elevation into
     * the same CELL. Poses 1 and 6 are the test - same x and y, 30 degrees apart, 29.6 in/-14.6 deg
     * against 31.7 in/+19.3 deg. If heading carried any effect beyond those two, those poses would
     * still disagree after this keying removes them.
     *
     * <p>Buckets are 2 in by 15 deg, which separates eleven of the twelve poses. Poses 3 and 9 share
     * one, and that is intended rather than tolerated: same range and same turret at two different
     * headings <i>should</i> want the same correction, so a disagreement there is exactly what would
     * falsify the paragraph above.
     */
    static long bucket(double rangeIn, double turretDeg) {
        long r = Math.round(rangeIn / 2.0);
        long t = Math.round(turretDeg / 15.0);
        return r * 1000L + t;
    }

    /** Twelve poses need eleven buckets; 32 leaves room to add stations without touching this. */
    private static final int CAPACITY = 32;
    private final long[] keys = new long[CAPACITY];
    private final Offset[] offsets = new Offset[CAPACITY];
    private final boolean[] hasScored = new boolean[CAPACITY];
    private int count;

    private int slot(double rangeIn, double turretDeg) {
        long key = bucket(rangeIn, turretDeg);
        for (int i = 0; i < count; i++) {
            if (keys[i] == key) return i;
        }
        if (count == CAPACITY) return -1;
        keys[count] = key;
        offsets[count] = new Offset();
        return count++;
    }

    /**
     * Snapshot of one bucket, so a grade entered by mistake can be put back exactly as it was.
     * Taking a correction back matters more than it sounds: an operator who cannot undo will stop
     * trusting the numbers and start second-guessing every press.
     */
    double[] snapshot(double rangeIn, double turretDeg) {
        Offset o = offsetFor(rangeIn, turretDeg);
        int i = slot(rangeIn, turretDeg);
        return new double[] { o.turretDeg, o.rpm, i >= 0 && hasScored[i] ? 1 : 0, o.hoodDeg };
    }

    void restore(double rangeIn, double turretDeg, double[] snap) {
        if (snap == null) return;
        int i = slot(rangeIn, turretDeg);
        if (i < 0) return;
        offsets[i].turretDeg = snap[0];
        offsets[i].rpm = snap[1];
        hasScored[i] = snap[2] != 0;
        if (snap.length > 3) offsets[i].hoodDeg = snap[3];
    }

    /** The live correction for this shot. Mutable and shared, so the caller sees later grades. */
    Offset offsetFor(double rangeIn, double turretDeg) {
        int i = slot(rangeIn, turretDeg);
        return i < 0 ? new Offset() : offsets[i];
    }

    /**
     * 100 mm until this bucket has scored once, then 50 mm for good.
     *
     * <p>Not polish. A 100 mm press is 111 rpm at 30 in and 78 at 42, so full steps alone bracket the
     * scoring window's edge to about +-110 rpm - and the simulator claims windows anywhere between 56
     * and 634 rpm wide, which +-110 cannot tell apart. Halving after the first score brackets the
     * edge to about +-55 rpm, which can. Window width, real against simulated, is half of what this
     * whole exercise is for: a real window as wide as the simulator claims means the remaining error
     * is systematic, and a much narrower one means the simulator's CELL restitution is wrong. Those
     * call for opposite next steps and nothing measured so far separates them.
     */
    double stepMm(double rangeIn, double turretDeg) {
        int i = slot(rangeIn, turretDeg);
        return i >= 0 && hasScored[i] ? STEP_MM / 2 : STEP_MM;
    }

    /**
     * Fold one graded ball into this bucket's correction.
     *
     * <p>Lateral calls move the turret and vertical calls move the speed; the hood is never touched
     * by a grade. An off-table range is ignored rather than bucketed, since the solver refuses to
     * fire there and the grade describes a shot that was never aimed.
     */
    void grade(double rangeIn, double turretDeg, double rpmCmd, double rpmHit, double volts,
               Vert v, Horiz h, boolean scored) {
        if (!rangeUsable(rangeIn)) return;
        int i = slot(rangeIn, turretDeg);
        if (i < 0) return;
        if (scored) hasScored[i] = true;

        Band b = band(rpmCmd, rpmHit, volts);
        Offset o = offsets[i];
        double step = hasScored[i] ? STEP_MM / 2 : STEP_MM;

        // Lateral: speed does not move a ball sideways, so voltage never enters here.
        if (h == Horiz.LEFT) o.turretDeg -= step / mmPerDegTurret(rangeIn);
        else if (h == Horiz.RIGHT) o.turretDeg += step / mmPerDegTurret(rangeIn);

        // Lateral still applies on every band above: a flat pack does not push a ball sideways.
        if (v == Vert.NONE || blocksVertical(b)) return;
        // Signed so that LOW means "needs more height" and so more speed.
        double callMm = v == Vert.LOW ? step : -step;
        if (b == Band.PACK_LOW) {
            // attributableMm is negative for a slow wheel, so this shrinks a LOW call. Clamping at
            // zero stops a large shortfall from inverting the operator's call into its opposite.
            double residual = callMm + attributableMm(rangeIn, rpmCmd, rpmHit);
            callMm = v == Vert.LOW ? Math.max(0, residual) : Math.min(0, residual);
        }
        o.rpm += callMm / mmPerRpm(rangeIn);
    }

    // --------------------------------------------------------- persistence

    /**
     * The learned offsets as text, one bucket per line: {@code key turret rpm scored}.
     *
     * <p>Reading and writing the file is the OpMode's job, not this class's - keeping
     * {@code java.io} out of here is what lets the whole model run on the desktop under
     * {@code java -ea}. This only turns the state into a string and back.
     */
    String export() {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < count; i++) {
            if (offsets[i].turretDeg == 0 && offsets[i].rpm == 0 && offsets[i].hoodDeg == 0
                    && !hasScored[i]) continue;
            b.append(keys[i]).append(' ')
             .append(offsets[i].turretDeg).append(' ')
             .append(offsets[i].rpm).append(' ')
             .append(hasScored[i] ? 1 : 0).append(' ')
             .append(offsets[i].hoodDeg).append('\n');
        }
        return b.toString();
    }

    /**
     * Restore what {@link #export} wrote. Anything unparseable is skipped rather than thrown:
     * a half-written file from a session that lost power must not stop the next one from starting,
     * and a tuning offset is not worth an exception on the field.
     *
     * @return how many buckets were restored
     */
    int load(String text) {
        if (text == null) return 0;
        int restored = 0;
        String[] lines = text.split("\n");
        for (int i = 0; i < lines.length; i++) {
            String[] f = lines[i].trim().split(" +");
            // Four fields is the original format, written before the hood trim existed. Read it
            // rather than discard it: a file from yesterday's session is still worth having.
            if (f.length != 4 && f.length != 5) continue;
            try {
                long key = Long.parseLong(f[0]);
                double t = Double.parseDouble(f[1]);
                double r = Double.parseDouble(f[2]);
                boolean scored = !"0".equals(f[3]);
                double h = f.length == 5 ? Double.parseDouble(f[4]) : 0;
                if (Double.isNaN(t) || Double.isNaN(r) || Double.isNaN(h)) continue;
                if (count == CAPACITY) break;
                int slot = -1;
                for (int j = 0; j < count; j++) if (keys[j] == key) slot = j;
                if (slot < 0) {
                    slot = count++;
                    keys[slot] = key;
                    offsets[slot] = new Offset();
                }
                offsets[slot].turretDeg = t;
                offsets[slot].rpm = r;
                offsets[slot].hoodDeg = h;
                hasScored[slot] = scored;
                restored++;
            } catch (NumberFormatException skip) {
                // A corrupt line is one lost bucket, not a lost session.
            }
        }
        return restored;
    }

    /** Buckets currently carrying a correction, for the operator to see what was reloaded. */
    int tunedCount() {
        int n = 0;
        for (int i = 0; i < count; i++) {
            if (offsets[i].turretDeg != 0 || offsets[i].rpm != 0 || offsets[i].hoodDeg != 0) n++;
        }
        return n;
    }

    // ------------------------------------------------------------- logging

    private static String name(Vert v) { return v == Vert.NONE ? "none" : v == Vert.HIGH ? "high" : "low"; }

    private static String name(Horiz h) { return h == Horiz.NONE ? "none" : h == Horiz.LEFT ? "left" : "right"; }

    /**
     * One shot as a single {@code key=value} line for the run log, in the same style as the existing
     * {@code LAUNCH_SPEED} line. {@link MechController#logShot} prefixes {@code SHOT }, so a session
     * extracts with {@code grep '^SHOT ' RR-*.log}.
     *
     * <p>Nothing derivable is recorded. No ratio, no suspect flag, no attributable displacement, no
     * ball count, no stage - each is a function of fields already on the line, and a stored derived
     * field is one that can end up disagreeing with its own inputs.
     *
     * <p>{@code volts} and {@code hit} are restated here rather than joined from the neighbouring
     * {@code LAUNCH_SPEED} line, because the grade arrives seconds after the launch - the operator
     * has to watch the ball land and press buttons - so intervening state and button lines separate
     * the two, and reconstructing which launch a grade belongs to is harder than repeating 14 bytes.
     */
    static String shotLine(int pose, double x, double y, double hdg, double range,
                           String ball, int idx, double turret, double hood, double rpm,
                           Offset off, Vert v, Horiz h, boolean scored,
                           double volts, double rpmHit) {
        return String.format(Locale.US,
                "pose=%d x=%.1f y=%.1f hdg=%.1f range=%.1f ball=%s idx=%d"
                        + " turret=%.1f hood=%.1f rpm=%.0f toff=%.1f roff=%.0f hoff=%.1f"
                        + " gv=%s gh=%s in=%s volts=%.2f hit=%.0f",
                pose, x, y, hdg, range, ball, idx,
                turret, hood, rpm, off.turretDeg, off.rpm, off.hoodDeg,
                name(v), name(h), scored, volts, rpmHit);
    }
}
