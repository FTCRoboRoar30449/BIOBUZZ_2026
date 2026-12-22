package org.firstinspires.ftc.teamcode.robot.intake;

/** Shared collection defaults for MechController. */
public final class IntakeProfile {
    private IntakeProfile() {}
    public static final double ASSIST = 0.60, HOLD = 0.0;
    public static final double INDEXER = 1.0, REVERSE = 0.20;
    public static final long ADVANCE_MS = 125;
    public static final int NECTAR_BED_MM = 18, NECTAR_FEED_MS = 1700;
    public static final long REVERSE_AFTER_INTAKE_MS = 500;

    // Start once at collection end. The belt has a separate advance deadline.
    public static final class ReverseHold {
        private long end;
        public void begin(long nowMs) { end = nowMs + REVERSE_AFTER_INTAKE_MS; }
        public boolean active(long nowMs) { return end != 0 && nowMs < end; }
        public void cancel() { end = 0; }
    }
}
