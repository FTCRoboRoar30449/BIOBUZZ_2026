package org.firstinspires.ftc.teamcode.calibration.robot;

/** Shared collection defaults for MechController. */
final class IntakeProfile {
    static final double ASSIST = 0.60, HOLD = 0.0;
    static final double INDEXER = 1.0, REVERSE = 0.20;
    static final long ADVANCE_MS = 125;
    static final int NECTAR_BED_MM = 18, NECTAR_FEED_MS = 1700;
    static final long REVERSE_AFTER_INTAKE_MS = 500;

    // Start once at collection end. The belt has a separate advance deadline.
    static final class ReverseHold {
        private long end;
        void begin(long nowMs) { end = nowMs + REVERSE_AFTER_INTAKE_MS; }
        boolean active(long nowMs) { return end != 0 && nowMs < end; }
        void cancel() { end = 0; }
    }
}
