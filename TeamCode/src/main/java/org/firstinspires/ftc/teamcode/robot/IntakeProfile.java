package org.firstinspires.ftc.teamcode.robot;

/** Shared match and bench defaults. Each controller owns its own pass timer. */
final class IntakeProfile {
    static final int CRUISE_PERCENT = 90;
    static final double CRUISE = CRUISE_PERCENT / 100.0, SLOW = 0.20, HOLD = 0.0;
    static final double INDEXER = 0.80, REVERSE = 0.20;
    static final double TRIGGER_MM = 22, ENTER_MM = 18, CLEAR_MM = 24;
    static final long SLOW_MS = 100, ADVANCE_MS = 300;

    // Nectar Cycle Test and match nectar lane. Independent of pollen tuning.
    static final int NECTAR_CRUISE = CRUISE_PERCENT, NECTAR_SLOW = 20, NECTAR_INDEX = 100, NECTAR_REVERSE = 20;
    static final int NECTAR_TRIGGER_MM = 22, NECTAR_SLOW_MS = 200, NECTAR_ADVANCE_MS = 125;
    static final int NECTAR_BED_MM = 18, NECTAR_FEED_MS = 1700;
    static final long REVERSE_AFTER_INTAKE_MS = 500;

    // Start once at collection end. The belt has a separate advance deadline.
    static final class ReverseHold {
        private long end;
        void begin(long nowMs) { end = nowMs + REVERSE_AFTER_INTAKE_MS; }
        boolean active(long nowMs) { return end != 0 && nowMs < end; }
        void cancel() { end = 0; }
    }

    private boolean latched;
    private long startMs = Long.MIN_VALUE;

    void reset() {
        latched = false;
        startMs = Long.MIN_VALUE;
    }

    boolean slow(long now, boolean near, boolean clear, long duration) {
        if (near && !latched) {
            startMs = now;
            latched = true;
        }
        if (!near && clear) latched = false;
        return duration <= 0 ? latched : startMs != Long.MIN_VALUE && now - startMs < duration;
    }
}
