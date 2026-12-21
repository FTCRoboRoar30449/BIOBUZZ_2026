package org.firstinspires.ftc.teamcode.calibration.robot;

import org.firstinspires.ftc.teamcode.robot.intake.IntakeConstants;

/** Start the V1 calibration pages at the V2 settings. Edits stay local to calibration. */
final class IntakeProfile {
    static final double CRUISE = IntakeConstants.CRUISE, SLOW = IntakeConstants.SLOW, HOLD = 0.0;
    static final double INDEXER = IntakeConstants.CONVEYOR, REVERSE = 0.0;
    static final double TRIGGER_MM = IntakeConstants.SLOW_MM, ENTER_MM = IntakeConstants.ENTER_MM;
    static final double CLEAR_MM = IntakeConstants.CLEAR_MM;
    static final long SLOW_MS = IntakeConstants.SLOW_MS, ADVANCE_MS = IntakeConstants.FINAL_ADVANCE_MS;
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
