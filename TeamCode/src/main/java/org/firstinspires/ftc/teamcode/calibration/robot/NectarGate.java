package org.firstinspires.ftc.teamcode.calibration.robot;

/** One timed pulse per accepted nectar crossing, even if the sensor stays blocked. */
final class NectarGate {
    static final int DEFAULT_HOLD_MS = 1000;
    private long until;
    private boolean triggered;

    void observe(boolean inside, boolean nectar, long nowMs, long durationMs) {
        if (!inside) {
            rearm();
        } else if (nectar && !triggered) {
            triggered = true;
            until = nowMs + Math.max(0, Math.min(15000, durationMs));
        }
    }

    boolean open(long nowMs) { return until != 0 && nowMs < until; }

    void rearm() { triggered = false; }

    void reset() {
        triggered = false;
        until = 0;
    }
}
