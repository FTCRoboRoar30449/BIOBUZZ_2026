package org.firstinspires.ftc.teamcode.robot.intake;

/** One timed pulse per accepted nectar crossing, even if the sensor stays blocked. */
public final class NectarGate {
    public static final double CLOSED = 0.3100, OPEN = 0.5267;
    public static final int DEFAULT_HOLD_MS = 1000;
    private long until;
    private boolean triggered;

    public void observe(boolean inside, boolean nectar, long nowMs, long durationMs) {
        if (!inside) {
            rearm();
        } else if (!triggered && !nectar) {
            // A new pass must not inherit the previous ball's open route.
            until = 0;
        } else if (!triggered) {
            triggered = true;
            until = nowMs + Math.max(0, Math.min(15000, durationMs));
        }
    }

    public boolean open(long nowMs) { return until != 0 && nowMs < until; }

    public void rearm() { triggered = false; }

    public void reset() {
        triggered = false;
        until = 0;
    }
}
