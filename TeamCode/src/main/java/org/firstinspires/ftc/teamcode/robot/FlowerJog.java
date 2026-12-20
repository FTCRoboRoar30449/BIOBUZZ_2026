package org.firstinspires.ftc.teamcode.robot;

/** Hold a manual command between taps. Only the calibration test may explore the full SDK command range. */
final class FlowerJog {
    private int previous;
    private long repeatAt;
    static final double MIN = 0.0, MAX = 1.0;
    private double position;
    private boolean singleStep;
    boolean active, marked;
    double lastMark = Double.NaN;

    double update(long now, boolean enabled, int direction, boolean mark, double rest, boolean coarse) {
        marked = false;
        if (!enabled) {
            active = false;
            singleStep = false;
            previous = 0;
            return rest;
        }
        if (!active) position = rest;
        int key = mark ? 2 : direction;
        if (direction != 0 && !mark) {
            boolean tap = key != previous;
            // Coarse travel requires a new tap. Never accelerate a held fine jog.
            if (tap) singleStep = coarse;
            if (tap || (!singleStep && now >= repeatAt)) {
                active = true;
                double delta = direction * (singleStep ? .025 : .005);
                position = Math.max(MIN, Math.min(MAX, position + delta));
                repeatAt = now + (tap ? 400 : 150);
            }
        }
        double cmd = position;
        if (mark && previous != 2) {
            lastMark = cmd;
            marked = true;
        }
        previous = key;
        return cmd;
    }
}
