package org.firstinspires.ftc.teamcode.robot.intake;

/** One stop per fresh distance crossing. Sample distance before reading color. */
public final class IntakeCycle {
    public static final int POWER_PERCENT = 100, TRIGGER_MM = 50, CLEAR_MM = 55;
    private boolean leftArmed, rightArmed, active, waiting, recognized;
    private double detect, clear;

    public void reset() {
        leftArmed = rightArmed = active = waiting = recognized = false;
    }

    public static boolean valid(double mm) {
        return Double.isFinite(mm) && mm >= 0;
    }

    public boolean leftArmed() { return leftArmed; }
    public boolean rightArmed() { return rightArmed; }
    public boolean waiting() { return waiting; }
    public boolean active() { return active; }
    public double detect() { return detect; }

    public void distances(double l, double r, double triggerMm, double clearMm) {
        // A side already blocked at button-down cannot trigger or release a stop.
        if (valid(l) && l >= triggerMm) leftArmed = true;
        if (valid(r) && r >= triggerMm) rightArmed = true;
        if (recognized) waiting = false;
        if (active && (!leftArmed || (valid(l) && l >= clear))
                && (!rightArmed || (valid(r) && r >= clear))) {
            active = recognized = false;
            // Clearing without a color leaves waiting latched until recognition or release.
        }
        if (!active && ((leftArmed && valid(l) && l < triggerMm)
                || (rightArmed && valid(r) && r < triggerMm))) {
            active = waiting = true;
            detect = triggerMm;
            clear = clearMm;
        }
    }

    /** Called only for an armed, in-range sample. Resume on the next motor update. */
    public void recognize() {
        if (active) recognized = true;
    }
}
