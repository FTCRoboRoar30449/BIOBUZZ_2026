package org.firstinspires.ftc.teamcode.robot;

/** Additional time after a measured dip. Keep the normal readiness checks in force. */
final class ShotRecoveryModel {
    static final int MAX_MS = 250;
    int extraMs, cleanRepeats;

    void observe(boolean reliable, boolean dip, boolean firstHit, boolean laterShort,
                 int launched, int hits) {
        if (!reliable || launched < 2) return;
        if (dip && firstHit && laterShort) {
            extraMs = Math.min(MAX_MS, extraMs + 25);
            cleanRepeats = 0;
        } else if (!dip && hits == launched) {
            if (++cleanRepeats >= 3) {
                extraMs = Math.max(0, extraMs - 25);
                cleanRepeats = 0;
            }
        } else cleanRepeats = 0;
    }
}
