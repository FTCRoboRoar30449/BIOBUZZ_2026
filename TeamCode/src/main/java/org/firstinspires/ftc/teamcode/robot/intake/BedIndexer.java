package org.firstinspires.ftc.teamcode.robot.intake;

import static org.firstinspires.ftc.teamcode.robot.intake.IntakeConstants.*;

/** Select one bed for one storage pitch on the shared, continuously running belt. */
final class BedIndexer {
    private enum Lane { NONE, POLLEN, NECTAR }
    private Lane lane = Lane.NONE;
    private boolean pollenArmed = true, nectarArmed = true;
    private int startTicks;
    private long deadline;

    void reset() {
        lane = Lane.NONE;
        pollenArmed = nectarArmed = true;
    }

    boolean indexing() { return lane != Lane.NONE; }
    boolean pollenUp() { return lane == Lane.POLLEN; }
    boolean nectarUp() { return lane != Lane.POLLEN; }

    boolean update(long now, int ticks, boolean pollen, boolean nectar) {
        if (indexing()) {
            int pitch = lane == Lane.POLLEN ? POLLEN_TICKS : NECTAR_TICKS;
            if (ticks - startTicks >= pitch) lane = Lane.NONE;
            else if (now >= deadline) return false;
            return true;
        }
        if (!pollen) pollenArmed = true;
        if (!nectar) nectarArmed = true;
        if (pollen && pollenArmed) {
            lane = Lane.POLLEN;
            pollenArmed = false;
        } else if (nectar && nectarArmed) {
            lane = Lane.NECTAR;
            nectarArmed = false;
        }
        if (indexing()) {
            startTicks = ticks;
            deadline = now + INDEX_TIMEOUT_MS;
        }
        return true;
    }
}
