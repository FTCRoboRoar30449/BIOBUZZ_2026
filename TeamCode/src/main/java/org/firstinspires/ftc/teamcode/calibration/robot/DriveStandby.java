package org.firstinspires.ftc.teamcode.calibration.robot;

/** Manual drive only. A stop requires neutral sticks before a new drive can arm standby. */
final class DriveStandby {
    private boolean stopped;
    private long lastDrive = -1;

    void cancel() {
        stopped = true;
        lastDrive = -1;
    }

    boolean update(long now, boolean driving, boolean cancel, long holdMs) {
        if (cancel) { cancel(); return false; }
        if (stopped) {
            if (!driving) stopped = false;
            return false;
        }
        if (driving) lastDrive = now;
        return driving || (lastDrive >= 0 && now >= lastDrive && now - lastDrive < holdMs);
    }

    static double rpm(int count, double setting) {
        // Keep standby below the lowest normal hive shot speed.
        return count > 0 && Double.isFinite(setting) ? Math.max(0, Math.min(2600, setting)) : 0;
    }
}
