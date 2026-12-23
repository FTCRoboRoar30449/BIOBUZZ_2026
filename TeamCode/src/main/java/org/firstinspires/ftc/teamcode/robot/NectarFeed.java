package org.firstinspires.ftc.teamcode.robot;

/** Timed Nectar calibration feed. Count only time with the belt powered. */
final class NectarFeed {
    enum Action { RUN, WAIT, DONE, TIMEOUT }
    static final double POWER = .95;
    private static final long RECOVERY_MS = 150;
    private static final long MAX_PAUSE_MS = 2500;
    private static final long MAX_TOTAL_MS = 7500;
    private long start, last, powered, budget, pauseStart, readySince;
    private Action action;

    void begin(long now, long runMs) {
        start = last = now;
        powered = 0;
        budget = runMs;
        pauseStart = readySince = -1;
        action = Action.RUN;
    }

    long poweredMs() { return powered; }
    boolean running() { return action == Action.RUN; }

    Action update(long now, double speed, double target, boolean aligned) {
        if (action != Action.RUN && action != Action.WAIT) return action;
        if (now < last || now - start >= MAX_TOTAL_MS) return action = Action.TIMEOUT;
        if (running()) powered += now - last;
        last = now;
        if (powered >= budget) return action = Action.DONE;
        if (running()) {
            if (aligned && HiveGuard.atSpeed(speed, target, .96)) return action;
            pauseStart = now;
            readySince = -1;
            return action = Action.WAIT;
        }
        if (now - pauseStart >= MAX_PAUSE_MS) return action = Action.TIMEOUT;
        if (!aligned || !HiveGuard.nearTrialSpeed(speed, target)) readySince = -1;
        else if (readySince < 0) readySince = now;
        else if (now - readySince >= RECOVERY_MS) action = Action.RUN;
        return action;
    }
}
