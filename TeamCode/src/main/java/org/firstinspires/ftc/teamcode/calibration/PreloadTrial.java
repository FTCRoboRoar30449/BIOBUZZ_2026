package org.firstinspires.ftc.teamcode.calibration;

import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Ball;

/** Singles on either lane, four-ball volleys on Pollen only. */
final class PreloadTrial {
    // The current phase determines availability. Only a fresh Y press can start it.
    static final class PostShotReverse {
        private boolean running;

        boolean running() { return running; }
        // Both wheels must be stopped on entry. The selected wheel then runs in reverse.
        boolean wheelsSafe(Ball lane, double pollen, double nectar) {
            if (!running()) return pollen == 0 && nectar == 0;
            return lane == Ball.POLLEN ? nectar == 0 && pollen <= 0 : pollen == 0 && nectar <= 0;
        }
        void cancel() { running = false; }
        boolean update(boolean freshY, boolean yAlone, boolean idle) {
            running = idle && yAlone && (running || freshY);
            return running;
        }
    }

    private int count;
    private int pollenLoad = 4;
    private boolean confirmed;
    private int hits;
    private long firstFeed = -1, last, poweredMs, unsteadySince = -1;
    static final long VOLLEY_MS = 8000;
    private long progressAtMs = -1;
    private int progressTicks;
    private long aimLostSince = -1;
    private boolean running;
    private long quietSince = -1, holdSince = -1;
    private boolean neutral, ready;
    private int beltPosition;
    private static final long QUIET_MS = 750, HOLD_MS = 1000;

    int count() { return count; }
    int repeatCount(Ball lane) { return lane == Ball.NECTAR ? 1 : pollenLoad; }
    void resetLoad() { pollenLoad = 4; }
    void rememberLoad(Ball lane) {
        if (confirmed && lane == Ball.POLLEN) pollenLoad = count;
    }
    boolean confirmed() { return confirmed; }
    boolean volley() { return count == 4; }
    int hits() { return hits; }
    boolean ready() { return ready; }
    boolean holding() { return holdSince >= 0; }

    void clear() {
        count = hits = 0;
        confirmed = running = false;
        firstFeed = unsteadySince = aimLostSince = -1;
        poweredMs = 0;
        progressAtMs = -1;
        resetGuard();
    }

    void resetGuard() {
        quietSince = holdSince = -1;
        neutral = ready = false;
    }

    // The driver declares the load at a settled fixed station.
    boolean select(int tap) {
        if (count != 0) return false;
        if (tap == ShotRoute.UP || tap == ShotRoute.DOWN) {
            resetGuard();
            count = tap == ShotRoute.UP ? 4 : 1;
        } else return false;
        return true;
    }

    // LOAD is a software inhibit. Only the operator can verify chute removal.
    // Reject an early A, a chord, or any hold interrupted by motion or a pause.
    boolean request(long now, boolean still, double pollenTps, double nectarTps, int ticks,
                    boolean released, boolean onlyA) {
        if (count == 0 || confirmed) return false;
        return holdAccepted(now, still, pollenTps, nectarTps, ticks, released, onlyA);
    }

    // Declare the selected load only after the same quiet, release and hold as CHUTE.
    boolean requestReadyShot(Ball lane, long now, boolean still, double pollenTps, double nectarTps,
                               int ticks, boolean released, boolean onlyA) {
        if (lane == null || count != 0 || confirmed) return false;
        if (!holdAccepted(now, still, pollenTps, nectarTps, ticks, released, onlyA)) return false;
        return select(repeatCount(lane) == 1 ? ShotRoute.DOWN : ShotRoute.UP);
    }

    private boolean holdAccepted(long now, boolean still, double pollenTps, double nectarTps,
                                 int ticks, boolean released, boolean onlyA) {
        if (!still || pollenTps != 0 || nectarTps != 0) {
            resetGuard();
            return false;
        }
        if (quietSince < 0 || ticks != beltPosition) {
            resetGuard();
            quietSince = now;
            beltPosition = ticks;
        }
        ready = now - quietSince >= QUIET_MS;
        if (!ready || !onlyA) {
            holdSince = -1;
            neutral = ready && released;
            return false;
        }
        if (!neutral) return false;
        if (holdSince < 0) holdSince = now;
        if (now - holdSince < HOLD_MS) return false;
        resetGuard();
        return true;
    }

    void confirm() { confirmed = true; }

    // Start at accepted A. No extension on first feed.
    long shotDeadline(long acceptedMs) {
        return acceptedMs + (volley() ? VOLLEY_MS : 12500);
    }

    ShotRoute.Result deadlineResult(boolean awaitingFeed) {
        return volley() && !awaitingFeed ? ShotRoute.Result.PENDING : ShotRoute.Result.TIMEOUT;
    }

    boolean paused() { return unsteadySince >= 0; }
    long poweredMs() { return poweredMs; }

    // The mechanism stops the belt immediately. End a persistent alignment
    // hold early so a loaded robot does not sit spinning for the full trial.
    boolean alignmentTimeout(long now, boolean aligned) {
        if (!volley() || !confirmed || firstFeed < 0 || aligned) {
            aimLostSince = -1;
            return false;
        }
        if (aimLostSince < 0) aimLostSince = now;
        return now - aimLostSince >= 1000;
    }

    // A brief velocity spike during a stationary volley stops the belt immediately.
    // Only resume after the normal pose settling and wheel readiness windows.
    boolean allowResettle(long now, boolean settled, boolean close) {
        if (paused() && (!close || now - unsteadySince >= 1000)) return false;
        if (settled) {
            unsteadySince = -1;
            return true;
        }
        if (!volley() || firstFeed < 0 || !close) return false;
        if (!paused()) unsteadySince = now;
        return true;
    }

    // Powered time is only for logging and the stall check. The shot clock
    // continues through spin-up, turret settling and wheel recovery.
    void trackFeed(long now, boolean feeding) {
        if (!volley() || !confirmed) return;
        if (firstFeed < 0) {
            if (!feeding) return;
            firstFeed = now;
        }
        if (running) poweredMs += now - last;
        last = now;
        running = feeding;
    }

    // Net travel includes rollback across RPM pauses. Charge only powered time.
    boolean beltStalled(int ticks) {
        if (!volley() || !confirmed || firstFeed < 0) return false;
        if (progressAtMs < 0 || ticks - progressTicks >= 50) {
            progressAtMs = poweredMs;
            progressTicks = ticks;
        }
        return poweredMs - progressAtMs >= 1000;
    }

    ShotRoute.Result grade(int tap) {
        if (!volley()) return ShotRoute.grade(tap);
        if (tap == ShotRoute.UP && hits < 4) hits++;
        if (tap == ShotRoute.DOWN && hits > 0) hits--;
        if (tap == ShotRoute.X) return ShotRoute.Result.VOLLEY;
        if (tap == ShotRoute.BACK) return ShotRoute.Result.NO_FEED;
        return null;
    }
}
