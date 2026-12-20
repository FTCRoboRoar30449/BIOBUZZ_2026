package org.firstinspires.ftc.teamcode.auto;

/** Time in seconds since START. No driving after a path fault or an expired deadline. */
public final class MatchRoute {
    public enum Phase { LEAVE, SETTLE, SHOOT, CLEAR, PARK, DONE, ABORT }
    public Phase phase = Phase.LEAVE;
    public String note = "Leaving wall";
    private final boolean shoot, park, viaClear;
    private final double stoppedWaitSeconds;
    private double since;
    private double quiet = -1;

    public MatchRoute(boolean shoot, boolean park) {
        this(shoot, park, true);
    }

    public MatchRoute(boolean shoot, boolean park, boolean viaClear) {
        this(shoot, park, viaClear, 0);
    }

    public MatchRoute(boolean shoot, boolean park, boolean viaClear, int stoppedWaitMs) {
        this.shoot = shoot;
        this.park = park;
        this.viaClear = viaClear;
        this.stoppedWaitSeconds = stoppedWaitMs / 1000.0;
    }

    public boolean finished() { return phase == Phase.DONE || phase == Phase.ABORT; }

    private void next(Phase step, double now, String reason) {
        phase = step;
        since = now;
        // SETTLE starts when the follower hands off to zero drive power.
        quiet = step == Phase.SETTLE ? now : -1;
        note = reason;
    }

    private void depart(double now, String reason) {
        Phase departure = viaClear ? Phase.CLEAR : Phase.PARK;
        next(park && now < 16 ? departure : Phase.DONE, now, reason);
    }

    public void abort(double now, String reason) {
        next(Phase.ABORT, now, reason);
    }

    public void tick(double now, boolean busy, boolean near, boolean steady,
                     boolean turretHomed, boolean preloadDone, boolean wrongCell) {
        if (finished()) return;
        double elapsed = now - since;
        if (!Double.isFinite(now) || now >= 28 || elapsed < 0) {
            next(Phase.ABORT, now, "Time limit");
            return;
        }
        switch (phase) {
            case LEAVE:
            case CLEAR:
            case PARK:
                if (elapsed >= (phase == Phase.PARK ? 9 : 6)) {
                    next(Phase.ABORT, now, "Path timeout or pose error");
                    return;
                }
                if (busy || !near || !steady) { quiet = -1; return; }
                if (quiet < 0) quiet = now;
                if (now - quiet < .2) return;
                if (phase == Phase.PARK) next(Phase.DONE, now, "Park path complete");
                else if (phase == Phase.CLEAR) next(Phase.PARK, now, "Going to loading zone");
                else if (shoot) next(Phase.SETTLE, now, "Waiting for turret and steady pose");
                else depart(now, "Leave complete");
                break;
            case SETTLE:
            case SHOOT:
                if (busy || !near) {
                    next(Phase.ABORT, now, "Lost shooting position");
                } else if (wrongCell || preloadDone) {
                    depart(now, wrongCell ? "Opposite cell detected" : "Preload complete");
                } else if (phase == Phase.SETTLE) {
                    if (elapsed >= 3) next(Phase.ABORT, now, "Turret or settle timeout");
                    else if (!steady) quiet = -1;
                    else {
                        if (quiet < 0) quiet = now;
                        if (turretHomed && now - quiet >= stoppedWaitSeconds)
                            next(Phase.SHOOT, now, "Preload");
                    }
                } else if (elapsed >= 5) depart(now, "Shot timeout");
                break;
            default: break;
        }
    }
}
