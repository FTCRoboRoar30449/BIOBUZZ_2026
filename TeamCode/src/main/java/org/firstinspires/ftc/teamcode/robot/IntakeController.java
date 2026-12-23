package org.firstinspires.ftc.teamcode.robot;

/** One nonblocking collection cycle. Time is monotonic milliseconds, distances are mm.
 * The caller supplies inventory and applies the returned count event once per update. */
public final class IntakeController {
    private enum Phase { READY, COLOR, REJECT, TRANSPORT, DELAY, REVERSE, INDEX, GATE }
    private Phase phase = Phase.READY;
    static final double DEFAULT_TRIGGER_MM = 50;

    public static double ROLLER_POWER = 1.0, BELT_POWER = 1.0, SHOOTER_REVERSE = 0.20;
    public static double CLEAR_MM = 55, REJECT_POWER = 0.60;
    public static long REJECT_MS = 700, BED_DELAY_MS = 50, REVERSE_MS = 400, VOTE_MS = 100;
    public static double BED_CLEAR_MM = 45;
    public static int INDEX_TICKS = 250;

    // The pre-shot load shares the storage reversal settings, but never indexes
    // or changes inventory. Only a new spin-up request starts the timer.
    static final class ShotLoad {
        private long until;
        boolean running() { return until != 0; }
        void start(long now) {
            if (!running() && REVERSE_MS > 0) until = now + REVERSE_MS;
        }
        boolean elapsed(long now) { return running() && now >= until; }
        void cancel() { until = 0; }
    }

    // Each side must see clear space before its first crossing.
    private boolean leftArmed, rightArmed, active, pending;
    private long clearSince = -1;
    private boolean entranceClear;
    private long unreadSince = -1;
    private boolean retryUsed, seekReject, entranceBlocked;
    // Empty right ramp reads about 28 mm. Its trigger and release must both fit below that.
    public static double RIGHT_TRIGGER_MM = 20, RIGHT_CLEAR_MM = 25;
    private double clear, rightClear;
    private boolean sharedEntrance;

    // The 21 Dec 21:32 build armed each entrance at the trigger distance,
    // then used the larger clear distance only to release a crossing.
    void useSharedEntrance() { sharedEntrance = true; }
    double rightTrigger(double triggerMm) { return sharedEntrance ? triggerMm : RIGHT_TRIGGER_MM; }
    double rightRelease(double clearMm) {
        return sharedEntrance ? clearMm : Math.max(RIGHT_TRIGGER_MM + 1, RIGHT_CLEAR_MM);
    }

    private void resetEntrance() {
        leftArmed = rightArmed = active = pending = false;
        entranceClear = false;
        entranceBlocked = retryUsed = seekReject = false;
        unreadSince = -1;
        clearSince = -1;
    }

    static boolean valid(double mm) {
        return Double.isFinite(mm) && mm >= 0;
    }

    boolean leftArmed() { return leftArmed; }
    boolean rightArmed() { return rightArmed; }
    boolean crossingPending() { return pending; }
    boolean active() { return active; }

    void distances(double l, double r, double triggerMm, double clearMm) {
        boolean validEntrance = valid(l) && valid(r);
        entranceBlocked = validEntrance && (l < triggerMm || r < rightTrigger(triggerMm));
        entranceClear = validEntrance && l >= clearMm && r >= rightRelease(clearMm);
        if (!entranceClear) clearSince = -1;
        // A side already blocked at button-down cannot trigger or release a stop.
        if (valid(l) && l >= triggerMm) leftArmed = true;
        if (valid(r) && r >= (sharedEntrance ? triggerMm : rightRelease(clearMm))) rightArmed = true;
        if (active && (!leftArmed || (valid(l) && l >= clear))
                && (!rightArmed || (valid(r) && r >= rightClear))) {
            active = false;
            // In Shot Route the ball can clear between the last color sample
            // and the deadline poll. Finish its vote without sampling empty
            // space. A new crossing below always starts a fresh vote.
            if (!sharedEntrance || !pending || samples < 2) resetVote();
        }
        if (!active && ((leftArmed && valid(l) && l < triggerMm)
                || (rightArmed && valid(r) && r < rightTrigger(triggerMm)))) {
            active = true;
            // Until bed confirmation any bounce is still the ball in transit.
            if (phase != Phase.TRANSPORT && phase != Phase.REJECT) {
                pending = true;
                episodes++;
                resetVote();
            }
            clear = clearMm;
            rightClear = rightRelease(clearMm);
        }
    }

    private long deadline, gateUntil;
    private int indexStart, indexTicks;
    private boolean skipIndex;
    private int routedColor;
    private final int[] votes = new int[4];
    private int samples, winner;
    private long voteUntil;
    private int armedBeds;
    double roller, belt, wheels;
    boolean bedsUp = true;
    int episodes, rejected, unread;

    boolean busy() { return phase != Phase.READY && phase != Phase.COLOR; }
    boolean waiting() { return pending && winner == 0; }

    // An unread crossing used to keep COLOR pending forever after the ball left.
    // Never infer a color or a stored ball. Both raw sensors must show clear.
    boolean recoverSeek(long now, boolean requested, int color) {
        // One existing reject cycle per held request, only on sustained unread contact.
        if (!requested) retryUsed = false;
        if (requested && !retryUsed && phase == Phase.COLOR && waiting()
                && entranceBlocked && color == 0 && samples == 0) {
            if (unreadSince < 0) unreadSince = now;
            if (now - unreadSince >= 900) {
                unreadSince = -1;
                retryUsed = seekReject = true;
                pending = false;
                resetVote();
                unread++;
                reject(now);
            }
        } else unreadSince = -1;
        if (!requested || phase != Phase.COLOR || !waiting() || active || !entranceClear) {
            clearSince = -1;
            return false;
        }
        if (clearSince < 0) clearSince = now;
        if (now - clearSince < 200) return false;
        clearSince = -1;
        pending = false;
        resetVote();
        unread++;
        phase = Phase.READY;
        return true;
    }
    boolean needsBed() { return phase == Phase.COLOR || phase == Phase.TRANSPORT; }
    boolean gateOpen(long now) { return now < gateUntil; }
    String status() {
        if (phase == Phase.TRANSPORT) return routedColor == 1 ? "POLLEN pending" : "NECTAR pending";
        if (busy() && pending) return phase.name() + (winner == 0 ? " + voting" : " + ball held");
        return phase.name();
    }

    private void resetVote() {
        votes[1] = votes[2] = votes[3] = samples = winner = 0;
        voteUntil = 0;
    }

    // One combined observation per loop. Unknowns abstain. Never decide from a
    // single reading, even if the next poll arrives after the window closes.
    private void vote(long now, int color) {
        if (winner != 0 || (!active && voteUntil == 0)) return;
        if (voteUntil == 0) voteUntil = now + VOTE_MS;
        if (active && color >= 1 && color <= 3) {
            votes[color]++;
            samples++;
        }
        if (now < voteUntil) return;
        for (int id = 1; id <= 3; id++) {
            if (votes[id] >= 2 && votes[id] * 2 > samples) {
                winner = id;
                return;
            }
        }
        resetVote();
    }

    // A clear reading on one sensor must never arm its already-blocked partner.
    private boolean crossed(int bit, double mm, double threshold) {
        if (!valid(mm)) return false;
        if (mm > Math.max(BED_CLEAR_MM, threshold)) armedBeds |= bit;
        if (mm >= threshold || (armedBeds & bit) == 0) return false;
        armedBeds &= ~bit;
        return true;
    }

    // Sample both pairs before routing to establish a baseline. Only a later
    // transition during transport can confirm an incoming ball.
    int bedEdges(double pl, double pr, double nl, double nr, double threshold) {
        boolean pollen = crossed(1, pl, threshold) | crossed(2, pr, threshold);
        boolean nectar = crossed(4, nl, threshold) | crossed(8, nr, threshold);
        return (pollen ? 1 : 0) | (nectar ? 2 : 0);
    }

    void cancel() {
        resetEntrance();
        resetVote();
        armedBeds = routedColor = 0;
        phase = Phase.READY;
        gateUntil = deadline = 0;
        skipIndex = false;
        roller = belt = wheels = 0;
        bedsUp = true;
    }

    private void reject(long now) {
        rejected++;
        phase = Phase.REJECT;
        gateUntil = 0;
        deadline = now + REJECT_MS;
        armedBeds = routedColor = 0;
    }

    // route: 0 automatic, 1 Pollen only, 2 alliance Nectar only.
    // Return one inventory event on bed confirmation, never on entrance detection.
    int update(long now, boolean requested, int color, int alliance, int route,
               int pollen, int nectar, int edges, int ticks, long gateMs) {
        int confirmed = 0;
        boolean full = pollen + nectar >= 4;
        if (!busy() && (!requested || full)) {
            if (pending) unread++;
            cancel();
            return 0;
        }
        if (!requested || full) {
            pending = false;
            resetVote();
        }
        if (pending) vote(now, color);
        switch (phase) {
            case READY:
                if (pending) phase = Phase.COLOR;
                break;
            case COLOR:
                if (winner == 0) break;
                routedColor = winner;
                pending = false;
                resetVote();
                boolean isPollen = routedColor == 1;
                if ((!isPollen && (routedColor != alliance || nectar >= 3))
                        || (route == 1 && !isPollen) || (route == 2 && isPollen)) {
                    reject(now);
                } else {
                    if (!isPollen) gateUntil = now + gateMs;
                    phase = Phase.TRANSPORT;
                }
                break;
            case REJECT:
                if (now >= deadline) {
                    // Require a fresh clear interval even when the obstruction
                    // disappeared during reverse. No blind return to driving.
                    if (seekReject && requested && !full) pending = true;
                    phase = Phase.READY;
                    seekReject = false;
                }
                break;
            case TRANSPORT:
                if (edges == 0) break;
                // The physical lane wins. A simultaneous crossing uses the vote.
                int lane = edges == 3 ? routedColor : edges == 1 ? 1 : alliance;
                if (full || (lane != 1 && nectar >= 3)) {
                    reject(now);
                    break;
                }
                confirmed = lane;
                full = pollen + nectar == 3;
                skipIndex = full || (lane != 1 && nectar == 2);
                armedBeds = routedColor = 0;
                phase = Phase.DELAY;
                deadline = now + BED_DELAY_MS;
                break;
            case DELAY:
                if (now >= deadline) {
                    phase = Phase.REVERSE;
                    deadline = now + REVERSE_MS;
                }
                break;
            case REVERSE:
                if (now >= deadline) {
                    if (skipIndex) {
                        phase = gateOpen(now) ? Phase.GATE : Phase.READY;
                        break;
                    }
                    indexStart = ticks;
                    indexTicks = INDEX_TICKS;
                    phase = Phase.INDEX;
                }
                break;
            case INDEX:
                if (ticks - indexStart >= indexTicks)
                    phase = gateOpen(now) ? Phase.GATE : Phase.READY;
                break;
            case GATE:
                if (!gateOpen(now)) phase = Phase.READY;
                break;
        }

        // A second vote can run while storing, but cannot change the gate,
        // belt or wheels until storage and the previous gate timer finish.
        if (phase == Phase.READY && pending) phase = Phase.COLOR;
        roller = requested && !full && !pending ? ROLLER_POWER : 0;
        if (phase == Phase.REJECT) roller = requested ? -REJECT_POWER : 0;
        boolean forward = phase == Phase.COLOR || phase == Phase.TRANSPORT || phase == Phase.DELAY;
        bedsUp = phase != Phase.REVERSE;
        belt = !bedsUp ? -BELT_POWER : (forward || phase == Phase.INDEX ? BELT_POWER : 0);
        wheels = forward || !bedsUp ? -SHOOTER_REVERSE : 0;
        return confirmed;
    }
}
