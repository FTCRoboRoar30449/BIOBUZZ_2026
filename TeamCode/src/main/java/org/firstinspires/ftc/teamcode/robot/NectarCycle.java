package org.firstinspires.ftc.teamcode.robot;

/** Hardware-free bench sequence. Counts are completed entrance passes, not shot confirmation. */
final class NectarCycle {
    enum Phase { IDLE, COLLECT, ADVANCE, STAGED, SPIN_UP, FEED, DONE, FAULT }
    Phase phase = Phase.IDLE;
    String message = "Clear both sensors, then A to collect";
    int bedMm = IntakeProfile.NECTAR_BED_MM, requested, confirmed;
    double lastBedMm = Double.NaN;
    String lastSide = "";
    boolean gateOpen, bedArmed;
    private final IntakeProfile profile = new IntakeProfile();
    private final IntakeProfile.ReverseHold reverseHold = new IntakeProfile.ReverseHold();
    private long since, readySince = -1, seatUntil;
    int cruise = IntakeProfile.NECTAR_CRUISE, slow = IntakeProfile.NECTAR_SLOW;
    int trigger = IntakeProfile.NECTAR_TRIGGER_MM, slowMs = IntakeProfile.NECTAR_SLOW_MS;
    int index = IntakeProfile.NECTAR_INDEX, reverse = IntakeProfile.NECTAR_REVERSE;
    int advanceMs = IntakeProfile.NECTAR_ADVANCE_MS, gateMs = NectarGate.DEFAULT_HOLD_MS;
    int rpm = 3123, feedMs = IntakeProfile.NECTAR_FEED_MS, goal = 3;
    double intake, belt, wheelPower;
    int target;
    boolean bedUp = true;

    // Screen 7: skip the manual pulse, shooter, load and bed confirmation settings.
    static boolean liveSetting(int row) {
        return (row >= 0 && row <= 4) || row == 6 || row == 7;
    }

    void stop() {
        phase = Phase.IDLE;
        message = "Stopped. Empty path before next run";
        gateOpen = bedArmed = false;
        seatUntil = 0;
        reverseHold.cancel();
        profile.reset();
        readySince = -1;
        clearOutputs();
    }

    // Clear alongside the entrance monitor. Stops and faults retain the last result.
    void resetHistory() {
        requested = confirmed = 0;
        lastBedMm = Double.NaN;
        lastSide = "";
    }

    private void clearOutputs() {
        intake = belt = wheelPower = 0;
        target = 0;
        bedUp = true;
    }

    private void fail(String reason) {
        stop();
        phase = Phase.FAULT;
        message = reason;
    }

    boolean bedClear(double l, double r) {
        return Double.isFinite(l) && Double.isFinite(r) && l >= bedMm + 2 && r >= bedMm + 2;
    }

    void start(long now, double l, double r) {
        stop();
        resetHistory();
        if (!bedClear(l, r)) {
            message = "Clear nectar bed and check L/R, then tap A";
            return;
        }
        bedArmed = true;
        since = now;
        phase = Phase.COLLECT;
        message = "Collecting red or blue";
    }

    void update(long now, boolean inside, boolean clear, boolean near, boolean nectar,
                int accepted, int other, double actual, boolean shoot, double l, double r) {
        clearOutputs();
        if (phase == Phase.COLLECT) {
            if (other > 0) {
                fail("Pollen or unknown. B, inspect lane and unload");
                return;
            }
            if (now - since >= 15000) {
                fail(requested > confirmed ? "Timeout waiting for bed" :
                        accepted < goal ? "Timeout waiting for next ball" : "Timeout clearing entry");
                return;
            }
            // Latch a live entrance classification through color flicker and travel time.
            requested = Math.max(requested, accepted + (inside && nectar ? 1 : 0));
            if (bedClear(l, r)) bedArmed = true;
            if (bedArmed && ((l >= 0 && l < bedMm) || (r >= 0 && r < bedMm))) {
                bedArmed = false;
                if (confirmed < requested) {
                    confirmed++;
                    boolean left = l >= 0 && l < bedMm && (!(r >= 0) || l <= r);
                    lastSide = left ? "L" : "R";
                    lastBedMm = left ? l : r;
                }
            }
            boolean waiting = requested > confirmed || requested > accepted;
            // Finish seating each confirmed ball, then release the bed between passes.
            if (gateOpen && !waiting) seatUntil = now + advanceMs;
            gateOpen = waiting;
            if (accepted < goal || gateOpen || !clear) {
                boolean slowing = profile.slow(now, near, clear, slowMs);
                intake = (slowing && slow > 0 ? Math.min(slow, cruise) : cruise) / 100.0;
                belt = index / 100.0;
                bedUp = gateOpen || now < seatUntil;
                if (requested > 0) wheelPower = -reverse / 100.0;
                message = requested > confirmed ? "Waiting for nectar bed" :
                        gateOpen ? "Waiting for entry to clear" :
                        bedUp ? "Seating nectar" : confirmed > 0 ? "Waiting for next ball" : "Collecting red or blue";
                return;
            }
            phase = Phase.ADVANCE;
            reverseHold.begin(now);
            since = now;
            message = "Finishing index";
        }
        if ((phase == Phase.ADVANCE || phase == Phase.STAGED) && reverseHold.active(now))
            wheelPower = -reverse / 100.0;
        if (phase == Phase.ADVANCE) {
            if (now - since < advanceMs) {
                belt = index / 100.0;
                return;
            }
            phase = Phase.STAGED;
            message = "Inspect load and aim. Tap Y when clear";
            return;
        }
        if (phase == Phase.STAGED && shoot) {
            if (gateOpen || !clear || confirmed < goal || accepted < goal || other > 0) {
                message = "Wait for gate closed and sensors clear, then tap Y";
                return;
            }
            reverseHold.cancel();
            wheelPower = 0;
            phase = Phase.SPIN_UP;
            readySince = -1;
            since = now;
            message = "Waiting for 92% RPM for 250 ms";
        }
        if (phase == Phase.SPIN_UP) {
            if (now - since >= 6000) {
                fail("RPM timeout. No feed");
                return;
            }
            target = rpm;
            if (!(actual >= 0.92 * rpm)) readySince = -1;
            else if (readySince < 0) readySince = now;
            if (readySince < 0 || now - readySince < 250) return;
            phase = Phase.FEED;
            since = now;
            message = "Timed feed. B stops";
        }
        if (phase == Phase.FEED) {
            if (now - since >= feedMs) {
                clearOutputs();
                phase = Phase.DONE;
                message = "Feed ended. Verify exits and empty path";
                return;
            }
            target = rpm;
            intake = cruise / 100.0;
            belt = index / 100.0;
        }
    }
}
