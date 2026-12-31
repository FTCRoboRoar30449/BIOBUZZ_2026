package org.firstinspires.ftc.teamcode.robot;

/** One nonblocking collection cycle. Time is monotonic milliseconds, distances are mm.
 * The caller supplies inventory and applies the returned count event once per update. */
public final class IntakeController {
    private enum Phase { READY, COLOR, VERIFY_BED, REJECT, RETRY_REVERSE, TRANSPORT, DELAY, RELEASE, REVERSE, REENGAGE, INDEX, SETTLE, GATE }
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
        static final int MULTI_MIN_REVERSE_TICKS = 850;
        static final int STATION_THREE_NECTAR_MIN_REVERSE_TICKS = 1200;
        // A mixed load with two Nectar needs the same bounded pre-shot
        // retraction as the earlier Nectar-only seating trial.
        static final int MULTI_NECTAR_MIN_REVERSE_TICKS = STATION_THREE_NECTAR_MIN_REVERSE_TICKS;
        // A seated pair can pass both bed sensors before a fixed 1200-tick
        // reverse finishes. Stop on sustained seating after meaningful travel.
        static final int MULTI_NECTAR_SEATED_MIN_TICKS = 550;
        static final long MULTI_NECTAR_SEATED_MS = 50;
        private static final long MAX_EXTRA_MS = 700;
        private long until, deadline, seatedSince=-1;
        private int startTicks, minReverseTicks;
        boolean running() { return until != 0; }
        void start(long now, int beltTicks, int minTicks) {
            start(now, beltTicks, minTicks, false);
        }
        void start(long now, int beltTicks, int minTicks, boolean waitForBed) {
            if (!running() && REVERSE_MS > 0) {
                until = now + REVERSE_MS;
                deadline = until + (minTicks > 0 || waitForBed ? MAX_EXTRA_MS : 0);
                startTicks = beltTicks;
                minReverseTicks = Math.max(0, minTicks);
                seatedSince=-1;
            }
        }
        boolean deadlineReached(long now) { return running() && now >= deadline; }
        int reverseTicks(int beltTicks) { return Math.max(0, startTicks - beltTicks); }
        boolean seatedEnough(long now, int beltTicks, boolean bothSeated) {
            if (!running() || minReverseTicks != MULTI_NECTAR_MIN_REVERSE_TICKS
                    || now < until || reverseTicks(beltTicks) < MULTI_NECTAR_SEATED_MIN_TICKS
                    || !bothSeated) {
                seatedSince=-1;
                return false;
            }
            if (seatedSince<0) seatedSince=now;
            return now-seatedSince>=MULTI_NECTAR_SEATED_MS;
        }
        boolean elapsed(long now, int beltTicks) {
            return running() && now >= until
                    && (reverseTicks(beltTicks) >= minReverseTicks || now >= deadline);
        }
        boolean shortReverse(long now, int beltTicks) {
            return minReverseTicks > 0 && now >= deadline
                    && reverseTicks(beltTicks) < minReverseTicks;
        }
        void cancel() { until = deadline = 0; minReverseTicks = 0; seatedSince=-1; }
    }

    // An idle bed can receive a ball without a recorded entrance crossing.
    // This is an inventory conflict, not enough evidence to assign a count.
    static final class UnverifiedBedGuard {
        private final long[] clearSince={-1,-1},blockedSince={-1,-1};
        private final boolean[] armed=new boolean[2];
        void reset() {
            for(int i=0;i<2;i++) {clearSince[i]=blockedSince[i]=-1;armed[i]=false;}
        }
        private boolean pair(long now,int lane,double left,double right) {
            if(!valid(left) || !valid(right)) {blockedSince[lane]=-1;return false;}
            if(left>=45 && right>=45) {
                if(clearSince[lane]<0)clearSince[lane]=now;
                if(now-clearSince[lane]>=400)armed[lane]=true;
                blockedSince[lane]=-1;
            } else if(left<=20 && right<=20 && armed[lane]) {
                if(blockedSince[lane]<0)blockedSince[lane]=now;
                return now-blockedSince[lane]>=150;
            } else blockedSince[lane]=-1;
            return false;
        }
        int sample(long now,double pl,double pr,double nl,double nr) {
            int found=(pair(now,0,pl,pr)?1:0)|(pair(now,1,nl,nr)?2:0);
            if(found!=0)reset();
            return found;
        }
    }

    private final UnverifiedBedGuard unverifiedBedGuard=new UnverifiedBedGuard();
    int unverifiedBedArrival(long now,boolean sampled,boolean receiving,int total,
                            double pl,double pr,double nl,double nr) {
        if(!practice || !receiving || total<=0 || phase!=Phase.READY
                || active || pending || entranceProbe) {
            unverifiedBedGuard.reset();
            return 0;
        }
        return sampled?unverifiedBedGuard.sample(now,pl,pr,nl,nr):0;
    }
    void stopUnverifiedBed(int lanes) {
        practiceStop("BED_WITHOUT_ENTRANCE_"+(lanes==1?"POLLEN":lanes==2?"NECTAR":"BOTH"));
    }

    // Each side must see clear space before its first crossing.
    private boolean leftArmed, rightArmed, active, pending;
    private boolean entranceProbe,closePairContact;
    private boolean stagedEntrance,stageEventPending;
    private long clearSince = -1;
    private boolean entranceClear,leftEntranceClear;
    private long unreadSince = -1;
    private boolean retryUsed, seekReject, entranceBlocked;
    // Empty right ramp reads about 28 mm. Its trigger and release must both fit below that.
    public static double RIGHT_TRIGGER_MM = 20, RIGHT_CLEAR_MM = 25;
    private double clear, rightClear;
    private boolean sharedEntrance;
    // Only Adaptive Shot Practice opts in. No changes to match or Shot Route timing.
    private boolean practice;
    // A glancing pass may miss both normal triggers. Require the ramp
    // to be clear first, then a simultaneous dip on both sides in READY.
    private static final double PAIR_LEFT_MM=65, PAIR_RIGHT_MM=33, PAIR_CLEAR_MM=70;
    private static final double PAIR_ARM_RIGHT_MM=30;
    private boolean pairArmed, pairActive;
    double leftColorLimit(double normal) {
        return pairActive ? Math.max(normal,PAIR_LEFT_MM) : normal;
    }
    // Adaptive Pollen only. Separate bed motion from belt travel and let
    // the Hub hold the target between slow sensor/telemetry polls.
    private static final long BED_TRAVEL_MS=150, SETTLE_MS=150;
    private static final long VERIFY_BED_MS=400;
    private static final double INDEX_POWER_LIMIT=0.50;
    // Empty-belt run 1798073857689. Check actual encoder travel rather than
    // relying on isBusy. After a second allow the previous loaded tolerance.
    static final int INDEX_TOLERANCE=2;
    private static final int LOADED_TOLERANCE=10;
    private boolean practicePollen;
    // Session 1798075295235: one shallow left reading while indexing
    // queued a second transport even though the entrance stayed clear.
    private boolean indexPulse;
    private long indexPulseMs=-1, indexClearMs=-1;
    // Per practice session. Never change Robot Setup's shared INDEX_TICKS.
    private int practicePollenTicks=200, practiceNectarTicks=175;
    private long practiceNectarReverseMs=500;
    int practicePollenTicks() { return practicePollenTicks; }
    int practiceNectarTicks() { return practiceNectarTicks; }
    long practiceNectarReverseMs() { return practiceNectarReverseMs; }
    void togglePracticePollenTicks() {
        if (practice && phase==Phase.READY) practicePollenTicks=practicePollenTicks==250?200:250;
    }
    boolean positionIndex() { return practicePollen && phase==Phase.INDEX; }
    int indexTarget() { return indexStart+indexTicks; }
    boolean checkPlacement() { return phase==Phase.SETTLE; }
    private long colorSince=-1,transportSince=-1,indexSince=-1;
    private int practiceBedMask;
    // Fresh entrance color plus fresh transitions on each bed sensor.
    private int entranceColors, bedCrossings, blockedPairs;
    private long pairStableSince=-1, bedSampleGeneration, sampledGeneration;
    private boolean recoveryConflict;
    private final OccupiedBedArrival occupiedP=new OccupiedBedArrival(),occupiedN=new OccupiedBedArrival();
    private long firstEdgeMs=-1;
    private boolean conflictingLane;
    private boolean pollenAtEntrance, bothBlockedAtEntry, bothBlockedNow;
    // Any Pollen can pass off-center. Require a fresh close crossing
    // that persists while the opposite side approaches.
    private double entryPL=Double.NaN, entryPR=Double.NaN;
    private int heldPollenBit;
    private boolean partnerApproached;
    private static final double CLOSE_BED_MM=20, PARTNER_MM=55, PARTNER_DROP_MM=15;
    private static final double OUTER_PARTNER_MM=60, STRONG_DROP_MM=25;
    String practiceEvent="";
    boolean practiceFault;
    private long readyBackgroundSince=-1;
    private boolean freshColorArmed;
    private long captureUntil,nextCaptureMs;
    private int captureMs;
    private boolean nectarGateHeld;
    void enablePractice() { enablePractice(200,175,500); captureMs=120; }
    // Explicit profiles also let recorded traces retain their original settings.
    void enablePractice(int pollenTicks,int nectarTicks) {
        enablePractice(pollenTicks,nectarTicks,REVERSE_MS);
    }
    void enablePractice(int pollenTicks,int nectarTicks,long nectarReverseMs) {
        if(phase!=Phase.READY || pollenTicks<100 || pollenTicks>250 || nectarTicks<100 || nectarTicks>250
                || nectarReverseMs<200 || nectarReverseMs>1000)
            throw new IllegalArgumentException("practice storage profile");
        practice=true;
        captureMs=0;
        practicePollenTicks=pollenTicks;
        practiceNectarTicks=nectarTicks;
        practiceNectarReverseMs=nectarReverseMs;
    }
    boolean practiceColorSampling() { return practice; }
    boolean stopForVote() { return pending && (!practice || busy())
            || (practice && storing() && stagedEntrance); }

    // The 21 Dec 21:32 build armed each entrance at the trigger distance,
    // then used the larger clear distance only to release a crossing.
    void useSharedEntrance() { sharedEntrance = true; }
    double rightTrigger(double triggerMm) { return sharedEntrance ? triggerMm : RIGHT_TRIGGER_MM; }
    double rightRelease(double clearMm) {
        return sharedEntrance ? clearMm : Math.max(RIGHT_TRIGGER_MM + 1, RIGHT_CLEAR_MM);
    }

    private void resetEntrance() {
        indexPulse=false;
        pairArmed=pairActive=false;
        leftArmed = rightArmed = active = pending = false;
        entranceProbe=false;
        stagedEntrance=stageEventPending=false;
        entranceClear = false;
        leftEntranceClear = false;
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
    boolean confirmedEntrance() { return active && !entranceProbe; }

    void distances(double l, double r, double triggerMm, double clearMm) {
        boolean validEntrance = valid(l) && valid(r);
        boolean pairEligible=practice && (phase==Phase.READY || storing()) && !active && validEntrance;
        // The clear right background can sit near 32 mm. It need not exceed
        // the 33 mm contact limit to arm a later 20..33 mm paired dip.
        if (pairEligible && l>=PAIR_CLEAR_MM && r>=PAIR_ARM_RIGHT_MM) pairArmed=true;
        boolean pair=pairEligible && pairArmed && l>=triggerMm && l<PAIR_LEFT_MM
                && r>=rightTrigger(triggerMm) && r<PAIR_RIGHT_MM;
        closePairContact=validEntrance && l<25 && r<23;
        entranceBlocked = validEntrance && (l < triggerMm || r < rightTrigger(triggerMm));
        entranceBlocked |= pair;
        entranceClear = validEntrance && l >= clearMm && r >= rightRelease(clearMm);
        leftEntranceClear = valid(l) && l >= clearMm;
        if (pair || (pairActive && l<PAIR_CLEAR_MM)) entranceClear=false;
        if (!entranceClear) clearSince = -1;
        // A side already blocked at button-down cannot trigger or release a stop.
        if (valid(l) && l >= triggerMm) leftArmed = true;
        if (valid(r) && r >= (sharedEntrance ? triggerMm : rightRelease(clearMm))) rightArmed = true;
        if (active && (!leftArmed || (valid(l) && l >= clear))
                && (!rightArmed || (valid(r) && r >= rightClear))) {
            active = false;
            pairActive=false;
            // Keep unconfirmed bed observation alive after an unread crossing.
            // In Shot Route the ball can clear between the last color sample
            // and the deadline poll. Finish its vote without sampling empty
            // space. A new crossing below always starts a fresh vote.
            if ((!sharedEntrance && !practice) || !pending || samples < 2) resetVote();
        }
        if (!active && (pair || (leftArmed && valid(l) && l < triggerMm)
                || (rightArmed && valid(r) && r < rightTrigger(triggerMm)))) {
            boolean probe=practice && (phase==Phase.READY || storing()) && !pending;
            active = true;
            pairActive=pair;
            if(!probe)pairArmed=false;
            // Until bed confirmation any bounce is still the ball in transit.
            if (phase != Phase.TRANSPORT && phase != Phase.REJECT && phase != Phase.RETRY_REVERSE
                    && phase != Phase.VERIFY_BED && !(phase==Phase.COLOR && retryLane!=0)) {
                indexPulse=practicePollen && phase==Phase.INDEX && !pending && validEntrance
                        && l>=40 && l<triggerMm && r>PAIR_RIGHT_MM;
                indexPulseMs=indexClearMs=-1;
                if (practice && (phase==Phase.READY || phase==Phase.COLOR)) {
                    clearPairRecovery();
                    resetHeldEvidence();
                    practiceBedMask=0;
                    firstEdgeMs=-1;
                    // A paired entrance contact can be followed by the bed
                    // crossing before the next clear bed sample. Preserve
                    // the clear arms observed immediately beforehand.
                    if(!pair) armedBeds=0;
                    pollenAtEntrance=bothBlockedAtEntry=bothBlockedNow=false;
                }
                entranceProbe=probe;
                pending = !probe;
                if(!probe)episodes++;
                resetVote();
            }
            clear = pair ? Math.max(clearMm,PAIR_CLEAR_MM) : clearMm;
            rightClear = rightRelease(clearMm);
        }
        // Keep the front roller running during storage only until the next
        // ball reaches the entrance. Latch contact through sensor bounce so
        // it cannot creep into the reversing/indexing shared belt.
        if(practice && storing() && !stagedEntrance && (active || entranceBlocked || pending)) {
            stagedEntrance=true;
            stageEventPending=true;
        }
    }

    private long deadline, gateUntil;
    private int indexStart, indexTicks;
    private boolean skipIndex;
    private int routedColor;
    private boolean shortNectarTransport;
    private int retryLane;
    private final int[] votes = new int[4];
    private int samples, winner;
    private long voteUntil;
    private int armedBeds,bandArmedBeds,bandCandidateBeds;
    private final double[] bandBaseline=new double[4];
    private long pausedStorageAt=-1;
    double roller, belt, wheels;
    boolean bedsUp = true;
    int episodes, rejected, unread;

    private boolean storing() {
        return phase==Phase.DELAY || phase==Phase.RELEASE || phase==Phase.REVERSE
                || phase==Phase.REENGAGE || phase==Phase.INDEX || phase==Phase.SETTLE || phase==Phase.GATE;
    }
    boolean busy() { return phase != Phase.READY && phase != Phase.COLOR; }
    boolean waiting() { return pending && winner == 0; }

    // An unread crossing used to keep COLOR pending forever after the ball left.
    // Never infer a color or a stored ball. Both raw sensors must show clear.
    boolean recoverSeek(long now, boolean requested, int color) {
        // Practice handles unread crossings in update(). A disabled seek
        // request used to reset clearSince before every practice sample.
        if (practice) return false;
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
    private boolean unclassified() { return (entranceProbe && phase==Phase.READY) || phase==Phase.COLOR || phase==Phase.VERIFY_BED; }
    boolean needsBed() { return unclassified() || phase == Phase.TRANSPORT; }
    boolean gateOpen(long now) { return nectarGateHeld || now < gateUntil; }
    String status() {
        if(pausedStorageAt>=0)return "PAUSED_"+phase.name();
        if(entranceProbe && phase==Phase.READY)return "WAITING_FOR_BALL";
        if (phase==Phase.VERIFY_BED) return phase.name();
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
        // Blank polls cannot consume the first valid color's practice window.
        // Once evidence exists, keep its original deadline for every lane.
        boolean knownColor=color>=1 && color<=3;
        if (voteUntil == 0 || (practice && samples==0 && knownColor)) voteUntil = now + VOTE_MS;
        if (active && knownColor) {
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
    private boolean crossed(int bit, double mm, double threshold,double partner) {
        if (!valid(mm)) {bandCandidateBeds&=~bit;return false;}
        int channel=Integer.numberOfTrailingZeros(bit);
        if (mm > Math.max(BED_CLEAR_MM, threshold)) {
            armedBeds |= bit;bandArmedBeds &= ~bit;
        } else if(practice && phase==Phase.READY && (pending || entranceProbe)
                && mm>=threshold && (armedBeds&bit)==0) {
            // At the start of a new pass40..45mm is genuinely outside the
            // detection gate. Require a large drop before consuming this arm.
            armedBeds|=bit;bandArmedBeds|=bit;bandBaseline[channel]=mm;
        }
        if (mm >= threshold || (armedBeds & bit) == 0) {bandCandidateBeds&=~bit;return false;}
        if((bandArmedBeds&bit)!=0) {
            boolean known=bit<=2?(entranceColors==(1<<1)||routedColor==1)
                    :(entranceColors==(1<<2)||entranceColors==(1<<3)||routedColor>1);
            if(!known)return false;
            if(!valid(partner) || partner>55) {bandCandidateBeds&=~bit;return false;}
            if((bandCandidateBeds&bit)==0) {
                if(mm>20 && bandBaseline[channel]-mm<12)return false;
                bandCandidateBeds|=bit;return false;
            }
        }
        armedBeds &= ~bit;bandArmedBeds &= ~bit;bandCandidateBeds &= ~bit;
        return true;
    }

    // Sample both pairs before routing to establish a baseline.
    int bedEdges(double pl, double pr, double nl, double nr, double threshold) {
        if (indexPulse && !(valid(pl) && valid(pr) && valid(nl) && valid(nr)
                && pl>Math.max(BED_CLEAR_MM,threshold) && pr>Math.max(BED_CLEAR_MM,threshold)))
            indexPulse=false;
        boolean left = crossed(1, pl, threshold,pr), right = crossed(2, pr, threshold,pl);
        boolean nlEdge=crossed(4,nl,threshold,nr), nrEdge=crossed(8,nr,threshold,nl);
        boolean nectar=nlEdge | nrEdge;
        if (practice && unclassified()) {
            bedSampleGeneration++;
            if(left) bedCrossings|=1;
            if(right) bedCrossings|=2;
            if(nlEdge) bedCrossings|=4;
            if(nrEdge) bedCrossings|=8;
            blockedPairs=(valid(pl) && valid(pr) && pl<threshold && pr<threshold?1:0)
                    | (valid(nl) && valid(nr) && nl<threshold && nr<threshold?2:0);
        }
        if(practice && ((phase==Phase.READY && (pending || entranceProbe)) || phase==Phase.COLOR)) {
            occupiedP.arm(pl,pr);occupiedN.arm(nl,nr);
        }
        if(practice && (phase==Phase.COLOR || phase==Phase.VERIFY_BED || phase==Phase.TRANSPORT)) {
            occupiedP.observe(pl,pr);occupiedN.observe(nl,nr);
        }
        if (practice && (pending || entranceProbe)) {
            bothBlockedNow=valid(pl) && valid(pr) && pl<threshold && pr<threshold;
            if (phase==Phase.READY) {
                bothBlockedAtEntry=bothBlockedNow;
                // Preserve a clear-to-close distance baseline even if one
                // sensor is in the40..45mm hysteresis band. A fresh crossing
                // on the other sensor is still mandatory for held recovery.
                if (!valid(entryPL) && !valid(entryPR) && valid(pl) && valid(pr) && pl>=threshold && pr>=threshold) {
                    entryPL=pl;
                    entryPR=pr;
                }
            }
        }
        if (practice && unclassified()) {
            conflictingLane |= nectar;
            if (practiceBedMask==0 && left!=right && valid(entryPL) && valid(entryPR))
                heldPollenBit=left?1:2;
            if (left) practiceBedMask |= 1;
            if (right) practiceBedMask |= 2;
            if (heldPollenBit!=0) {
                double near=heldPollenBit==1?pl:pr;
                double other=heldPollenBit==1?pr:pl;
                double baseline=heldPollenBit==1?entryPR:entryPL;
                if (!valid(near) || near>CLOSE_BED_MM || !valid(other)) heldPollenBit=0;
                // First ball in session 1798069126568: 88.5 -> 57.2 mm.
                // Require stronger motion in the outer 5 mm.
                double drop=baseline-other;
                partnerApproached=(other<=PARTNER_MM && drop>=PARTNER_DROP_MM)
                        || (other<=OUTER_PARTNER_MM && drop>=STRONG_DROP_MM);
            }
        }
        return (left || right ? 1 : 0) | (nectar ? 2 : 0);
    }

    private void resetHeldEvidence() {
        entryPL=entryPR=Double.NaN;
        heldPollenBit=0;
        partnerApproached=false;
    }

    private void clearPairRecovery() {
        occupiedP.reset();occupiedN.reset();bandArmedBeds=bandCandidateBeds=0;
        entranceColors=bedCrossings=blockedPairs=0;
        pairStableSince=-1;
        sampledGeneration=bedSampleGeneration;
        recoveryConflict=false;
    }

    private void clearPracticeEvidence() {
        clearPairRecovery();
        resetHeldEvidence();
        practiceBedMask=0;
        firstEdgeMs=-1;
        conflictingLane=false;
        pollenAtEntrance=bothBlockedAtEntry=bothBlockedNow=false;
    }

    void cancel() {
        unverifiedBedGuard.reset();
        shortNectarTransport=false;
        nectarGateHeld=false;
        retryLane=0;
        captureUntil=nextCaptureMs=0;pausedStorageAt=-1;
        readyBackgroundSince=-1;
        freshColorArmed=false;
        practicePollen=false;
        colorSince=transportSince=indexSince=-1;
        clearPracticeEvidence();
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
        nectarGateHeld=false;
        retryLane=0;
        gateUntil = 0;
        deadline = now + REJECT_MS;
        armedBeds = routedColor = 0;
    }

    private void startStorageReverse(long now) {
        long duration=practice && !practicePollen ? practiceNectarReverseMs : REVERSE_MS;
        phase=Phase.REVERSE;
        deadline=now+duration;
        if(practice && !practicePollen)practiceEvent="NECTAR_REVERSE_MS_"+duration;
    }

    boolean pauseStorage(long now) {
        if(!practice || !storing())return false;
        if(pausedStorageAt<0)pausedStorageAt=now;
        roller=belt=wheels=0;
        return true;
    }
    boolean storageTransaction() {return practice && storing();}

    private void startColorCapture(long now) {
        if(captureMs>0 && now>=nextCaptureMs) {
            captureUntil=now+captureMs;
            nextCaptureMs=now+1000;
        }
    }

    // Keep already stored balls on their beds. A failed pass reverses the
    // intake roller only, then resumes collection under the driver request.
    // An unclassified throat ball must not be assigned a lane or counted.
    private int retryUnconfirmed(long now, String reason) {
        unread++;
        String lane=retryLane==1?"POLLEN":retryLane!=0?"NECTAR":"UNKNOWN";
        retryLane=0;
        nectarGateHeld=false;
        gateUntil=0;
        shortNectarTransport=false;
        captureUntil=0;
        colorSince=transportSince=-1;
        clearPracticeEvidence();
        resetEntrance();
        resetVote();
        armedBeds=routedColor=0;
        phase=Phase.RETRY_REVERSE;
        deadline=now+REJECT_MS;
        roller=-REJECT_POWER;
        belt=wheels=0;
        bedsUp=true;
        practiceEvent="INTAKE_RETRY_"+lane+"_"+reason;
        return 0;
    }

    // route: 0 automatic, 1 Pollen only, 2 alliance Nectar only.
    // Return one inventory event on bed confirmation, never on entrance detection.
    int update(long now, boolean requested, int color, int alliance, int route,
               int pollen, int nectar, int edges, int ticks, long gateMs) {
        practiceEvent="";
        if(stageEventPending) {
            practiceEvent="INTAKE_STAGED_AT_ENTRANCE";
            stageEventPending=false;
        }
        practiceFault=false;
        if(pausedStorageAt>=0) {
            long pause=now-pausedStorageAt;
            pausedStorageAt=-1;
            if(pause<0 || pause>1000)return practiceStop("STORAGE_INTERRUPTED");
            deadline+=pause;
            if(indexSince>=0)indexSince+=pause;
            practiceEvent="STORAGE_RESUMED";
        }
        int confirmed = 0;
        boolean full = pollen + nectar >= 4;
        boolean verifying=phase==Phase.VERIFY_BED;
        if (phase==Phase.RETRY_REVERSE && !requested) {
            cancel();
            return 0;
        }
        if (verifying && (!requested || active || full || now>deadline)) {
            if (requested && !full)
                return retryUnconfirmed(now,"BED_UNCONFIRMED");
            unread++;
            return practiceStop("BED_UNCONFIRMED");
        }
        if (!busy() && (!requested || full)) {
            if (pending) unread++;
            cancel();
            return 0;
        }
        // Background distance may never clear between balls. A fresh color
        // after a quiet interval can queue the next ball during storage. Its
        // vote cannot reroute the gate or conveyor until storage finishes.
        if(practice && !pending && !entranceProbe && (phase==Phase.READY || phase==Phase.TRANSPORT || storing())) {
            if(color==0) {
                if(readyBackgroundSince<0)readyBackgroundSince=now;
                if(now-readyBackgroundSince>=150)freshColorArmed=true;
            }
            if(active && freshColorArmed && (phase==Phase.READY || storing())
                    && (color!=0 || phase==Phase.READY)) {
                if(phase==Phase.READY) {
                    entranceProbe=true;
                    clearPracticeEvidence();
                    armedBeds=0;
                } else {
                    pending=true;
                    episodes++;
                    resetVote();
                    startColorCapture(now);
                    practiceEvent="QUEUED_FRESH_COLOR";
                }
                freshColorArmed=false;
                readyBackgroundSince=-1;
            } else if(color!=0)readyBackgroundSince=-1;
        } else {
            readyBackgroundSince=-1;
            freshColorArmed=false;
        }
        // Either entrance can see the empty ramp/background. Distance alone
        // cannot start a timed pass. Require color or a fresh bed crossing.
        // Keep sampling without moving stored balls or inventing inventory.
        if(entranceProbe && (phase==Phase.READY || storing())) {
            if((color>=1 && color<=3) || (phase==Phase.READY && edges!=0)) {
                entranceProbe=false;
                startColorCapture(now);
                if(practiceBedMask!=0 && firstEdgeMs<0)firstEdgeMs=now;
                pending=true;
                episodes++;
                resetVote();
                // Consume a fresh bed pair in this same poll. Deferring COLOR
                // until the switch below discards the only clear-to-blocked
                // edge of a quick, colorless Pollen pass.
                if(phase==Phase.READY && edges!=0)phase=Phase.COLOR;
            } else if(phase==Phase.READY) {
                // Two close entrance readings corroborate an object without
                // guessing its type or starting a transport/color deadline.
                if(closePairContact)startColorCapture(now);
                roller=now<captureUntil?0:ROLLER_POWER;
                belt=wheels=0;
                bedsUp=true;
                practiceEvent=now<captureUntil?"COLOR_CAPTURE_ROLLER_PAUSE":"ENTRANCE_WAIT_COLOR";
                return 0;
            }
        }
        // A valid RGB sample ends the roller-only capture immediately.
        // Unknown close contact still has the bounded capture window.
        if (practice && color>=1 && color<=3 && now<captureUntil) captureUntil=now;
        if (!requested || full) {
            pending = false;
            resetVote();
        }
        if (indexPulse) {
            // Preserve the queued vote on any evidence of a second ball.
            // Only one blocked poll followed by sustained clear space can
            // be dismissed, and only before the original index ends.
            if (!pending || color!=0 || edges!=0 || (phase!=Phase.INDEX && phase!=Phase.SETTLE)) {
                indexPulse=false;
            } else if (indexPulseMs<0) {
                indexPulseMs=now;
            } else if (active || !entranceClear || (indexClearMs<0 && now-indexPulseMs>150)) {
                indexPulse=false;
            } else if (indexClearMs<0) {
                indexClearMs=now;
            } else if (now-indexClearMs>=150) {
                indexPulse=pending=false;
                resetVote();
                practiceEvent="INDEX_ENTRANCE_CLEARED";
            }
        }
        if (practice && (unclassified() || pending)) {
            if(active && color>=1 && color<=3) entranceColors|=1<<color;
            if (pending && (phase==Phase.READY || phase==Phase.COLOR)) {
                retryLane=entranceColors==(1<<1) && route!=2 ? 1
                        : entranceColors==(1<<alliance) && alliance>1 && route!=1 && nectar<3
                        ? alliance : 0;
            }
            int expected=entranceColors==(1<<1)?1:entranceColors==(1<<alliance)?alliance:0;
            int mask=expected==1?3:12;
            int pair=expected==1?1:2;
            recoveryConflict|=expected!=0 && (bedCrossings & (mask^15))!=0;
            boolean fresh=sampledGeneration!=bedSampleGeneration;
            sampledGeneration=bedSampleGeneration;
            boolean eligible=expected!=0 && !recoveryConflict && fresh && entranceClear && !active
                    && (bedCrossings&mask)==mask && (blockedPairs&pair)!=0;
            if(!eligible) pairStableSince=-1;
            else if(pairStableSince<0) pairStableSince=now;
            if(verifying && eligible && now-pairStableSince>=150
                    && (route==0 || (route==1 && expected==1) || (route==2 && expected==alliance))
                    && (expected==1 || nectar<3)) {
                pending=false;
                resetVote();
                routedColor=expected;
                edges=expected==1?1:2;
                phase=Phase.TRANSPORT;
                transportSince=now;
                practiceEvent=expected==1?"LATE_POLLEN_STABLE_PAIR":"LATE_NECTAR_STABLE_PAIR";
            }
        }
        if (practice && pending) {
            if (color>1) conflictingLane=true;
            if (active && color==1) pollenAtEntrance=true;
            if (unclassified() && practiceBedMask!=0 && firstEdgeMs<0) firstEdgeMs=now;
        }
        // A glancing Nectar can produce only one RGB sample. Route it while
        // it is still at the splitter. Bed evidence remains mandatory to count.
        boolean shortNectar=practice && pending && (phase==Phase.READY || phase==Phase.COLOR)
                && entranceColors==(1<<alliance) && alliance>1 && route!=1 && nectar<3 && !full;
        if (practice && pending && phase==Phase.COLOR && nectarGateHeld && !shortNectar) {
            nectarGateHeld=false;
            gateUntil=0;
        }
        if(shortNectar && active && color==alliance) {
            nectarGateHeld=true;
            gateUntil=now+gateMs;
            practiceEvent="NECTAR_ENTRANCE_GATE";
        }
        if (pending) vote(now, color);
        if(shortNectar && phase==Phase.COLOR && entranceClear && !active && winner==0) {
            winner=alliance;
            shortNectarTransport=true;
            practiceEvent="NECTAR_SHORT_CROSSING_ROUTE";
        }
        // A stored ball can keep one bed sensor covered. In that case require
        // a Pollen sample from this crossing and a newly rearmed bed sensor
        // returning to blocked while its partner is also blocked.
        boolean loadedPollen=practice && pollen>0 && bothBlockedAtEntry && pollenAtEntrance
                && !conflictingLane && route!=2 && !gateOpen(now);
        // Session 1798067087180: right stayed at 6.4 mm, left moved from
        // 68.6 to 47.2 mm. Keep the normal 40 mm threshold for all lanes.
        boolean heldPollen=practice && phase==Phase.COLOR && pollen+nectar<4
                && pollenAtEntrance && heldPollenBit!=0 && practiceBedMask==heldPollenBit
                && partnerApproached && edges==0 && firstEdgeMs>=0 && now-firstEdgeMs>=40
                && colorSince>=0 && now-colorSince<=450;
        // After the entrance clears there are no more color samples. If a
        // fresh bed crossing arrives on the same poll as a completed vote
        // (or just before its deadline), consume it before COLOR loses it.
        boolean votedPollen=phase==Phase.COLOR && edges==1 && practiceBedMask!=0
                && (winner==1 || (samples>=2 && votes[1]==samples));
        // A fast colorless ball can block both beds on the poll before the
        // paired entrance releases. Keep that fresh two-bed edge for one
        // sensor interval; the next poll must still see both beds blocked.
        boolean latchedBedPair=practiceBedMask==3 && firstEdgeMs>=0
                && now-firstEdgeMs<=150 && bothBlockedNow
                && (bedCrossings&3)==3 && (bedCrossings&12)==0;
        boolean bedPair=(edges==1 && practiceBedMask!=0
                && (practiceBedMask==3 || (loadedPollen && bothBlockedNow)))
                || latchedBedPair;
        // A real two-bed crossing can finish while the right entrance sensor
        // remains covered by the next staged ball or its shifted background.
        boolean pollenBedsPastEntrance = pollenAtEntrance && leftEntranceClear
                && practiceBedMask==3 && bothBlockedNow && bedPair;
        if (practice && unclassified() && pending && (winner==0 || winner==1) && route!=2
                && !gateOpen(now) && ((entranceClear && !active) || pollenBedsPastEntrance) && !conflictingLane
                && now-firstEdgeMs<=150 && (heldPollen || votedPollen || bedPair)) {
            boolean latchedNoNewEdge=latchedBedPair && edges==0;
            pending=false;
            resetVote();
            phase=Phase.TRANSPORT;
            if (latchedNoNewEdge) edges=1;
            if (heldPollen) {
                // Consume the previous crossing once. The caller still logs
                // zero raw edges for this follow-up observation.
                edges=1;
                practiceEvent=pollen==3?"POLLEN_FOURTH_HELD_EDGE":"POLLEN_HELD_EDGE";
            } else if (votedPollen) practiceEvent="POLLEN_VOTE_BED_EDGE";
            else practiceEvent=latchedNoNewEdge?"POLLEN_LATCHED_BED_PAIR"
                    :practiceBedMask==3?"POLLEN_BED_PAIR_NO_VOTE":"POLLEN_LOADED_BED_EDGE";
            if (verifying) practiceEvent="LATE_"+practiceEvent;
        }
        // Existing balls can cover both sensors throughout a new arrival.
        // Require current entrance color plus a fresh two-sensor excursion
        // and stable return; static occupied readings cannot add inventory.
        if(practice && (phase==Phase.COLOR || phase==Phase.VERIFY_BED || phase==Phase.TRANSPORT)) {
            int expected=phase==Phase.TRANSPORT?routedColor
                    :entranceColors==(1<<1)?1:entranceColors==(1<<alliance)?alliance:0;
            boolean isP=expected==1;
            boolean allowed=expected!=0 && (isP?pollen>0:nectar>0&&nectar<3)
                    && !recoveryConflict && (bedCrossings&(isP?12:3))==0
                    && (route==0 || (route==1&&isP) || (route==2&&!isP))
                    && (!isP || !gateOpen(now));
            if(allowed && (isP?occupiedP:occupiedN).ready(now,isP)) {
                pending=false;resetVote();routedColor=expected;
                phase=Phase.TRANSPORT;transportSince=now;edges=isP?1:2;
                practiceEvent=isP?"POLLEN_OCCUPIED_BED_RETURN":"NECTAR_OCCUPIED_BED_RETURN";
            }
        }
        switch (phase) {
            case READY:
                if (pending && pairActive) practiceEvent="PAIRED_ENTRANCE";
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
                    if (!isPollen) {
                        gateUntil = now + gateMs;
                        if (practice) nectarGateHeld=true;
                    }
                    if (practice) retryLane=routedColor;
                    phase = Phase.TRANSPORT;
                    transportSince=now;
                }
                break;
            case VERIFY_BED:
                // The belt is already stopped. Only fresh bed evidence above
                // can resume a cycle. Never silently admit another ball.
                if (now>=deadline) {
                    if (requested) return retryUnconfirmed(now,"BED_UNCONFIRMED");
                    unread++;
                    return practiceStop("BED_UNCONFIRMED");
                }
                break;
            case RETRY_REVERSE:
                if (now>=deadline) {
                    resetEntrance();
                    phase=Phase.READY;
                    practiceEvent="INTAKE_RETRY_READY";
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
                if(shortNectarTransport && edges!=2) return practiceStop("BED_LANE_MISMATCH");
                shortNectarTransport=false;
                // The physical lane wins. A simultaneous crossing uses the vote.
                int lane = edges == 3 ? routedColor : edges == 1 ? 1 : alliance;
                if (full || (lane != 1 && nectar >= 3)) {
                    reject(now);
                    break;
                }
                confirmed = lane;
                nectarGateHeld=false;
                retryLane=0;
                practicePollen = practice && lane==1;
                full = pollen + nectar == 3;
                skipIndex = full || (lane != 1 && nectar == 2);
                armedBeds = routedColor = 0;
                // A late arrival coasted into the bed. Do not restart the
                // forward belt for the usual transport delay.
                phase = verifying ? Phase.RELEASE : Phase.DELAY;
                deadline = now + (verifying ? BED_TRAVEL_MS : BED_DELAY_MS);
                break;
            case DELAY:
                if (now >= deadline) {
                    if (practicePollen) {
                        phase=Phase.RELEASE;
                        deadline=now+BED_TRAVEL_MS;
                        break;
                    }
                    startStorageReverse(now);
                }
                break;
            case RELEASE:
                if (now>=deadline) {
                    startStorageReverse(now);
                }
                break;
            case REVERSE:
                if (practicePollen) {
                    if (now>=deadline) {
                        phase=Phase.REENGAGE;
                        deadline=now+BED_TRAVEL_MS;
                    }
                    break;
                }
                // Match, Shot Route and Nectar still index immediately.
                // fall through
            case REENGAGE:
                if (now >= deadline) {
                    if (skipIndex) {
                        if (practicePollen) practiceEvent="POLLEN_FULL_SKIP_INDEX";
                        phase = gateOpen(now) ? Phase.GATE : Phase.READY;
                        break;
                    }
                    indexStart = ticks;
                    indexTicks = practicePollen ? practicePollenTicks
                            : practice ? practiceNectarTicks : INDEX_TICKS;
                    phase = Phase.INDEX;
                    indexSince=now;
                }
                break;
            case INDEX:
                long indexMs = now-indexSince;
                // At gain 16 a moving belt can cross the target early and
                // rebound. Give the Hub time to brake before dropping power.
                boolean fastIndex = indexTicks<=200;
                int tolerance = indexMs >= 1000 ? LOADED_TOLERANCE
                        : fastIndex && indexMs>=500 ? 3 : INDEX_TOLERANCE;
                if (practicePollen && (!fastIndex || indexMs>=400) && Math.abs(indexTarget()-ticks)<=tolerance) {
                    phase=Phase.SETTLE;
                    deadline=now+SETTLE_MS;
                } else if (!practicePollen && ticks - indexStart >= indexTicks) {
                    if(practice)practiceEvent="NECTAR_INDEX_TICKS_"+(ticks-indexStart);
                    phase = gateOpen(now) ? Phase.GATE : Phase.READY;
                }
                break;
            case SETTLE:
                if (now>=deadline) {
                    practiceEvent="POLLEN_INDEX_TICKS_"+(ticks-indexStart);
                    phase=gateOpen(now)?Phase.GATE:Phase.READY;
                }
                break;
            case GATE:
                if (!gateOpen(now)) phase = Phase.READY;
                break;
        }

        // A second vote can run while storing, but cannot change the gate,
        // belt or wheels until storage and the previous gate timer finish.
        if (phase == Phase.READY && pending) phase = Phase.COLOR;
        if (practice) {
            if (!unclassified()) {
                colorSince=clearSince=-1;
                if(phase!=Phase.TRANSPORT)clearPracticeEvidence();
            }
            else if (phase==Phase.COLOR) {
                if (colorSince<0) colorSince=now;
                // Session 1798064282492 showed 143 ticks of coast after the
                // first unread crossing. Keep polling without extending power.
                if (entranceClear && !active) {
                    if (clearSince<0) clearSince=now;
                    if (now-clearSince>=(loadedPollen?450:200)) {
                        resetVote();
                        phase=Phase.VERIFY_BED;
                        deadline=now+VERIFY_BED_MS;
                        practiceEvent="WAIT_BED_STOPPED";
                    }
                }
                if (colorSince>=0 && now-colorSince>=1200) {
                    if (requested) return retryUnconfirmed(now,"COLOR_TIMEOUT");
                    return practiceStop("COLOR_TIMEOUT");
                }
            }
            if (phase==Phase.TRANSPORT && now-transportSince>=2000) {
                if (requested) return retryUnconfirmed(now,"BED_TIMEOUT");
                return practiceStop("BED_TIMEOUT");
            }
            if (phase==Phase.INDEX && now-indexSince>=1500) return practiceStop("INDEX_TIMEOUT");
        }
        roller = requested && !full && !pending ? ROLLER_POWER : 0;
        if (practice && phase==Phase.COLOR && requested && !full) {
            long elapsed=now-colorSince;
            if (elapsed<160 || (entranceBlocked && elapsed>=450 && elapsed<600))
                roller=ROLLER_POWER;
            // Keep a recognized ball feeding until bed confirmation or the
            // bounded retry timeout, even after a glancing RGB sample.
            if (retryLane!=0)
                roller=ROLLER_POWER;
        }
        // A short roller-only capture also spans an early routing decision.
        // Do not pause or restart the conveyor as part of RGB capture.
        if (practice && now<captureUntil && phase!=Phase.REJECT && phase!=Phase.RETRY_REVERSE) {
            roller=0;
            practiceEvent="COLOR_CAPTURE_ROLLER_PAUSE";
        }
        // The front roller has its own motor. During storage it may collect
        // empty space, but a sensed next ball waits at the entrance while
        // the shared belt reverses and indexes the prior one. Historical
        // profiles retain their recorded roller outputs.
        if(captureMs>0 && storing())roller=requested && !full && !stagedEntrance
                && !active && !entranceProbe && !entranceBlocked && entranceClear
                && !gateOpen(now) && now>=captureUntil ? ROLLER_POWER : 0;
        if(!storing())stagedEntrance=false;
        if (phase == Phase.REJECT) roller = requested ? -REJECT_POWER : 0;
        if (phase == Phase.RETRY_REVERSE) roller = requested ? -REJECT_POWER : 0;
        boolean forward = phase == Phase.COLOR || phase == Phase.TRANSPORT || phase == Phase.DELAY;
        bedsUp = phase != Phase.REVERSE && phase != Phase.RELEASE;
        belt = phase==Phase.REVERSE ? -BELT_POWER : (forward || phase == Phase.INDEX ? BELT_POWER : 0);
        if (positionIndex()) belt=Math.min(INDEX_POWER_LIMIT,BELT_POWER);
        wheels = forward || !bedsUp ? -SHOOTER_REVERSE : 0;
        return confirmed;
    }

    private int practiceStop(String why) {
        cancel();
        practiceEvent=why;
        practiceFault=true;
        return 0;
    }
}
