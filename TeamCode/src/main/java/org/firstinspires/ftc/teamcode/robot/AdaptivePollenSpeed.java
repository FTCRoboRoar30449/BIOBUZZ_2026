package org.firstinspires.ftc.teamcode.robot;

/** Adaptive RED only. The map target remains the reference for feeding and
 * learning. Adjust the velocity request to the Hub, never the map itself. */
final class AdaptivePollenSpeed {
    // PollenBench rpm-1798071625633, trial 2, unloaded at 3030 RPM.
    static final double KP=3.20, KI=.075, KD=0, KF=13.45;
    // Combined empty-load trials, Dec 25. Kept local to Adaptive practice.
    static final double LOW_KP=3.20, LOW_KI=.25, LOW_P_KF=14.50, LOW_N_KF=14.08;
    static final long DUAL_START_MS=300;
    static long dualStartDelay(double startVolts) {
        if(!Double.isFinite(startVolts))return DUAL_START_MS;
        return Math.max(DUAL_START_MS,Math.min(800,Math.round(DUAL_START_MS+Math.max(0,12.1-startVolts)*3000)));
    }
    static boolean lowLoadProfile(double startVolts) {
        return Double.isFinite(startVolts) && startVolts>=11.9 && startVolts<12.6;
    }
    // Measured on the practice battery near 12.65 V before spin-up.
    static boolean combinedProfile(double startVolts) {
        return startVolts>=12.6 && startVolts<=12.9;
    }

    static boolean nectarDipSpeed(double first,double second,double target) {
        return target>0 && Double.isFinite(target) && Double.isFinite(first) && Double.isFinite(second)
                && Math.min(first,second)>=target*.60 && Math.min(first,second)<target*.965;
    }
    static boolean useBenchGains(double startVolts) {
        // Decide once before LOAD. Keep the previous lower-voltage settings
        // below the provisional crossover or if the supply reading is absent.
        return Double.isFinite(startVolts) && startVolts>=12.6;
    }

    private static final long STEP_MS=150, MAX_GAP_MS=250;
    private static final double MAX_STEP_RPM=60, MAX_TRIM_FRACTION=.10;
    // Pedro pose noise changes an armed target by fractions of an RPM every
    // loop. Keep the regulator's dwell and trim across those small updates.
    private static final double TARGET_JUMP_RPM=10;
    private double target,trim,command;
    private long since,last,spinStart;
    private int direction;
    private double windowMin,windowMax;
    private int samples;
    private long stableSince;

    void reset() {
        target=trim=command=0;
        direction=0;
        samples=0;
        since=last=-1;
    }

    static boolean overSpeed(double measured,double target) {
        return measured>target*1.02;
    }

    double commandRpm() { return command; }

    long firstDwellMs(boolean benchPollenOnly) {
        return benchPollenOnly && samples>=4 && last-stableSince>=150
                ? 150 : HiveGuard.setupReadyMs(true,false);
    }

    private void observeWindow(long now,double measured) {
        if (!HiveGuard.nearTrialSpeed(measured,target) || overSpeed(measured,target)) {
            samples=0;
            return;
        }
        // About one encoder velocity increment at Station 1. Do not
        // shorten the wait while the wheel is still accelerating.
        if (samples==0 || now<=last || now-last>100 ||
                Math.max(windowMax,measured)-Math.min(windowMin,measured)>target*.015) {
            windowMin=windowMax=measured;
            stableSince=now;
            samples=1;
        } else {
            windowMin=Math.min(windowMin,measured);
            windowMax=Math.max(windowMax,measured);
            samples++;
        }
    }

    double update(long now,double measured,double desired) {
        return update(now,measured,desired,false);
    }

    double update(long now,double measured,double desired,boolean benchBeforeFirstFeed) {
        if (!(desired>0 && Double.isFinite(desired))) {
            reset();
            return 0;
        }
        if (target<=0 || Math.abs(target-desired)>TARGET_JUMP_RPM) {
            reset();
            spinStart=now;
        }
        target=desired;
        observeWindow(now,measured);
        // Session 1798072023882 held 2957-3000 at a 3029 target. Only
        // compensate after spin-up. Never chase a launch dip or stalled wheel.
        boolean slow=benchBeforeFirstFeed && now-spinStart>=2200 && trim<=0
                && measured>=target*.95 && measured<target;
        int next=!Double.isFinite(measured) ? 0 : overSpeed(measured,target) ? 1
                : slow ? -2 : trim>0 && measured<target ? -1 : 0;
        if (next!=direction || now<last || now-last>MAX_GAP_MS) {
            direction=next;
            since=now;
        }
        last=now;
        if (direction==-2 && now-since>=250) {
            double limit=Math.min(60,target*.02);
            trim=Math.max(-limit,trim-Math.min(30,(target-measured)*.75));
            since=now;
        } else if (direction!=0 && direction!=-2 && now-since>=STEP_MS) {
            double step=Math.min(MAX_STEP_RPM,Math.max(10,Math.abs(measured-target)*.5));
            trim=Math.max(0,Math.min(MAX_TRIM_FRACTION*target,trim+direction*step));
            since=now;
        }
        command=target-trim;
        return command;
    }
}
