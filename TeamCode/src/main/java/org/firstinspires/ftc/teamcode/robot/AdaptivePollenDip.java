package org.firstinspires.ftc.teamcode.robot;

/** One Pollen exit estimate per recovered wheel-speed drop in Adaptive practice.
 * Both speed signals come from the same motor. Forward belt travel is the
 * independent check. Only driver review establishes the actual outcome. */
final class AdaptivePollenDip {
    private static final long REFERENCE_MS=250, CONFIRM_MS=150;
    private final double[] readyRpm=new double[4];
    private final long[] readyMs=new long[4];
    private int next;
    private double reference, firstDrop, firstRpm;
    private long candidateMs;
    private boolean pending, feeding, standardCandidate;
    String event="", diagnostic="";
    private long lastFeedMs=-1;

    void reset() {
        pending=feeding=standardCandidate=false;
        reference=0;
        java.util.Arrays.fill(readyRpm,0);
        event="";
        lastFeedMs=-1;
    }

    private boolean low(double rpm,double target) {
        // Session 1798070828116 fell 3257 -> 2957 but stayed above the
        // original 2928 cutoff. Require a large loss on BOTH observations
        // when using wheel speed instead of the fixed low threshold.
        return rpm<target*.965 || (rpm<target && reference-rpm>=250);
    }

    boolean sample(long ms, boolean feed, double rpm, double target, double dropTps,
                   double threshold, double confirmFraction, boolean eligible,
                   int forwardTicks, double minimumTicks, boolean previousExit) {
        event="";
        diagnostic="";
        if (!(target>0 && Double.isFinite(target) && Double.isFinite(rpm)
                && Double.isFinite(dropTps) && rpm>=target*.6)) {
            reset();
            return false;
        }

        // A feed pause on the first low sample is normal. Preserve the
        // reference through recovery, but never carry it into a new feed.
        // Preserve measured reference and a pending dip across a short speed
        // recovery pause. A new volley or a stale pause still resets it.
        if (feed && !feeding && (lastFeedMs<0 || ms-lastFeedMs>REFERENCE_MS)) reset();
        if(feed) lastFeedMs=ms;
        feeding=feed;
        if (pending) {
            pending=false;
            // The second launch in 1798070295888 advanced only 106 ticks.
            // For a short advance require two strong encoder slowdowns and
            // a deepening dip after a previously confirmed exit.
            boolean shortAdvance=previousExit && forwardTicks>=100 && forwardTicks<minimumTicks
                    && firstDrop>=.8*threshold && dropTps>=.8*threshold
                    && rpm<firstRpm && reference-rpm>=300;
            if (ms>candidateMs && ms-candidateMs<=CONFIRM_MS
                    && reference-rpm>=120 && low(rpm,target)
                    && Math.max(firstDrop,dropTps)>=.75*threshold
                    && (firstDrop+dropTps)*.5>=threshold*confirmFraction
                    && forwardTicks>0 && ((standardCandidate && forwardTicks>=minimumTicks) || shortAdvance)) {
                String confirmed="ref_rpm="+Math.round(reference)+" low_rpm="+Math.round(Math.min(firstRpm,rpm))
                        +" drop_tps="+Math.round(firstDrop)+" confirm_tps="+Math.round(dropTps)
                        +" belt_delta="+forwardTicks+" assisted="+(firstDrop<=threshold)
                        +" relative="+(firstRpm>=target*.965 || rpm>=target*.965)+" short_advance="+shortAdvance;
                reset();
                event=confirmed;
                return true;
            }
        }
        if (candidateMs>0 && ms>candidateMs && ms-candidateMs<=CONFIRM_MS && event.isEmpty()) {
            diagnostic="check ref="+Math.round(reference)+" rpm="+Math.round(rpm)
                    +" drop="+Math.round(dropTps)+" belt="+forwardTicks
                    +" eligible="+eligible+" low="+low(rpm,target)
                    +" refLoss="+Math.round(reference-rpm)+" ageMs="+(ms-candidateMs)
                    +" meanDrop="+Math.round((firstDrop+dropTps)*.5)+" minBelt="+minimumTicks;
        }
        if (feed && rpm>=.95*target) {
            readyRpm[next]=Math.min(rpm,target*1.08);
            readyMs[next]=ms;
            next=(next+1)%readyRpm.length;
        }
        reference=0;
        for (int i=0;i<readyMs.length;i++)
            if (ms>=readyMs[i] && ms-readyMs[i]<=REFERENCE_MS)
                reference=Math.max(reference,readyRpm[i]);
        // The second exit in session 1798068303811 lost 257 RPM but only
        // 98 ticks/s on the position channel. Require more velocity evidence
        // when using a smaller position step. Both paths share one latch.
        standardCandidate=reference-rpm>=(dropTps>threshold?120:170);
        if (eligible && low(rpm,target) && dropTps>=.5*threshold
                && (standardCandidate || (previousExit && dropTps>=.8*threshold && reference-rpm>=120))) {
            firstDrop=dropTps;
            firstRpm=rpm;
            candidateMs=ms;
            pending=true;
            diagnostic="candidate ref="+Math.round(reference)+" rpm="+Math.round(rpm)
                    +" drop="+Math.round(dropTps)+" belt="+forwardTicks;
        }
        return false;
    }
}
