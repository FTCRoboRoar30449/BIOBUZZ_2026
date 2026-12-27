package org.firstinspires.ftc.teamcode.robot;

/** Local fallback for the known Red Nectar glancing view in Adaptive practice. */
final class AdaptiveIntakeColor {
    private long last=-1;
    private int consecutive;
    private static final long EVIDENCE_MS=400;
    void reset() {last=-1;consecutive=0;}
    int sample(long ms,boolean active,double distance,float hue,float saturation,float value,int level,int classified) {
        boolean candidate=classified==0 && active && Double.isFinite(distance) && distance>=0 && distance<50
                && hue>35 && hue<=60 && saturation>=.45f && value>=.5f && level>=300;
        // A glancing ball repeatedly moves outside the distance/RGB gate.
        // Unknown gaps abstain; only a new qualified sample can emit a class.
        // A real conflicting class, clock reversal or stale evidence resets it.
        if(classified!=0 || (last>=0 && (ms<=last || ms-last>EVIDENCE_MS)))reset();
        if(!candidate)return classified;
        consecutive=last>=0 && ms>last && ms-last<=EVIDENCE_MS?consecutive+1:1;
        last=ms;
        return consecutive>=2?2:0;
    }
}
