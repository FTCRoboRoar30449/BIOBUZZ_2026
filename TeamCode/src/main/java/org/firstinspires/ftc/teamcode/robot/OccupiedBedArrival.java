package org.firstinspires.ftc.teamcode.robot;

/** Evidence of a new arrival moving an already-covered pair of bed sensors. */
final class OccupiedBedArrival {
    private double left=Double.NaN,right=Double.NaN,baseL,baseR,peakL,peakR;
    private boolean armed;
    private long generation,checkedGeneration,stableSince=-1,lastFresh=-1;
    private int stableSamples;

    void reset() {
        armed=false;left=right=Double.NaN;generation=checkedGeneration=0;
        stableSince=lastFresh=-1;stableSamples=0;
    }
    void arm(double l,double r) {
        if(armed || !valid(l) || !valid(r) || l>20 || r>20)return;
        armed=true;baseL=peakL=l;baseR=peakR=r;left=l;right=r;
    }
    void observe(double l,double r) {
        if(!armed)return;
        left=l;right=r;generation++;
        if(valid(l) && valid(r)) {peakL=Math.max(peakL,l);peakR=Math.max(peakR,r);}
    }
    boolean ready(long now) {
        if(!armed || checkedGeneration==generation)return false;
        checkedGeneration=generation;
        if(lastFresh>=0 && (now<lastFresh || now-lastFresh>150)) {
            stableSince=-1;stableSamples=0;
        }
        lastFresh=now;
        boolean returned=valid(left)&&valid(right)&&peakL-baseL>=12&&peakR-baseR>=12
                && peakL>=20&&peakR>=20&&left<=20&&right<=20
                && left<=baseL+8&&right<=baseR+8;
        if(!returned) {stableSince=-1;stableSamples=0;return false;}
        if(stableSince<0)stableSince=now;
        stableSamples++;
        return stableSamples>=3&&now-stableSince>=150;
    }
    private static boolean valid(double v) {return Double.isFinite(v)&&v>=0;}
}
