package org.firstinspires.ftc.teamcode.robot;

/** Evidence of a new arrival moving an already-covered pair of bed sensors. */
final class OccupiedBedArrival {
    private double left=Double.NaN,right=Double.NaN,baseL,baseR,peakL,peakR;
    private boolean armed;
    private long generation,checkedGeneration,stableSince=-1,lastFresh=-1;
    private int stableSamples;
    private long strongSince=-1;
    private int strongSamples;
    private boolean bothStrong;
    private long fastReturnedAt=-1;
    private long moderateAt=-1;
    private int moderateSamples;

    void reset() {
        armed=false;left=right=Double.NaN;generation=checkedGeneration=0;
        stableSince=lastFresh=-1;stableSamples=0;
        strongSince=fastReturnedAt=-1;strongSamples=0;bothStrong=false;
        moderateAt=-1;moderateSamples=0;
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
    boolean ready(long now) { return ready(now,false); }
    boolean ready(long now,boolean fastPollen) {
        if(!armed || checkedGeneration==generation)return false;
        checkedGeneration=generation;
        if(lastFresh>=0 && (now<lastFresh || now-lastFresh>150)) {
            stableSince=-1;stableSamples=0;
            strongSince=fastReturnedAt=-1;strongSamples=0;bothStrong=false;
            moderateAt=-1;moderateSamples=0;
        }
        lastFresh=now;
        boolean strongL=valid(left)&&left>=baseL+20;
        boolean strongR=valid(right)&&right>=baseR+20;
        if(strongL || strongR) {
            if(strongSince<0)strongSince=now;
            strongSamples++;
            bothStrong|=strongL&&strongR;
        }
        boolean returned=valid(left)&&valid(right)&&peakL-baseL>=12&&peakR-baseR>=12
                && peakL>=20&&peakR>=20&&left<=20&&right<=20
                && left<=baseL+8&&right<=baseR+8;
        // The single returned poll is accepted only when the NEXT fresh
        // reading shows both sensors clear. A one-sided clear remains unsafe.
        boolean bothClear=valid(left)&&valid(right)&&left>45&&right>45;
        // The two sensors are sampled at different instants. A ball can lift
        // each side in turn, then leave both clear without a blocked return.
        if(fastPollen && bothClear && bothStrong && strongSamples>=3
                && strongSince>=0 && now-strongSince>=150
                && peakL-baseL>=20 && peakR-baseR>=20)
            return true;
        // Session 1798404420684 P2: a colored arrival made a shallower
        // two-sided excursion, stayed in motion for three fresh readings,
        // then cleared both sensors. Its partner was already stored.
        if(fastPollen && moderateAt>=0 && now>moderateAt
                && now-moderateAt<=350 && bothClear && moderateSamples>=3)
            return true;
        boolean bothModerate=valid(left)&&valid(right)
                && left>=Math.max(20,baseL+12) && right>=Math.max(15,baseR+12);
        if(fastPollen && !bothClear && bothModerate && moderateAt<0) {
            moderateAt=now;moderateSamples=1;
        } else if(fastPollen && moderateAt>=0 && now>moderateAt
                && now-moderateAt<=350 && !bothClear
                && ((valid(left)&&left>=baseL+7) || (valid(right)&&right>=baseR+7)))
            moderateSamples++;
        if(fastPollen && fastReturnedAt>=0 && now>fastReturnedAt
                && now-fastReturnedAt<=150 && bothClear && bothStrong
                && strongSamples>=2 && strongSince>=0
                && fastReturnedAt-strongSince>=150
                && peakL-baseL>=20 && peakR-baseR>=20)
            return true;
        if(!returned) {stableSince=-1;stableSamples=0;fastReturnedAt=-1;return false;}
        // Session 1798400495529 P4: both occupied sensors rose together
        // over multiple fresh polls, then returned for just one poll before
        // clearing. The usual three-return dwell misses that real arrival.
        if(fastPollen && bothStrong && strongSamples>=2 && strongSince>=0
                && now-strongSince>=150 && fastReturnedAt<0)
            fastReturnedAt=now;
        if(stableSince<0)stableSince=now;
        stableSamples++;
        return stableSamples>=3&&now-stableSince>=150;
    }
    private static boolean valid(double v) {return Double.isFinite(v)&&v>=0;}
}
