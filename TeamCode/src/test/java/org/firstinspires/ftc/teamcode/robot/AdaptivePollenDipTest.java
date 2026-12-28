package org.firstinspires.ftc.teamcode.robot;

/** Run with -ea. Times and velocities from the Dec 23 Pollen feed. */
public final class AdaptivePollenDipTest {
    private static boolean poll(AdaptivePollenDip d,int ms,boolean feed,double rpm,
                                double drop,boolean eligible,int advance) {
        return d.sample(ms,feed,rpm,3035,drop,120,.5,eligible,advance,150,false);
    }
    public static void main(String[] args) {
        AdaptivePollenDip d=new AdaptivePollenDip();
        // High battery P1. A 300 RPM fall did not reach 96.5% of target.
        for (int i=0;i<6;i++) {
            d.reset();
            assert !poll(d,5342,true,i==1?3171:3257,5,false,862);
            assert !poll(d,5383,true,3129,64,true,950);
            assert !poll(d,5429,true,2957,110,i!=2,1051);
            boolean exit=poll(d,5488,true,i==3?3043:2957,i==4?0:83,true,i==5?90:1177);
            assert exit==(i==0) : "relative case "+i;
            if (exit) assert d.event.contains("relative=true");
        }
        for (int i=0;i<6;i++) {
            d.reset();
            assert !poll(d,9381,true,2957,5,false,31);
            assert !d.sample(9490,false,2829,3035,i==3?89:102,120,.5,true,108,150,i!=1);
            boolean exit=d.sample(9533,false,i==4?2700:2614,3035,i==5?88:114,120,.5,true,
                    i==2?99:106,150,i!=1);
            assert exit==(i==0) : "short advance case "+i;
            if (exit) assert d.event.contains("short_advance=true");
        }
        d.reset();
        assert !poll(d,5295,true,2914,-25,false,0);
        assert !poll(d,5347,true,2957,-43,false,20);
        assert !poll(d,5392,true,2914,31,false,68);
        assert !poll(d,5436,false,2871,53,true,120);
        assert !poll(d,5481,false,2700,98,true,171);
        assert poll(d,5529,false,2700,61,true,179);
        assert d.event.contains("assisted=true") && d.event.contains("ref_rpm=2957");
        // A prolonged low or noisy rebound cannot produce a second exit.
        assert !poll(d,5563,false,2700,150,true,183);
        assert !poll(d,5603,false,2700,140,true,191);
        assert !poll(d,6009,true,2914,-29,false,0);
        assert !poll(d,6057,true,3000,21,false,40);
        assert !poll(d,6256,false,2700,122,true,254);
        assert poll(d,6301,false,2743,51,true,256);
        assert d.event.contains("assisted=false");
        // No motion, reverse travel, too little advance, stale or missing
        // reference, startup mask, rebound, timestamp gap, jitter, timeout.
        for (int i=0;i<12;i++) {
            d.reset();
            assert !poll(d,0,i!=4,3043,0,false,0);
            int t=i==3?260:135;
            assert !poll(d,t,false,i==10?3000:2700,i==8?30:98,i!=5,0);
            if (i==9) d.reset();
            int travel=i==0?0:i==1?-170:i==2?149:180;
            assert !poll(d,t+(i==7?151:45),false,i==6?3035:i==11?Double.NaN:2700,
                    i==8?40:61,true,travel) : "false exit case "+i;
            assert d.event.isEmpty();
        }
        // A brief speed-gate pause and resume must not erase a pending exit.
        d.reset();
        assert !poll(d,2000,true,3043,0,false,0);
        assert !poll(d,2100,false,2700,98,true,170);
        assert d.diagnostic.contains("candidate");
        assert poll(d,2145,true,2700,61,true,180);
        assert !d.event.isEmpty();
        // Session 1798397817094: first feed begins before the median-rate
        // history is full. Priming ready RPM must preserve the first exit.
        d.reset();
        d.prime(34939,true,3000,3035);
        d.prime(34992,true,3000,3035);
        d.prime(35090,false,2829,3035);
        assert !d.sample(35155,false,2786,3035,89,120,.5,true,326,150,false);
        int replayExits=d.sample(35224,false,2786,3035,56,120,.5,true,322,150,false)?1:0;
        assert !d.sample(35545,true,2914,3035,0,120,.5,false,0,150,true);
        assert !d.sample(35628,true,2914,3035,0,120,.5,false,80,150,true);
        assert !d.sample(35767,false,2700,3035,115,120,.5,true,185,150,true);
        if (d.sample(35846,false,2786,3035,33,120,.5,true,186,150,true)) replayExits++;
        assert !d.sample(36313,true,2957,3035,0,120,.5,false,0,150,true);
        assert !d.sample(36373,true,3000,3035,0,120,.5,false,70,150,true);
        assert !d.sample(36592,false,2743,3035,101,120,.5,true,269,150,true);
        if (d.sample(36672,false,2829,3035,38,120,.5,true,269,150,true)) replayExits++;
        // The fourth observed launch is a strong short-advance dip whose RPM
        // has begun to recover on the confirming sample.
        assert !d.sample(36958,true,2914,3035,0,120,.5,false,0,150,true);
        assert !d.sample(37191,false,2614,3035,118,120,.5,true,125,150,true);
        if (d.sample(37257,false,2700,3035,84,120,.5,true,125,150,true)) replayExits++;
        assert replayExits==4 : "4P observed trace counted "+replayExits;
        assert d.event.contains("short_advance=true");
        d.reset();
        d.prime(36958,true,2914,3035);
        assert !d.sample(37191,false,2614,3035,118,120,.5,true,119,150,true);
        assert !d.sample(37257,false,2700,3035,84,120,.5,true,119,150,true);
        System.out.println("Practice Pollen dip replay, rearm and false-exit checks passed");
    }
}
