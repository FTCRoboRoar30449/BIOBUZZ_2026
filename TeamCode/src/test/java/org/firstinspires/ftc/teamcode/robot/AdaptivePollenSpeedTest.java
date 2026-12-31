package org.firstinspires.ftc.teamcode.robot;

/** Desktop regression checks for the Adaptive RED Pollen speed controller. */
public final class AdaptivePollenSpeedTest {
    public static void main(String[] args) {
        // Recorded single Nectar:3343RPM against3195.2 was accepted when
        // the low-voltage profile bypassed the shared speed regulator.
        AdaptivePollenSpeed nectar=new AdaptivePollenSpeed();
        assert AdaptivePollenSpeed.overSpeed(3342.857,3195.198);
        assert !AdaptivePollenSpeed.overSpeed(3214.286,3195.198);
        for(int ms=0;ms<=300;ms+=50)nectar.update(ms,3342.857,3195.198,false);
        assert nectar.commandRpm()<3195.198;
        nectar.reset();
        // Session 1798600433319: live Pedro noise changed 3190.7 by less than
        // one RPM while Nectar remained fast. The trim must not reset each loop.
        for(int t=0;t<=400;t+=50)
            nectar.update(t,3342.857,3190.7-t*.0005,false);
        assert nectar.commandRpm()<3140 : "pose jitter must preserve overspeed trim";
        assert nectar.update(450,3342.857,3230,false)==3230
                : "a real target jump starts a new regulation window";
        AdaptivePollenSpeed s=new AdaptivePollenSpeed();
        assert AdaptivePollenSpeed.combinedProfile(12.6) && AdaptivePollenSpeed.combinedProfile(12.9);
        assert !AdaptivePollenSpeed.combinedProfile(12.59) && !AdaptivePollenSpeed.combinedProfile(13.1);
        assert !AdaptivePollenSpeed.combinedProfile(Double.NaN);
        // Empty roller test 1798074684976: position-only candidates on a steady wheel.
        assert !AdaptivePollenSpeed.nectarDipSpeed(3042.86,3042.86,3100);
        assert !AdaptivePollenSpeed.nectarDipSpeed(3042.86,3085.71,3100);
        assert !AdaptivePollenSpeed.nectarDipSpeed(0,3100,3100);
        assert AdaptivePollenSpeed.nectarDipSpeed(2850,3000,3100);
        assert AdaptivePollenSpeed.nectarDipSpeed(3020,2920,3100);
        assert AdaptivePollenSpeed.useBenchGains(13.223);
        assert AdaptivePollenSpeed.useBenchGains(12.6);
        assert !AdaptivePollenSpeed.useBenchGains(12.052);
        assert !AdaptivePollenSpeed.useBenchGains(Double.NaN);
        assert !AdaptivePollenSpeed.useBenchGains(Double.POSITIVE_INFINITY);
        // Session 1798072023882. Trim only on sustained near-target
        // underspeed before the first Pollen-only feed.
        for (int t=0;t<=2400;t+=50) assert s.update(t,2957,3029,true)==3029;
        assert s.update(2450,2957,3029,true)==3059;
        for(int t=2500;t<=3000;t+=50) s.update(t,2957,3029,true);
        assert s.commandRpm()==3089;
        assert s.update(3050,3129,3029,true)==3089;
        assert s.update(3200,3129,3029,true)<=3029;
        s.reset();
        for (int t=0;t<=5000;t+=50) assert s.update(t,2657,3029,true)==3029;
        for (int t=5050;t<=6000;t+=50) assert s.update(t,2957,3029,false)==3029;
        assert s.update(6050,2957,3029,true)==3029;
        assert s.update(6410,2957,3029,true)==3029;
        assert s.update(6500,3043,3029,true)==3029;
        s.reset();
        // Unloaded 3030 RPM, second set, trial 2. Hold aim and chassis steady.
        int[] times={2269,2303,2337,2374,2409,2443,2481};
        double[] speeds={2957.1,3000,3000,3042.9,3000,3042.9,3042.9};
        for (int i=0;i<times.length;i++) {
            s.update(times[i],speeds[i],3030);
            assert s.firstDwellMs(true)==(i==6?150:370);
            assert s.firstDwellMs(false)==370;
        }
        s.update(2516,3085.7,3030);
        assert s.firstDwellMs(true)==370;
        s.update(3100,3042.9,3030);
        s.update(3175,3042.9,3030);
        s.update(3250,3042.9,3030);
        assert s.firstDwellMs(true)==370;
        s.update(3300,3042.9,3030);
        assert s.firstDwellMs(true)==150;
        s.update(3350,3257,3030);
        assert s.firstDwellMs(true)==370;
        s.reset();
        final double goal=3034;
        assert s.update(0,0,goal)==goal;
        assert s.update(40,3257,goal)==goal;
        assert s.update(189,3257,goal)==goal;
        assert s.update(190,3257,goal)==goal-60;
        assert s.update(240,3043,goal)==goal-60;
        assert s.update(300,2957,goal)==goal-60;
        assert s.update(340,3043,goal)==goal-60;
        assert s.update(410,2700,goal)==goal-60;
        assert s.update(560,2700,goal)==goal;
        assert s.update(610,3257,goal)==goal;
        assert s.update(901,3257,goal)==goal;
        for (long t=951;t<=2501;t+=50) {
            double request=s.update(t,3400,goal);
            assert request>=.9*goal && request<=goal;
        }
        assert Math.abs(s.commandRpm()-.9*goal)<1e-6;
        assert s.update(2600,3050,3100)==3100;
        s.reset();
        assert s.commandRpm()==0 && s.update(0,3300,Double.NaN)==0;
        assert !AdaptivePollenSpeed.overSpeed(goal*1.02,goal);
        assert AdaptivePollenSpeed.overSpeed(3129,goal);
        assert AdaptivePollenSpeed.overSpeed(3257,goal);
        // First feed must earn the full near-speed dwell again after overspeed.
        HiveGuard guard=new HiveGuard();
        double[] rpm={3043,3086,3257,3043,3043,3086,3043,3300};
        int[] time={0,300,375,425,700,794,795,850};
        for (int i=0;i<rpm.length;i++) {
            boolean ready=HiveGuard.nearTrialSpeed(rpm[i],goal)
                    && !AdaptivePollenSpeed.overSpeed(rpm[i],goal);
            String hold=guard.hold(time[i],1,false,true,ready,false,150,
                    HiveGuard.setupReadyMs(true,false));
            assert (hold==null)==(i==6);
        }
        // Synthetic bias and inertia, including an unbiased low-battery case.
        for (int bias:new int[]{0,100,223,266}) {
            s.reset();
            double v=0;
            int dwell=0;
            for (int t=0;t<=8000;t+=50) {
                double measured=Math.round(v*28/60)*60.0/28;
                double request=s.update(t,measured,goal);
                assert request<=goal;
                v+=(request+bias-v)*.1;
                if (HiveGuard.nearTrialSpeed(measured,goal) && !AdaptivePollenSpeed.overSpeed(measured,goal)) {
                    dwell+=50;
                    if (dwell>=420 && measured>=goal) break;
                } else dwell=0;
                assert t<8000 : "no stable feed window for bias "+bias;
            }
        }
        System.out.println("Pollen speed limits, dwell, quantization, feedback and reset passed");
    }
}
