package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.ShooterAdapter.*;

/** Run with -ea alongside HiveShotChecks. Uses the real solver and feed interlocks. */
public final class HiveGuardChecks {
    private static final double LIMIT = 105;
    private static final HiveGuard guard = new HiveGuard();

    private static boolean feed(long t, int lanes, boolean moving, boolean settled, double p, double n) {
        return guard.hold(t, lanes, moving, settled, HiveGuard.atSpeed(p, 3000, .95),
                HiveGuard.atSpeed(n, 3000, .95), 150, 80) == null;
    }

    public static void main(String[] args) {
        if (!HiveGuardChecks.class.desiredAssertionStatus()) throw new AssertionError("Use -ea");
        for (Alliance a : Alliance.values()) {
            ShooterAdapter s = new ShooterAdapter(a);
            int samples = 0, pBlocked = 0, nBlocked = 0, mixedBlocked = 0, accepted = 0;
            for (int x=24; x<=120; x+=2) for (int y=0; y<=144; y+=2) {
                Target t = s.hiveTargetForPosition(x,y);
                if (t == null) continue;
                for (int h=-180; h<180; h+=30) {
                    samples++;
                    FirePlan p = s.planForLoad(t,x,y,h,4,0);
                    FirePlan n = s.planForLoad(t,x,y,h,0,3);
                    FirePlan m = s.planForLoad(t,x,y,h,1,2);
                    if (p.valid && !HiveGuard.reachable(p,LIMIT)) pBlocked++;
                    if (n.valid && !HiveGuard.reachable(n,LIMIT)) nBlocked++;
                    if (m.valid && !HiveGuard.reachable(m,LIMIT)) mixedBlocked++;
                    if (HiveGuard.reachable(m,LIMIT)) accepted++;
                }
            }
            assert samples==16872 && pBlocked==3451 && nBlocked==3435;
            assert mixedBlocked==2908 && accepted==4745;
            double close = a==Alliance.RED ? 55.31 : 80.81;
            assert !HiveGuard.reachable(s.planForLoad(Target.AUDIENCE_SIDE,close,31.25,-90,0,3),LIMIT);
            assert HiveGuard.reachable(s.planForLoad(Target.AUDIENCE_SIDE,close,31.25,90,0,3),LIMIT);
            double[][] poses = {{55.31,31.25,90},{63.19,112.75,-90},{43,33,336},{53,29,356},
                    {74,32,36},{40,109,226},{59,116,188},{80,108,146}};
            for (int i=0;i<poses.length;i++) {
                double x=poses[i][0], y=poses[i][1], h=poses[i][2];
                if(a==Alliance.BLUE) {
                    x=i==0?80.81:i==1?88.69:144-x;
                    h=180-h;
                }
                Target t=s.hiveTargetForPosition(x,y);
                assert HiveGuard.reachable(s.planForLoad(t,x,y,h,1,2),LIMIT);
                assert HiveGuard.reachable(s.planForLoad(t,x,y,h,0,3),LIMIT);
                assert HiveGuard.reachable(s.planForLoad(t,x,y,h,4,0),LIMIT);
            }
            System.out.println(a+" poses="+samples+" blocked P/N/mixed="+pBlocked+"/"+nBlocked+"/"+mixedBlocked
                    +" reachable mixed="+accepted+" all 8 presets passed for 3 loads");
        }
        assert !HiveGuard.atSpeed(Double.NaN,3000,.95);
        assert !HiveGuard.atSpeed(3000,0,.95);
        assert !feed(0,2,true,true,0,3000);
        assert !feed(500,2,false,true,0,3000);
        assert !feed(649,2,false,true,0,3000);
        assert feed(650,2,false,true,0,2850);
        for (int i=0;i<3;i++) {
            int t=700+i*200;
            assert !feed(t,2,false,true,0,2849);
            assert !feed(t+20,2,false,true,0,2900);
            assert !feed(t+99,2,false,true,0,2900);
            assert feed(t+100,2,false,true,0,2900);
        }
        assert !feed(1300,3,false,true,3000,3000);
        assert feed(1380,3,false,true,3000,3000);
        assert !feed(1400,3,false,true,2800,3000);
        assert !feed(1500,3,false,true,3000,2800);
        assert !feed(1600,3,false,false,3000,3000);
        assert !feed(1700,3,false,true,3000,3000);
        assert feed(1780,3,false,true,3000,3000);
        assert !feed(1800,3,true,true,3000,3000);
        assert !feed(2000,1,false,true,3000,0);
        assert feed(2150,1,false,true,3000,0);
        assert !feed(2160,2,false,true,0,3000);
        assert feed(2240,2,false,true,0,3000);
        guard.reset();
        assert !feed(3000,2,false,true,0,3000);
        assert !feed(3200,0,false,true,3000,3000);
        System.out.println("Motion, settle, three RPM dips, lane changes, dual wheel gating and reset passed");
    }
}
