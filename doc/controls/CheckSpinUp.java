package org.firstinspires.ftc.teamcode.robot;

/** Replay the fixed station's 3075 RPM trial, including a speed dip and a restart. */
public final class CheckSpinUp {
    private static void checkNectarFeed() {
        RobotHardware hw = new RobotHardware();
        TurretController t = new TurretController(hw);
        TurretController.ZERO_SETTLE_MS = 0;
        t.useFixedStationMap();
        t.zeroAtServoZero();
        t.update();
        t.setTurretDeg(28.431100034279183);
        long now=System.currentTimeMillis()+2000;
        hw.ticks=-692;
        assert t.isSettled(now);
        hw.ticks=-693;
        assert !t.isSettled(now);
        t.setNectarTrial(true);
        assert t.isSettled(now) && t.arrivalToleranceDeg()==2.10;
        assert !t.correctStationDrift(now,true) && !t.correctStationDrift(now+350,true);
        hw.ticks=-694;
        assert t.isSettled(now+400);
        hw.ticks=-695;
        assert !t.isSettled(now+500);
        t.setTurretDeg(-28.431100034279183);
        hw.ticks=693;
        assert t.isSettled(now+500);
        t.setNectarTrial(false);
        assert !t.isSettled(now+500);
        t.setNectarTrial(true);
        t.setTurretDeg(104);
        hw.ticks=-2390;
        assert !t.isSettled(now+500);
        System.out.println("Nectar 1797990467281 first five feeds and 23 blocked presses replay: +/-2.023 allowed, 2.111 and >105 rejected, Pollen isolated passed");
        var f = new NectarFeed();
        assert NectarFeed.POWER == .95;
        // Last Red Nectar attempt. The original continuous belt was still
        // running at 2357 RPM. The recovery after 1619 ms is synthetic.
        int[][] data={{0,3300},{80,3343},{175,3300},{257,3214},{350,2829},
                {426,2786},{508,2529},{588,2486},{678,2357},{758,2486},
                {835,2571},{910,2743},{990,2786},{1077,2829},{1169,2871},
                {1260,3000},{1358,3000},{1453,3129},{1538,3129},{1619,3171}};
        f.begin(0,1700);
        for(int[] sample:data) {
            var expected = sample[0]<350 ? NectarFeed.Action.RUN : NectarFeed.Action.WAIT;
            assert f.update(sample[0],sample[1],3300,true)==expected;
        }
        assert f.poweredMs()==350;
        assert f.update(1700,3300,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(1800,3300,3300,false)==NectarFeed.Action.WAIT;
        assert f.update(1900,3300,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(2049,3300,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(2050,3300,3300,true)==NectarFeed.Action.RUN;
        assert f.update(2350,2850,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(2900,3300,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(3050,3300,3300,true)==NectarFeed.Action.RUN;
        assert f.update(4100,3300,3300,true)==NectarFeed.Action.DONE;
        assert f.poweredMs()==1700 && !f.running();
        f.begin(0,1700);
        assert f.update(1,Double.NaN,3300,true)==NectarFeed.Action.WAIT;
        assert f.update(2501,0,3300,true)==NectarFeed.Action.TIMEOUT;
        assert f.update(2700,3300,3300,true)==NectarFeed.Action.TIMEOUT;
        f.begin(0,1700);
        assert f.update(7500,3300,3300,true)==NectarFeed.Action.TIMEOUT;
        System.out.println("Nectar 3300 RPM dip replay, two holds, aim, recovery, powered time and timeout passed");
    }
    private static void replayScoringShot() {
        RobotHardware hw = new RobotHardware();
        TurretController t = new TurretController(hw);
        TurretController.ZERO_SETTLE_MS = 0;
        t.useFixedStationMap();
        t.zeroAtServoZero();
        t.update();
        double cmd = 14.582896871334526;
        t.setTurretDeg(cmd);
        long now = System.currentTimeMillis() + 1000;
        hw.ticks = -378; // +16.6113, error +2.0284. Cannot acquire here.
        t.captureVolleyAim(now);
        assert !t.isSettled(now) && Double.isNaN(t.getVolleyReferenceDeg());
        hw.ticks = -375; // +16.4795 from 108806 ms
        t.captureVolleyAim(now);
        double first = t.getVolleyReferenceDeg();
        assert Math.abs(first - 16.47949) < .0001;
        double servo = hw.pos;
        HiveGuard g = new HiveGuard();
        int[][] data = {{108806,375,3043},{109333,376,3000},{109433,376,2957},
                {109598,378,2743},{109671,378,2786},{109782,378,2871},
                {109871,378,2914},{109974,378,2914},{110097,378,2957}};
        int resume = -1;
        for(int[] sample : data) {
            int ms = sample[0], rpm = sample[2];
            hw.ticks = -sample[1];
            t.setTurretDeg(cmd);
            assert t.isSettled(now + ms) && t.getVolleyReferenceDeg()==first && hw.pos==servo;
            boolean released = g.hold(ms,1,false,t.isSettled(now+ms),HiveGuard.atSpeed(rpm,3024.55,.95),
                    false,150,80,true)==null && HiveGuard.indexReady(rpm,3024.55,true);
            if (ms>=109598 && released && resume<0) resume=ms;
        }
        assert resume == 109871;
        // 3035 RPM run. Six ticks at 82858 ms, then five until cancellation.
        hw.ticks = -381;
        assert !t.isSettled(now);
        t.checkVolleyRecoil();
        assert t.getVolleyReferenceDeg()==first;
        hw.ticks = -380;
        assert t.isSettled(now) && t.getVolleyReferenceDeg()==first && hw.pos==servo;
        hw.ticks = -382;
        assert !t.isSettled(now);
        t.checkVolleyRecoil();
        assert Double.isNaN(t.getVolleyReferenceDeg());
        hw.ticks = -380;
        assert !t.isSettled(now);
        System.out.println("3035 RPM six-tick pause, five-tick recovery and larger drift rejection passed");
        hw.ticks = -378;
        t.clearVolleyAim();
        assert !t.isSettled(now);
        hw.ticks = -375;
        t.captureVolleyAim(now);
        t.setTurretDeg(cmd+.01);
        assert Double.isNaN(t.getVolleyReferenceDeg());
        t.setTurretDeg(103);
        hw.ticks = -2388;
        t.captureVolleyAim(now);
        assert Double.isFinite(t.getVolleyReferenceDeg());
        hw.ticks = -2390; // beyond 105 deg despite small movement
        assert !t.isSettled(now);
        t.zeroAtServoZero();
        assert Double.isNaN(t.getVolleyReferenceDeg());
        System.out.println("Scoring shot replay: RPM blocks at 2743, restart eligible at 109871 ms. First feed, drift, reset and 105 deg limits passed");
    }

    private static void checkAlignment() {
        RobotHardware hw = new RobotHardware();
        TurretController t = new TurretController(hw);
        TurretController.ZERO_SETTLE_MS = 0;
        t.useFixedStationMap();
        t.zeroAtServoZero();
        t.update();
        t.setTurretDeg(14.588);
        double original = hw.pos;
        hw.ticks = -386; // +16.96 at E3. No shaft movement after the original trim.
        long now = System.currentTimeMillis() + 1000;
        assert !t.correctStationDrift(now, true);
        assert !t.correctStationDrift(now+200, false);
        assert !t.correctStationDrift(now+300, true);
        assert !t.correctStationDrift(now+599, true);
        assert t.correctStationDrift(now+600, true);
        assert (original-hw.pos)*840 > 2.37 && (original-hw.pos)*840 <= 2.38;
        assert t.getCommandedDeg()==14.588 && !t.isSettled();
        assert !t.correctStationDrift(now+1349, true);
        assert !t.correctStationDrift(now+1350, true);
        assert !t.correctStationDrift(now+1649, true);
        assert t.correctStationDrift(now+1650, true);
        assert (original-hw.pos)*840 > 3.37 && (original-hw.pos)*840 <= 3.38;
        assert !t.correctStationDrift(now+2400, true);
        assert !t.correctStationDrift(now+2700, true);
        assert !t.isSettled(now+2700);
        // Simulate successful motion on the second pulse. Full settling and
        // wheel dwell must both finish before the first forward belt command.
        hw.ticks = -350;
        HiveGuard gate = new HiveGuard();
        assert !ready(gate,2399,3171,t.isSettled(now+2399),false);
        assert !ready(gate,2400,3171,t.isSettled(now+2400),false);
        assert !ready(gate,2769,3171,t.isSettled(now+2769),false);
        assert ready(gate,2770,3171,t.isSettled(now+2770),false);
        t.setTurretDeg(0);
        assert hw.pos==TurretController.SERVO_AT_ZERO;
        t.setTurretDeg(-15);
        original=hw.pos;
        hw.ticks=450; // too far off
        assert !t.correctStationDrift(now+2000,true);
        assert !t.correctStationDrift(now+2400,true);
        hw.ticks=350; // already in tolerance
        assert !t.correctStationDrift(now+2800,true);
        assert !t.correctStationDrift(now+3200,true);
        hw.ticks=392;
        assert !t.correctStationDrift(now+3600,true);
        assert t.correctStationDrift(now+3900,true) && hw.pos > original;
        hw.ticks=290; // crossed to the opposite side, no chasing
        assert !t.correctStationDrift(now+4800,true);
        assert !t.correctStationDrift(now+5150,true);
        t.setTurretDeg(105);
        hw.ticks=-2330;
        assert !t.correctStationDrift(now+4300,true);
        assert !t.correctStationDrift(now+4700,true);
        System.out.println("Loaded +14.59 / +16.96 replay, bounded retry, stuck encoder and feed gates passed");
    }
    private static boolean ready(HiveGuard guard, long ms, double rpm, boolean aligned, boolean fed) {
        return guard.hold(ms, 1, false, aligned, HiveGuard.atSpeed(rpm,3075,fed ? .95 : .985), false,
                150, HiveGuard.setupReadyMs(true,fed),fed) == null
                && HiveGuard.indexReady(rpm,3075,fed);
    }

    private static void replayRecovery() {
        HiveGuard guard=new HiveGuard();
        // Hub log 1797976634280. Compare the same measured samples with the
        // previous three restart times. This is a gate replay, not a plant model.
        int[][] samples={{31945,3129},{32214,2914},{32346,2871},{32420,2957},{32515,3000},
                {33344,2914},{33443,2829},{33526,2957},{33616,2957},{33734,3043},
                {34466,3171},{34857,2871},{35013,2957},{35122,3043}};
        for(int[] s:samples) {
            boolean ready = guard.hold(s[0],1,false,true,HiveGuard.atSpeed(s[1],3100,.95),
                    false,150,HiveGuard.setupReadyMs(true,true),true)==null && HiveGuard.indexReady(s[1],3100,true);
            assert ready==(s[0]!=31945 && s[1]>=2945) : s[0];
        }
        assert !HiveGuard.indexReady(3000,3100,false) && HiveGuard.indexReady(3000,3100,true);
        assert !HiveGuard.indexReady(2849,3000,true) && HiveGuard.indexReady(2850,3000,true);
        assert !HiveGuard.indexReady(Double.NaN,3000,true);
        guard.reset();
        int[][] latest={{77072,3043},{77206,3000},{77358,2786},{77442,2743},{77527,2786},
                {77613,2871},{77751,2871},{77848,2914},{78391,2700},{78526,2786},{78660,2829},
                {78842,2914},{79389,2743},{79475,2829},{79559,2871},{79639,2871},{79742,2871},
                {79885,2957},{80259,2700},{80366,2743},{80463,2829},{80556,2871},{80655,2914}};
        for(int[] s:latest) {
            boolean ok = guard.hold(s[0],1,false,s[0]!=80259,HiveGuard.indexReady(s[1],3035,true),
                    false,150,80,true)==null;
            assert ok==(s[0]==77848 || s[0]==78842 || s[0]==79885 || s[0]==80655) : s[0];
        }
        assert guard.hold(80700,1,false,false,true,false,150,80,true)!=null;
        assert guard.hold(80800,1,false,true,true,false,150,80,true)!=null;
        assert guard.hold(80879,1,false,true,true,false,150,80,true)!=null;
        assert guard.hold(80880,1,false,true,true,false,150,80,true)==null;
        System.out.println("3035 RPM replay: 521 / 473 / 546 / 417 ms. Alignment still requires 80 ms.");
    }

    private static void checkOvershoot() {
        RobotHardware hw = new RobotHardware();
        TurretController t = new TurretController(hw);
        TurretController.ZERO_SETTLE_MS = 0;
        t.useFixedStationMap();
        t.zeroAtServoZero();
        t.update();
        double cmd = 14.577626127242524;
        t.setTurretDeg(cmd);
        double original = hw.pos;
        long now = System.currentTimeMillis()+1000;
        hw.ticks = -384; // 16.875 before both corrections
        assert !t.correctStationDrift(now,true) && t.correctStationDrift(now+300,true);
        double first = hw.pos;
        assert !t.correctStationDrift(now+1050,true) && t.correctStationDrift(now+1350,true);
        assert Math.abs((first-hw.pos)*840-1)<1e-7;
        hw.ticks = -265; // force the recorded overshoot at the smaller step too
        assert !t.isSettled(now+2100);
        assert !t.correctStationDrift(now+2100,true) && !t.correctStationDrift(now+2399,true);
        assert t.correctStationDrift(now+2400,true);
        assert first < hw.pos && hw.pos < original && t.getCommandedDeg()==cmd;
        assert !t.correctStationDrift(now+3150,true) && !t.correctStationDrift(now+3450,true);
        assert !t.isSettled(now+3450);
        hw.ticks = -330; // simulated successful response
        assert !t.isSettled(now+3149) && t.isSettled(now+3150);
        System.out.println("16.875 to 11.646 replay: one bounded backoff, no feed on stuck encoder passed");
    }

    public static void main(String[] args) {
        checkNectarFeed();
        checkOvershoot();
        replayScoringShot();
        checkAlignment();
        HiveGuard guard = new HiveGuard();
        replayRecovery();
        assert HiveGuard.setupReadyMs(false,false) == 120;
        assert HiveGuard.setupReadyMs(true,true) == 80;
        assert HiveGuard.atSpeed(2957,3075,.95) && !HiveGuard.nearTrialSpeed(2957,3075);
        assert HiveGuard.nearTrialSpeed(3043,3075) && !HiveGuard.reachedTrialSpeed(3043,3075);
        assert !HiveGuard.reachedTrialSpeed(Double.NaN,3075);
        assert !ready(guard,2287,2914,true,false);
        assert !ready(guard,2387,2957,true,false);
        assert !ready(guard,2535,3043,true,false);
        assert !ready(guard,2756,3086,true,false);
        assert !ready(guard,2904,3086,true,false);
        assert !ready(guard,2905,3043,true,false);
        assert ready(guard,2950,3086,true,false);
        assert !ready(guard,3000,2657,true,true);
        assert ready(guard,3050,3000,true,true);
        assert ready(guard,3129,3043,true,true);
        assert ready(guard,3130,3043,true,true);
        assert ready(guard,3400,3129,true,true);
        assert !ready(guard,3630,2914,true,true);
        assert ready(guard,3670,3086,true,true);
        assert guard.hold(3700,1,true,true,true,false,150,80)!=null;
        assert !ready(guard,3710,3086,true,true);
        assert !ready(guard,3859,3086,true,true);
        assert ready(guard,3860,3086,true,true);
        guard.reset();
        assert !ready(guard,4000,3043,true,false);
        assert !ready(guard,4360,2914,true,false);
        assert !ready(guard,4410,3043,true,false);
        assert !ready(guard,4760,3043,false,false);
        assert !ready(guard,4800,3043,true,false);
        assert !ready(guard,5169,3086,true,false);
        assert !ready(guard,5170,3043,true,false);
        assert ready(guard,5220,3086,true,false);
        System.out.println("Full first feed, overlapping recovery, repeated index and motion reset passed");
    }
}
