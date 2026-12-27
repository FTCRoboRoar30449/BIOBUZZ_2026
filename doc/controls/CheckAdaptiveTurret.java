package org.firstinspires.ftc.teamcode.robot;

import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.List;

/** Desktop harness. Original encoder samples until the correction, then synthetic responses. */
public final class CheckAdaptiveTurret {
    static TurretController init(RobotHardware hw, double cmd) {
        TurretController.ZERO_SETTLE_MS=0;
        TurretController t=new TurretController(hw);
        t.zeroForRedMap();
        t.update();
        t.setTunedHive(true,false);
        t.setTurretDeg(cmd);
        return t;
    }
    static void followUp(String file, int sign) throws Exception {
        RobotHardware hw=new RobotHardware();
        double cmd=sign*14.580014135342882;
        TurretController t=init(hw,cmd);
        double original=hw.pos, first=0;
        long base=System.currentTimeMillis()+1000, last=-1;
        int count=0;
        for (String row: Files.readAllLines(Paths.get(file))) {
            String[] x=row.split(",",-1);
            if (!x[0].equals("1") || !x[2].equals("AIM")) continue;
            long now=base+Long.parseLong(x[1]);
            hw.ticks=(int)Math.round(-sign*Double.parseDouble(x[20])*8192/360);
            t.setTurretDeg(cmd);
            boolean ready=HiveGuard.nearTrialSpeed(Double.parseDouble(x[9]),Double.parseDouble(x[10]));
            if (!t.correctAdaptivePollenDrift(now,ready)) continue;
            count++;
            assert ready && !t.isSettled(now) && t.getCommandedDeg()==cmd;
            double trim=sign*(original-hw.pos)*840;
            System.out.println("1798069988371 sign="+sign+" step="+count+" ms="+(now-base)+" total adjustment="+trim);
            if (count==1) {
                assert Math.abs(trim-2.075259302157118)<.05;
                first=trim;
            } else {
                assert now-last>=1050 && Math.abs(trim-first-1)<1e-6;
            }
            last=now;
            if (count==2) break;
        }
        assert count==2;
        // Stuck after two steps: never push farther or permit a feed.
        assert !t.correctAdaptivePollenDrift(last+800,true);
        assert !t.correctAdaptivePollenDrift(last+1150,true);
        assert !t.isSettled(last+1150);
        // A measured crossing can only undo part of the applied correction.
        hw.ticks=-sign*267;
        assert !t.correctAdaptivePollenDrift(last+1250,true);
        assert t.correctAdaptivePollenDrift(last+1560,true);
        double remaining=sign*(original-hw.pos)*840;
        assert remaining>=0 && remaining<first;
        assert !t.correctAdaptivePollenDrift(last+2380,true);
        assert !t.correctAdaptivePollenDrift(last+2780,true);
        assert !t.isSettled(last+2780);
        hw.ticks=-sign*335;
        assert t.isSettled(last+2810);
    }
    public static void main(String[] args) throws Exception {
        List<String> data=Files.readAllLines(Paths.get(args[0]));
        for (int sign:new int[]{1,-1}) {
            if (args.length>1) followUp(args[1],sign);
            double cmd=sign*14.599466684677282;
            RobotHardware hw=new RobotHardware();
            TurretController t=init(hw,cmd);
            double original=hw.pos;
            long base=System.currentTimeMillis()+1000, adjusted=-1;
            int count=0;
            for(String row:data) {
                String[] x=row.split(",",-1);
                if (!x[0].equals("1") || !x[2].equals("AIM")) continue;
                long now=base+Long.parseLong(x[1]);
                hw.ticks=(int)Math.round(-sign*Double.parseDouble(x[20])*8192/360);
                boolean ready=HiveGuard.nearTrialSpeed(Double.parseDouble(x[9]),Double.parseDouble(x[10]));
                if (t.correctAdaptivePollenDrift(now,ready)) {
                    assert !t.isSettled(now);
                    assert ready && now-base>4000;
                    adjusted=now;
                    count++;
                    assert Math.abs((original-hw.pos)*840-sign*2.5)<1e-6;
                    assert t.getCommandedDeg()==cmd;
                    System.out.println("Session 1798069508849 sign="+sign+" correction at "+(now-base)+" ms, encoder "+t.getMeasuredDeg());
                    break;
                }
            }
            assert count==1;
            assert !t.isSettled(adjusted+750);
            assert !t.correctAdaptivePollenDrift(adjusted+750,true);
            hw.ticks=-sign*335;
            assert !t.isSettled(adjusted+749);
            assert t.isSettled(adjusted+750);
            t.setTunedHive(false,false);
            t.setTunedHive(true,false);
            t.setTurretDeg(cmd);
            assert hw.pos==original;
            hw.ticks=-sign*417; // >3.5 degrees from requested aim
            assert !t.correctAdaptivePollenDrift(adjusted+2000,true);
            assert !t.correctAdaptivePollenDrift(adjusted+2350,true);
            hw.ticks=-sign*392;
            assert !t.correctAdaptivePollenDrift(adjusted+2700,true);
            assert !t.correctAdaptivePollenDrift(adjusted+2999,false);
            assert !t.correctAdaptivePollenDrift(adjusted+3100,true);
            assert !t.correctAdaptivePollenDrift(adjusted+3399,true);
            t.setTunedHive(true,true);
            assert !t.correctAdaptivePollenDrift(adjusted+3800,true);
            assert !t.correctAdaptivePollenDrift(adjusted+4150,true);
            assert hw.pos==original;
        }
        RobotHardware edge=new RobotHardware();
        TurretController t=init(edge,104);
        edge.ticks=-2305;
        long now=System.currentTimeMillis()+2000;
        assert !t.correctAdaptivePollenDrift(now,true);
        assert !t.correctAdaptivePollenDrift(now+320,true);
        assert !t.isSettled(now+320);
        System.out.println("Replay, mirror, bounded corrections, 750 ms settle, retained gate, reset, interrupted dwell, Nectar and travel limit passed");
    }
}
