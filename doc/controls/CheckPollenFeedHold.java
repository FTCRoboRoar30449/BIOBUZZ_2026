package org.firstinspires.ftc.teamcode.robot;

import java.nio.file.Files;
import java.nio.file.Paths;

public class CheckPollenFeedHold {
    public static void main(String[] args) throws Exception {
        long base=System.currentTimeMillis()+2000;
        for (int sign:new int[]{1,-1}) {
            double cmd=sign*14.593575182098794;
            RobotHardware hw=new RobotHardware();
            TurretController t=CheckAdaptiveTurret.init(hw,cmd);
            hw.ticks=-sign*378;
            assert !t.isSettled(base);
            t.capturePracticeFeedAim(base,t.getMeasuredDeg());
            assert !t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
            hw.ticks=-sign*377;
            assert t.isSettled(base);
            t.capturePracticeFeedAim(base,t.getMeasuredDeg());
            hw.ticks=-sign*378;
            assert !t.isSettled(base);
            assert t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
            assert !t.holdsPracticeFeedAim(base,Double.NaN);
            assert !t.holdsPracticeFeedAim(base,106);
            hw.ticks=-sign*379;
            assert !t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
            hw.ticks=-sign*378;
            t.clearVolleyAim();
            assert !t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
            hw.ticks=-sign*377;
            t.capturePracticeFeedAim(base,t.getMeasuredDeg());
            t.setTurretDeg(cmd+.001);
            assert !t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
            t.setTunedHive(true,true);
            t.capturePracticeFeedAim(base,t.getMeasuredDeg());
            assert !t.holdsPracticeFeedAim(base,t.getMeasuredDeg());
        }
        RobotHardware hw=new RobotHardware();
        TurretController t=CheckAdaptiveTurret.init(hw,14.593575182098794);
        int extra=0,rows=0;
        for(String row:Files.readAllLines(Paths.get(args[0]))){
            String[] x=row.split(",",-1);
            if (!"1".equals(x[0]))continue;
            long ms=Long.parseLong(x[1]);
            if (ms<7648 || ms>9721)continue;
            double enc=Double.parseDouble(x[20]),rpm=Double.parseDouble(x[9]),target=Double.parseDouble(x[10]);
            if(ms==7648){assert t.encoderSettled(base+ms,enc);t.capturePracticeFeedAim(base+ms,enc);}
            if(!t.encoderSettled(base+ms,enc)){assert t.holdsPracticeFeedAim(base+ms,enc);extra++;}
            assert !AdaptivePollenSpeed.overSpeed(rpm,target) && HiveGuard.nearTrialSpeed(rpm,target);
            rows++;
        }
        assert extra>15 && rows>35;
        System.out.println("Raw retry replay, continuous-feed aim and speed only: "+rows+" samples, including "+extra+" one-tick holds. Restart, mirror, invalid, clearing and Nectar checks passed.");
    }
}
