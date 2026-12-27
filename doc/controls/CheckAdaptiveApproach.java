package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
import static org.firstinspires.ftc.teamcode.robot.ShotPlanner.*;

public class CheckAdaptiveApproach {
    static void replay(String path,int expected) throws Exception {
        RobotHardware hw=new RobotHardware();
        TurretController t=CheckAdaptiveTurret.init(hw,0);
        int last=0;
        for(String row:Files.readAllLines(Paths.get(path))) {
            String[] a=row.split(",");
            if(a[0].equals("step")||a[0].equals("0")) continue;
            int i=Integer.parseInt(a[0]);
            double cmd=Double.parseDouble(a[2]), servo=Double.parseDouble(a[4]),sample=Double.parseDouble(a[6]);
            if(i!=last){assert i==last+1;last=i;}
            t.setPracticePollenDeg(cmd);
            assert Math.abs(hw.pos-servo)<1e-7: "step "+i+" got "+hw.pos+" expected "+servo;
            assert t.getCommandedDeg()==cmd;
            hw.ticks=(int)Math.round(-sample*8192/360);
        }
        assert last==expected;
        System.out.println("Reproduced "+last+" E3 targets and all pulses "+path);
    }
    public static void main(String[] args) throws Exception {
        replay(args[0],36);
        replay(args[1],52);
        RobotHardware hw=new RobotHardware();
        TurretController t=CheckAdaptiveTurret.init(hw,0);
        for(int i=-1050;i<=1050;i++)for(boolean cw:new boolean[]{true,false}){
            double angle=i/10.0;
            double off=AdaptiveTurretAim.offset(angle,cw);
            assert Math.abs(off)<=7.5 && Math.abs(angle+off)<=105;
            if(Math.abs(angle)>92) assert off==0;
        }
        for(int sign:new int[]{1,-1}) {
            t.setPracticePollenDeg(sign*120);
            assert Math.abs(t.getCommandedDeg())==105;
            assert Math.abs((hw.pos-.39335)*840)<=105.00000001;
        }
        t.setPracticePollenDeg(75);
        assert t.getPracticeOffsetDeg()==1;
        hw.ticks=-1750;
        t.setPracticePollenDeg(75);
        assert t.getPracticeOffsetDeg()==1;
        t.setTunedHive(false,false); t.setTunedHive(true,true); t.setTurretDeg(75);
        assert Double.isNaN(t.getPracticeOffsetDeg());
        assert Math.abs((hw.pos-.39335)*840-75)<.00001;
        ShotPlanner p=ShotPlanner.forPractice();
        int valid=0, outside=0;
        for(int heading=-180;heading<180;heading++){
            double rel=ShotPlanner.turretDegToPoint(48,24,heading,48,72);
            assert Math.abs(Math.IEEEremainder(rel-(heading-90),360))<1e-8;
            for(int x:new int[]{42,48,60,72,84}){
                FirePlan plan=p.planForLoad(Target.AUDIENCE_SIDE,x,24,heading,1,0);
                if(HiveGuard.reachable(plan,105)){
                    assert plan.valid && Math.abs(plan.pollen.turretDeg)<=105;
                    valid++;
                    if(!p.usesShotMap(Target.AUDIENCE_SIDE,x,24,heading)) outside++;
                }
            }
        }
        assert outside>0;
        System.out.println("Heading wrap OK over 360 headings, "+valid+"/1800 reachable including "+outside+" off-map. Pulse limits, latch and lane reset passed.");
    }
}
