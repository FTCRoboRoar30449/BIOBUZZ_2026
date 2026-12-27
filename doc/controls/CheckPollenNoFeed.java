package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
public class CheckPollenNoFeed {
 public static void main(String[] args)throws Exception {
  for(int sign:new int[]{1,-1}){
   AdaptivePollenSpeed speed=new AdaptivePollenSpeed();
   RobotHardware hw=new RobotHardware();
   TurretController turret=CheckAdaptiveTurret.init(hw,sign*14.568654515014297);
   long base=System.currentTimeMillis()+2000;
   long first=0,second=0,boost=0;
   for(String line:Files.readAllLines(Paths.get(args[0]))) {
    String[] f=line.split(",",-1);
    if(!f[0].equals("1")||!f[2].equals("AIM")) continue;
    long ms=Long.parseLong(f[1]);
    double rpm=Double.parseDouble(f[9]),goal=Double.parseDouble(f[10]);
    double command=speed.update(ms,rpm,goal,true);
    if(command>goal && boost==0) boost=ms;
    assert command<=goal*1.02 && command<=goal+60;
    hw.ticks=(int)Math.round(-sign*Double.parseDouble(f[20])*8192/360);
    turret.setTurretDeg(sign*14.568654515014297);
    if(turret.correctAdaptivePollenDrift(base+ms,HiveGuard.atSpeed(rpm,goal,.95))){
      if(first==0) first=ms;
      else if(second==0) second=ms;
      else throw new AssertionError("extra trim");
    }
   }
   System.out.println("Replay 1798072023882, sign="+sign+" first request increase "+boost+" ms, trims "+first+" / "+second+" ms");
   assert boost>2600 && boost<5000 && first>3000 && first<5000 && second-first>=1050 && second<6500;
   // After both nudges the original 2 degree limit applies.
   hw.ticks=-sign*377;
   assert turret.practiceAimReady();
   hw.ticks=-sign*378;
   assert !turret.practiceAimReady();
   hw.ticks=-sign*354;
   assert turret.practiceAimReady();
   RobotHardware edge=new RobotHardware();
   TurretController check=CheckAdaptiveTurret.init(edge,sign*14.568654515014297);
   edge.ticks=-sign*377;
   assert check.isSettled(base+15000) && !check.practiceAimReady();
   edge.ticks=-sign*378;
   assert !check.isSettled(base+15000) && !check.practiceAimReady();
  }
 }
}
