package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
public class CheckAdaptiveNectar {
 public static void main(String[] args)throws Exception{
  for(int sign:new int[]{1,-1}){
   RobotHardware hw=new RobotHardware();
   TurretController.ZERO_SETTLE_MS=0;
   TurretController t=new TurretController(hw);t.zeroForRedMap();t.update();
   t.setTunedHive(true,true);double cmd=sign*20.003225834992307;t.setTurretDeg(cmd);
   double original=hw.pos;long base=System.currentTimeMillis()+1000;int count=0;
   for(String row:Files.readAllLines(Paths.get(args[0]))){String[] f=row.split(",",-1);
    if(!f[0].equals("1")||!f[2].equals("AIM"))continue;
    hw.ticks=(int)Math.round(-sign*Double.parseDouble(f[20])*8192/360);
    if(t.correctAdaptiveNectarDrift(base+Long.parseLong(f[1]),true)){
     count++;assert t.getCommandedDeg()==cmd;
     assert Math.abs((original-hw.pos)*840-sign*2.5)<1e-6;
     assert !t.isSettled(base+Long.parseLong(f[1]));
     System.out.println("Nectar correction sign="+sign+" at ms="+f[1]);break;
    }
   }
   assert count==1;
   long now=base+20000;
   // An eligible stable error can request one bounded follow-up.
   assert !t.correctAdaptiveNectarDrift(now,true);
   assert t.correctAdaptiveNectarDrift(now+310,true);
   assert Math.abs((original-hw.pos)*840-sign*3.5)<1e-6;
   assert !t.correctAdaptiveNectarDrift(now+1500,true);
   assert !t.correctAdaptiveNectarDrift(now+1900,true);
   assert !t.isSettled(now+1900);
   // Synthetic response inside tolerance is allowed after settling.
   hw.ticks=(int)Math.round(-sign*21.0*8192/360);
   assert t.isSettled(now+2000);
   t.setTunedHive(false,false);t.setTunedHive(true,true);t.setTurretDeg(cmd);
   hw.ticks=(int)Math.round(-sign*26*8192/360);
   assert !t.correctAdaptiveNectarDrift(now+2500,true);
   assert !t.correctAdaptiveNectarDrift(now+2900,true);
   assert !t.correctAdaptiveNectarDrift(now+3300,false);
  }
  if(args.length>1) for(int sign:new int[]{1,-1}) {
   RobotHardware hw=new RobotHardware(); TurretController.ZERO_SETTLE_MS=0;
   TurretController t=new TurretController(hw);t.zeroForRedMap();t.update();t.setTunedHive(true,true);
   double cmd=sign*20.09142740696916;t.setTurretDeg(cmd);double original=hw.pos;
   long base=System.currentTimeMillis()+1000,last=-1;int count=0;
   for(String row:Files.readAllLines(Paths.get(args[1]))) {
    String[] f=row.split(",",-1);if(!f[0].equals("1")||!f[2].equals("AIM"))continue;
    long now=base+Long.parseLong(f[1]);
    hw.ticks=(int)Math.round(-sign*Double.parseDouble(f[20])*8192/360);
    if(t.correctAdaptiveNectarDrift(now,true)) {
     count++;double trim=sign*(original-hw.pos)*840;
     assert Math.abs(trim-(count==1?2.5:count==2?3.5:4.5))<1e-6;
     if(count==3) { assert now-last>=1500;assert Math.abs(t.getSlipDeg())<=3.402714; }
     assert t.getCommandedDeg()==cmd && !t.isSettled(now);
     System.out.println("slow Nectar sign="+sign+" step="+count+" ms="+f[1]+" trim="+trim);
     last=now;
    }
   }
   assert count==3;
   assert !t.correctAdaptiveNectarDrift(base+14000,true);
  }
  System.out.println("Nectar recorded-error replay, bounds, settling and stuck-encoder checks passed");
 }
}
