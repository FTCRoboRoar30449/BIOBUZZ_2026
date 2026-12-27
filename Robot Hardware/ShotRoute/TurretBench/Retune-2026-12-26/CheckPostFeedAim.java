package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;import java.util.*;
public final class CheckPostFeedAim {
 static void recorded(String file)throws Exception {
  RobotHardware h=new RobotHardware();TurretController.ZERO_SETTLE_MS=0;
  TurretController t=new TurretController(h);t.zeroForPreparedPractice();t.update();t.setTunedHive(true,true);
  List<String> lines=Files.readAllLines(Paths.get(file));String[] hd=lines.get(0).split(",");Map<String,Integer> ix=new HashMap<>();for(int i=0;i<hd.length;i++)ix.put(hd[i],i);
  long base=System.currentTimeMillis()+10000;boolean anchor=false,corrected=false;int feeds=0;
  for(String row:lines.subList(1,lines.size())) {
   String[] f=row.split(",",-1);if(!f[ix.get("attempt")].equals("1"))continue;
   long ms=Long.parseLong(f[ix.get("ms")]),now=base+ms;double goal=Double.parseDouble(f[ix.get("turret_cmd_deg")]);
   boolean feeding=Integer.parseInt(f[ix.get("feed_mask")])!=0;
   h.ticks=-(int)Math.round(Double.parseDouble(f[ix.get("turret_encoder_deg")])*8192/360);
   t.setPreparedPracticeDeg(goal,HiveGuard.preparedMotionAllowed(feeding,true,now,0),now);t.update(now);
   if(feeding){anchor=true;feeds++;t.markPreparedFeed(now);}
   boolean eligible=HiveGuard.aimCorrectionAllowed(feeding,false,false)&&Double.parseDouble(f[ix.get("n_rpm")])>0;
   if(t.correctAdaptiveNectarDrift(now,eligible)) {
    assert anchor && !feeding && feeds>0 && ms>=9300 && ms<12000;
    assert !t.isSettled(now) && t.isWaitingPreparedMotion();
    assert Math.abs(t.getCommandedDeg()-goal)<1e-6;
    assert !(!anchor && eligible):"old guard would allow this";
    corrected=true;System.out.println("Recorded third-N refusal now requests correction at "+ms+"ms with unchanged aim/tolerance; old historical-feed guard rejects it");break;
   }
  }
  assert corrected;
 }
 static void recovery() {
  int cases=0;
  for(boolean nectar:new boolean[]{false,true})for(double goal:new double[]{-85,-45,0,20,45,85})for(int sign:new int[]{-1,1}) {
   CheckPreparedTurret.Fixture f=new CheckPreparedTurret.Fixture(nectar);f.settle(goal);f.t.markPreparedFeed(f.now);
   f.tick(goal+sign*2.8,1200);assert !f.t.isSettled(f.now);
   assert !f.correct(nectar);f.tick(goal+sign*2.8,320);assert f.correct(nectar);
   long bedsReady=f.now+150;double held=f.hw.pos;
   f.command(goal,HiveGuard.preparedMotionAllowed(false,true,f.now,bedsReady));assert f.hw.pos==held && !f.t.isSettled(f.now);
   f.tick(goal+sign*2.8,160);f.command(goal,HiveGuard.preparedMotionAllowed(false,true,f.now,bedsReady));
   assert !f.t.isWaitingPreparedMotion() && Math.abs(CheckPreparedTurret.pulse(f.hw))<=105;
   f.tick(goal-10-sign*2.5,1200);f.tick(goal+sign*.5,1000);
   assert f.t.isSettled(f.now):"reacquisition "+goal;
   assert Math.abs(f.t.getCommandedDeg()-goal)<1e-6;
   f.t.markPreparedFeed(f.now);assert f.t.isSettled(f.now);cases++;
  }
  assert cases==24;System.out.println("24 Pollen/Nectar post-feed correction and fresh-reacquisition cases PASS; simulated encoder response only");
 }
 public static void main(String[] args)throws Exception{recorded(args[0]);recovery();}
}
