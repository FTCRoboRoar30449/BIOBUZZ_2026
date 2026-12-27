package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
import java.util.*;
/** Replay recorded loaded Nectar feedback; no physical motion is simulated. */
public final class CheckNectarGateReplay {
 public static void main(String[] args)throws Exception {
  RobotHardware h=new RobotHardware();TurretController.ZERO_SETTLE_MS=0;
  TurretController t=new TurretController(h);t.zeroForPreparedPractice();t.update();t.setTunedHive(true,true);
  List<String> lines=Files.readAllLines(Paths.get(args[0]));String[] header=lines.get(0).split(",");
  Map<String,Integer> ix=new HashMap<>();for(int i=0;i<header.length;i++)ix.put(header[i],i);
  long base=System.currentTimeMillis()+10000;int corrections=0;boolean ready=false;
  for(String row:lines.subList(1,lines.size())) {
   String[] f=row.split(",",-1);if(!f[ix.get("attempt")].equals("1")||!f[ix.get("phase")].equals("AIM"))continue;
   double target=Double.parseDouble(f[ix.get("n_target_rpm")]);if(target<=0)continue;
   long ms=Long.parseLong(f[ix.get("ms")]),now=base+ms;
   double goal=Double.parseDouble(f[ix.get("turret_cmd_deg")]);
   h.ticks=-(int)Math.round(Double.parseDouble(f[ix.get("turret_encoder_deg")])*8192/360);
   t.setPreparedPracticeDeg(goal,true,now);t.update(now);
   double rpm=Double.parseDouble(f[ix.get("n_rpm")]);
   if(t.isSettled(now)&&HiveGuard.nearTrialSpeed(rpm,target)&&rpm<=target*1.02) {
    ready=true;System.out.println("Recorded Nectar trace: ready at "+ms+"ms after "+corrections+" bounded correction(s), actual error="+t.getSlipDeg());break;
   }
   if(t.correctAdaptiveNectarDrift(now,rpm>0))corrections++;
  }
  assert ready : "recorded loaded Nectar trace never reaches feed gate";
  assert corrections<=1 : "unnecessary corrective cycling";
 }
}
