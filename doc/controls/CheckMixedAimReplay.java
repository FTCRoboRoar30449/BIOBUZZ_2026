package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
import java.util.*;
/** Recorded mixed-volley AIM replay. It proves a correction is requested,
 * not that a physical servo will respond or a ball will score. */
public final class CheckMixedAimReplay {
 public static void main(String[] args)throws Exception {
  RobotHardware h=new RobotHardware();TurretController.ZERO_SETTLE_MS=0;
  TurretController t=new TurretController(h);t.zeroForPreparedPractice();t.update();t.setTunedHive(true,false);
  List<String> lines=Files.readAllLines(Paths.get(args[0]));String[] headers=lines.get(0).split(",");
  Map<String,Integer> index=new HashMap<>();for(int i=0;i<headers.length;i++)index.put(headers[i],i);
  long base=System.currentTimeMillis()+10000;boolean corrected=false;
  for(String line:lines.subList(1,lines.size())) {
   String[] f=line.split(",",-1);if(!f[index.get("attempt")].equals("1")||!f[index.get("phase")].equals("AIM"))continue;
   double pTarget=Double.parseDouble(f[index.get("p_target_rpm")]),nTarget=Double.parseDouble(f[index.get("n_target_rpm")]);
   if(pTarget<=0)continue;
   long ms=Long.parseLong(f[index.get("ms")]),now=base+ms;
   double goal=Double.parseDouble(f[index.get("turret_cmd_deg")]);
   h.ticks=-(int)Math.round(Double.parseDouble(f[index.get("turret_encoder_deg")])*8192/360);
   t.setPreparedPracticeDeg(goal,true,now);t.update(now);
   ShotPlanner.Ball lane=HiveGuard.singleAimLane(pTarget>0,nTarget>0,
       Integer.parseInt(f[index.get("p_inventory")]),Integer.parseInt(f[index.get("n_inventory")]));
   boolean eligible=lane==ShotPlanner.Ball.POLLEN && Double.parseDouble(f[index.get("p_rpm")])>0;
   if(t.correctAdaptivePollenDrift(now,eligible)) {
    assert !t.isSettled(now) && t.isWaitingPreparedMotion();
    assert Math.abs(t.getCommandedDeg()-goal)<1e-6;
    assert ms<12000;corrected=true;
    System.out.println("Mixed P2/N2 recorded failure requests bounded Pollen correction at "+ms+"ms; feed remains blocked pending response.");break;
   }
  }
  assert corrected : "mixed-lane recovery never requested";
 }
}
