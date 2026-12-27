package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
import java.io.*;
import java.util.*;
/** Planning-only shared-aim scan using the same frozen practice settings. */
public final class ScanPracticeDual {
 public static void main(String[] args)throws Exception {
  AdaptiveShotModel model=AdaptiveShotModel.fromJson(Files.readString(Paths.get(args[0])));
  try(PrintWriter out=new PrintWriter(args[1])) {
   out.println("x,y,heading,mode,shared_turret,p_turret,n_turret,p_rpm,n_rpm,gap_deg,volts,revision");
   for(int y=19;y<=29;y+=2)for(int x=42;x<=84;x+=2) {
    ShotPlanner planner=ShotPlanner.forPractice();
    PracticeVolley v=new PracticeVolley(1,0,x,y,90,12.4,1,1);
    ShotFeedback feedback=new ShotFeedback(v,planner,model);
    planner.freezePractice(feedback.target,feedback.delay);
    ShotPlanner.FirePlan p=planner.planForLoad(ShotPlanner.Target.AUDIENCE_SIDE,x,y,90,1,1);
    if(!p.valid)continue;
    out.printf(Locale.US,"%d,%d,90,%s,%.6f,%.6f,%.6f,%.2f,%.2f,%.6f,12.4,%d%n",x,y,p.mode,p.sharedTurretDeg,p.pollen.turretDeg,p.nectar.turretDeg,p.pollen.rpm,p.nectar.rpm,Math.abs(ShotPlanner.wrap180(p.nectar.turretDeg-p.pollen.turretDeg)),model.revision);
    if(x==42&&y==19)System.out.printf(Locale.US,"Station9 candidate: %s shared=%.3f P=%.3f N=%.3f RPM=%.1f/%.1f revision=%d%n",p.mode,p.sharedTurretDeg,p.pollen.turretDeg,p.nectar.turretDeg,p.pollen.rpm,p.nectar.rpm,model.revision);
   }
  }
 }
}
