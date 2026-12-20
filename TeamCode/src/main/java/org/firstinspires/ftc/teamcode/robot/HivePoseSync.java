package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import java.util.List;
import java.util.Locale;

/** One D-pad right press requests one correction. Never drives or moves the turret. */
public final class HivePoseSync {
    private final HiveTagFix.Window frames=new HiveTagFix.Window();
    private long start;
    private boolean held,waiting;
    private double x0,y0,h0,t0;
    private String status="G1 right: stopped hive XY fix";
    public String status(){return status;}
    boolean waiting(){return waiting;}
    private ShooterAdapter.Target lastFace;
    ShooterAdapter.Target lastFace(){return lastFace;}
    void cancel(){if(waiting) finish("Position correction cancelled");}
    private boolean finish(String message){
        waiting=false;
        status=message;
        android.util.Log.i("HivePoseSync",message);
        return false;
    }

    public boolean update(boolean button,boolean idle,boolean initial,Follower odo,
                          RobotHardware robot,TurretController turret,ShooterAdapter solver){
        boolean pressed=button && !held;
        held=button;
        if(!pressed && !waiting) return false;
        if(!idle || odo==null || !turret.isHomed() || !turret.isSettled())
            return finish("Stop drive, mechanisms and turret first");
        if(!"READY".equals(robot.pinpoint.getDeviceStatus().toString())) return finish("Pinpoint not ready");
        if(robot.limeLight==null || !robot.limeLight.isConnected()) return finish("Limelight offline");
        Pose p=odo.pose();
        double h=Math.toDegrees(p.heading());
        double t=TurretController.ENCODER_COUPLED ? turret.getMeasuredDeg() : turret.getCommandedDeg();
        if(!Double.isFinite(t) || !Double.isFinite(h) || !Double.isFinite(p.x()) || !Double.isFinite(p.y()))
            return finish("Check heading and turret zero");
        long now=System.nanoTime()/1000000L;
        if(pressed){
            lastFace=null;
            frames.reset();
            waiting=true;start=now;x0=p.x();y0=p.y();h0=h;t0=t;
            status="Hold still for hive tags";
        }
        if(now-start>1800) return finish("No fix: "+status);
        if(Math.hypot(p.x()-x0,p.y()-y0)>.4 || Math.abs(ShooterAdapter.wrap180(h-h0))>1 || Math.abs(t-t0)>1)
            return finish("Moved during fix. Retry stopped");
        if(now-start<200) return false;
        LLResult r=robot.limeLight.getLatestResult();
        if(r==null || !r.isValid() || r.getPipelineIndex()!=VisionController.HIVE_PIPELINE
                || r.getStaleness()<0 || r.getStaleness()>150){
            frames.reset();status="No fresh hive frame on pipeline "+VisionController.HIVE_PIPELINE;return false;
        }
        HiveTagFix.Frame frame=new HiveTagFix.Frame(initial?90:h,t);
        List<LLResultTypes.FiducialResult> tags=r.getFiducialResults();
        StringBuilder ids=new StringBuilder();
        if(tags!=null) for(LLResultTypes.FiducialResult tag:tags){
            ids.append(tag.getFiducialId()).append(' ');
            frame.add(tag.getFiducialId(),tag.getTargetXDegreesNoCrosshair(),tag.getTargetYDegreesNoCrosshair());
        }
        HiveTagFix fix=frame.solve(solver.getAlliance(),initial);
        if(!Double.isFinite(r.getTimestamp()) || !frames.sample(fix,Math.round(r.getTimestamp()*1000))){
            status=fix==null?"Need symmetric hive pair, saw "+ids:"Stable frames "+frames.count+"/3";
            return false;
        }
        double delta=Math.hypot(frames.x-p.x(),frames.y-p.y());
        if(!initial && delta>12) return finish(String.format(Locale.US,"Rejected %.1f in jump. Check anchor",delta));
        double heading=initial?90:h;
        lastFace=solver.targetForTagId(fix.first);
        odo.setPose(new Pose(frames.x,frames.y,Math.toRadians(heading)));
        finish(String.format(Locale.US,"Tags %d/%d XY %.2f %.2f @ %.1f",fix.first,fix.last,frames.x,frames.y,heading));
        return true;
    }
}

