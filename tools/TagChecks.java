package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.Alliance;

public class TagChecks {
    static void project(HiveTagFix.Frame frame,int id,double tx,double ty,double x,double y,double h,double turret) {
        double heading=Math.toRadians(h),yaw=Math.toRadians(h+turret);
        double dx=tx-x+RobotHardware.LIMELIGHT_BACK_IN*Math.cos(heading);
        double dy=ty-y+RobotHardware.LIMELIGHT_BACK_IN*Math.sin(heading);
        double forward=dx*Math.cos(yaw)+dy*Math.sin(yaw),right=dx*Math.sin(yaw)-dy*Math.cos(yaw);
        double up=49.662-RobotHardware.LIMELIGHT_HEIGHT_IN;
        double pitch=Math.toRadians(RobotHardware.LIMELIGHT_PITCH_DEG);
        double depth=forward*Math.cos(pitch)+up*Math.sin(pitch);
        frame.add(id,Math.toDegrees(Math.atan2(right,depth)),
                Math.toDegrees(Math.atan2(up*Math.cos(pitch)-forward*Math.sin(pitch),depth)));
    }
    public static void main(String[] args){
        for(Alliance side:Alliance.values())for(boolean aud:new boolean[]{true,false}){
            double tx=side==Alliance.RED?59.25:84.75,ty=aud?59.11:84.89;
            int first=side==Alliance.RED?(aud?34:30):(aud?38:42);
            int sign=aud?1:-1;
            for(double turret:new double[]{0,12,-14}){
                double x=tx-sign*4,y=ty-sign*30,h=sign*90-turret;
                HiveTagFix.Frame f=new HiveTagFix.Frame(h,turret);
                project(f,first+1,tx-2,ty,x,y,h,turret);
                assert f.solve(side,false)==null;
                project(f,first+2,tx+2,ty,x,y,h,turret);
                HiveTagFix fix=f.solve(side,false);
                assert fix!=null && Math.hypot(fix.x-x,fix.y-y)<1e-6;
                assert (f.solve(side,true)!=null)==aud;
                assert f.solve(side==Alliance.RED?Alliance.BLUE:Alliance.RED,false)==null;
                HiveTagFix.Window w=new HiveTagFix.Window();
                assert !w.sample(fix,10) && !w.sample(fix,10) && !w.sample(fix,11);
                assert w.sample(fix,12);
                assert !w.sample(null,13) && !w.sample(fix,14);
                HiveTagFix.Frame other=new HiveTagFix.Frame(h,turret);
                project(other,first,tx-5,ty,x+3,y,h,turret);
                project(other,first+3,tx+5,ty,x+3,y,h,turret);
                assert !w.sample(other.solve(side,false),15) && w.count==1;
            }
        }
        System.out.println("PASS 12 hive camera poses, wrong alliance, incomplete pairs, unstable and duplicate samples");
    }
}
