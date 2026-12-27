package org.firstinspires.ftc.teamcode.robot;
import com.pedropathing.math.Pose;
import com.pedropathing.drivetrain.DrivePowers;
import java.util.*;
import static org.firstinspires.ftc.teamcode.robot.BallDetector.BallType.*;

public class CheckSeek {
    static BallDetector.Detection d(BallDetector.BallType t, double x, double y, long ms) {
        return new BallDetector.Detection(t, x, y, 25, 180, 1000, ms);
    }
    static void near(double a, double b) { assert Math.abs(a-b) < 1e-6 : a+" vs "+b; }
    public static void main(String[] args) {
        for (int deg=0; deg<360; deg+=15) {
            double h=Math.toRadians(deg), c=Math.cos(h), s=Math.sin(h);
            Pose here = new Pose(72,72,h);
            double x=72-30*c-3*s, y=72-30*s+3*c;
            Pose to=BallSeek.approach(here,x,y);
            near(to.x()-10.181*c,x); near(to.y()-10.181*s,y);
            near(Math.cos(to.heading()),c);
            DrivePowers p=BallSeek.command(here,to,1);
            assert p.forward()<0 && p.strafe()>0 && p.turn()==0;
            near(Math.abs(p.forward()) + Math.abs(p.strafe()), .55);
            DrivePowers slow=BallSeek.command(here,new Pose(72-3*c,72-3*s,h),1);
            assert slow.forward()<0 && Math.abs(slow.forward())<.25;
        }
        BallSeek seek=new BallSeek();
        Pose here=new Pose(72,72,0);
        assert seek.target(here,Arrays.asList(d(NECTAR_BLUE,42,72,1000)),2,true,1000)==null;
        assert seek.target(here,Arrays.asList(d(NECTAR_BLUE,42,72,1060)),2,true,1060)==null;
        assert seek.target(here,Arrays.asList(d(NECTAR_RED,42,72,1060)),2,true,1060)==null;
        assert seek.target(here,Arrays.asList(d(NECTAR_RED,42,72,1060)),2,true,1080)==null;
        Pose to=seek.target(here,Arrays.asList(d(NECTAR_RED,42,72,1110)),2,true,1110);
        near(to.x(),52.181);
        assert seek.target(here,Collections.emptyList(),2,false,1120)==null;
        assert seek.target(here,Arrays.asList(d(POLLEN,42,72,1200)),3,false,1200)==null;
        to=seek.target(here,Arrays.asList(d(POLLEN,44,72,1240)),3,false,1240);
        near(to.x(),52.881);
        to=seek.target(here,Arrays.asList(d(POLLEN,56,72,1280)),3,false,1280);
        near(to.x(),52.881);
        assert seek.target(here,Collections.emptyList(),3,false,1550)==null;
        assert seek.target(here,Arrays.asList(d(NECTAR_BLUE,54,72,2000)),3,true,2000)==null;
        assert seek.target(here,Arrays.asList(d(NECTAR_BLUE,54,72,2050)),3,true,2050)!=null;
        assert seek.target(here,Collections.emptyList(),3,true,2801)==null;
        assert seek.target(here,Arrays.asList(d(POLLEN,54,72,2000)),3,true,3000)==null;
        assert seek.target(here,Arrays.asList(d(POLLEN,54,72,3001)),3,true,3001)==null;
        assert seek.target(here,Arrays.asList(d(POLLEN,54,72,3041)),3,true,3041)!=null;
        assert seek.target(new Pose(64,72,0),Collections.emptyList(),3,true,3080)==null;
        System.out.println("Rear pickup at 24 headings, speed, alliance, lane capacity, lock, timeout and arrival passed");
    }
}
