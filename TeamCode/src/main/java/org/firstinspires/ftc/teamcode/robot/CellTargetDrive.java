package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import java.util.Locale;

/** Slow, bounded pose travel for a selected Cell Shot CSV row. */
final class CellTargetDrive {
    /**
     * Power ceiling and the floor it starts from. Not final: 0.50 with a 0.16 floor is right for
     * creeping onto a CSV row, but ShotTunerRed hops between stations and 0.16 sits under the
     * robot's breakaway friction on carpet - it tried to move and could not. Raised there and
     * restored on stop, so Cell Shot Practice keeps the gentle values it was tuned with.
     */
    static double MAX_POWER=0.50;
    static double BASE_POWER=0.16;
    /** Full-authority kick at the start of a move, to break static friction before settling. */
    static double KICK_POWER=0.16;
    static long KICK_MS=0;
    private static final double ARRIVAL_IN=0.5, ARRIVAL_DEG=2.0, MAX_TRAVEL_IN=48;
    private Pose target,arrival;
    private long deadline,lastProgressMs,moveStart;
    private double bestError;
    private String status="Manual";

    boolean active() { return target!=null; }
    String status() { return status; }
    Pose takeArrival() {
        Pose pose=arrival;
        arrival=null;
        return pose;
    }
    void cancel(String reason) {
        target=null;
        arrival=null;
        status=reason;
    }
    boolean start(Pose from,Pose to,long now) {
        if (from==null || to==null || !valid(from) || !valid(to)
                || to.x()<12 || to.x()>132 || to.y()<12 || to.y()>132) {
            cancel("CSV drive blocked: invalid pose");
            return false;
        }
        double distance=distance(from,to);
        if (distance>MAX_TRAVEL_IN) {
            cancel("CSV drive blocked: target over 48 in away");
            return false;
        }
        target=to;
        arrival=null;
        bestError=distance+0.05*headingError(from,to);
        lastProgressMs=moveStart=now;
        deadline=now+(long)Math.min(18000,Math.max(5000,
                350*distance+40*headingError(from,to)));
        status=String.format(Locale.US,"Driving to %.0f,%.0f @ %.0f | B brakes",
                to.x(),to.y(),Math.toDegrees(to.heading()));
        return true;
    }
    DrivePowers update(Pose here,long now) {
        if (target==null) return DrivePowers.zero();
        if (!valid(here)) {
            cancel("CSV drive stopped: invalid pose");
            return DrivePowers.zero();
        }
        double gap=distance(here,target),angle=headingError(here,target);
        if (gap<=ARRIVAL_IN && angle<=ARRIVAL_DEG) {
            arrival=target;
            target=null;
            status="At CSV pose; verify Pose to CSV, then G2 LS";
            return DrivePowers.zero();
        }
        double error=gap+0.05*angle;
        if (error<bestError-0.25) {
            bestError=error;
            lastProgressMs=now;
        }
        if (now>=deadline || now-lastProgressMs>1800) {
            cancel(now>=deadline?"CSV drive timeout; use G1 to finish":
                    "CSV drive stalled; inspect path and use G1");
            return DrivePowers.zero();
        }
        double dx=target.x()-here.x(),dy=target.y()-here.y();
        double cos=Math.cos(here.heading()),sin=Math.sin(here.heading());
        double forward=dx*cos+dy*sin;
        double strafe=-dx*sin+dy*cos;
        // A short boost overcomes static friction if Pinpoint sees no progress.
        // Break away first, then settle. Waiting 650 ms for the stall detector before adding any
        // extra means the first half second of every move is spent below the friction the robot has
        // to overcome - it sits still, which looks exactly like a drive that does not work. KICK_MS
        // of full authority up front costs nothing on a short hop and fixes that.
        boolean kicking=now-moveStart<KICK_MS;
        double power=gap<=ARRIVAL_IN?0:Math.min(MAX_POWER,
                kicking?Math.max(KICK_POWER,BASE_POWER)
                      :BASE_POWER+0.03*gap+(now-lastProgressMs>400?BASE_POWER:0));
        double scale=power/Math.max(1e-9,Math.abs(forward)+Math.abs(strafe));
        forward*=scale;
        strafe*=scale;
        double signedAngle=ShotPlanner.wrap180(Math.toDegrees(target.heading()-here.heading()));
        // A heavy robot will not rotate on 0.12 either. Scale the cap and the gain with the ceiling
        // so a pure heading correction gets the same authority a translation does.
        double turnCap=Math.max(0.12,0.6*MAX_POWER);
        double turn=Math.max(-turnCap,Math.min(turnCap,0.02*signedAngle*Math.max(1,MAX_POWER)));
        if (Math.abs(signedAngle)<=1) turn=0;
        if (angle>30 && gap>4) forward=strafe=0; // turn before a large-heading traverse
        double peak=Math.abs(forward)+Math.abs(strafe)+Math.abs(turn);
        if (peak>MAX_POWER) {
            double cap=MAX_POWER/peak;
            forward*=cap;strafe*=cap;turn*=cap;
        }
        status=String.format(Locale.US,"CSV drive %.1f in, %.1f deg left | B brakes",
                gap,angle);
        return new DrivePowers(forward,strafe,turn);
    }
    private static boolean valid(Pose p) {
        return Double.isFinite(p.x()) && Double.isFinite(p.y())
                && Double.isFinite(p.heading());
    }
    private static double distance(Pose a,Pose b) {
        return Math.hypot(a.x()-b.x(),a.y()-b.y());
    }
    private static double headingError(Pose a,Pose b) {
        return Math.abs(ShotPlanner.wrap180(Math.toDegrees(b.heading()-a.heading())));
    }
}
