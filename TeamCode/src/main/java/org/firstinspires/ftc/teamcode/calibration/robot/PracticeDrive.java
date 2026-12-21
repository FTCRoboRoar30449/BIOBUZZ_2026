package org.firstinspires.ftc.teamcode.calibration.robot;

import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter.Alliance;
import org.firstinspires.ftc.teamcode.calibration.field.ShooterRed;
import org.firstinspires.ftc.teamcode.calibration.field.ShooterBlue;

/** Driver interlocks kept separate from the hardware so the transitions can be replayed. */
final class PracticeDrive {
    private boolean locked = true;
    double forward, strafe, turn;
    boolean sticks, cancelled;
    static final int MARKS = 12;

    static double markX(Alliance side, int i) {
        if (i<6) return BoxCalibration.x(side,i);
        // Pollen axis centered under the audience goal at heading 90.
        return (side==Alliance.RED ? ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE)
                : ShooterBlue.goalX(ShooterBlue.Target.AUDIENCE_SIDE)) - ShooterRed.AXIS_LAT;
    }
    static double markY(int i) {
        return i<6 ? BoxCalibration.y(i) : ShooterRed.goalY(ShooterRed.Target.AUDIENCE_SIDE) - (22+4.5*(i-6));
    }

    static int recordIndex(int mark, Alliance side, double x, double y) {
        return Math.hypot(x-markX(side,mark),y-markY(mark))<=6 ? mark : -1;
    }

    void update(double ly, double lx, double rx, double heading, Alliance alliance,
                boolean precision, boolean localized, boolean stop, boolean shooting, boolean pending) {
        forward=strafe=turn=0;
        sticks=Math.hypot(ly,lx)>.10 || Math.abs(rx)>.10;
        cancelled=shooting && (stop || sticks || !localized);
        if (stop || !localized || shooting || pending) {
            locked=true;
            return;
        }
        if (!sticks) locked=false;
        if (locked || !sticks) return;
        double yaw=Math.toRadians(heading-(alliance==Alliance.BLUE?180:0));
        double speed=precision?.25:.60;
        double scale=speed/Math.max(1,Math.hypot(ly,lx));
        if(Math.hypot(ly,lx)>.10) {
            forward=(ly*Math.cos(yaw)+lx*Math.sin(yaw))*scale;
            strafe=(-ly*Math.sin(yaw)+lx*Math.cos(yaw))*scale;
        }
        if(Math.abs(rx)>.10) turn=rx*speed;
    }

    boolean stopped() { return !sticks && !locked; }
}
