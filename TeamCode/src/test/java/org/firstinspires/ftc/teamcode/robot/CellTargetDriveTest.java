package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

/** Checks target travel bounds and stop behavior without running motors. */
public final class CellTargetDriveTest {
    public static void main(String[] args) {
        CellTargetDrive drive=new CellTargetDrive();
        Pose station2=new Pose(60,24,Math.PI/2);
        Pose station3=new Pose(72,24,Math.PI/2);
        assert drive.start(station2,station3,1000);
        DrivePowers command=drive.update(station2,1020);
        assert command.strafe()<0;
        assert Math.abs(command.forward())+Math.abs(command.strafe())
                +Math.abs(command.turn())<=CellTargetDrive.MAX_POWER+1e-9;
        DrivePowers boost=drive.update(station2,1800);
        assert Math.abs(boost.strafe())>Math.abs(command.strafe());
        assert Math.abs(boost.forward())+Math.abs(boost.strafe())
                +Math.abs(boost.turn())<=CellTargetDrive.MAX_POWER+1e-9;
        assert drive.active();
        assert drive.update(new Pose(71.7,24,Math.PI/2),2000).strafe()==0;
        assert !drive.active();
        assert drive.takeArrival()!=null;
        assert drive.takeArrival()==null;

        assert drive.start(station2,station3,3000);
        drive.update(station2,4900);
        assert !drive.active() && drive.status().contains("stalled");
        assert !drive.start(station2,new Pose(120,24,Math.PI/2),5000);
        assert drive.status().contains("over 48");

        assert drive.start(station2,new Pose(60,24,Math.PI*3/4),6000);
        DrivePowers turn=drive.update(station2,6010);
        assert turn.turn()>0 && turn.forward()==0 && turn.strafe()==0;
        drive.cancel("brake");
        assert !drive.active() && drive.update(station2,6020).turn()==0;
    }
}
