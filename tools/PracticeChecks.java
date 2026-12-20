package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.nio.file.Files;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.*;

/** Run with simulate_hive.py, assertions enabled. */
public class PracticeChecks {
    static void off(PracticeDrive d) {
        assert d.forward==0 && d.strafe==0 && d.turn==0;
    }

    public static void main(String[] args) throws Exception {
        PracticeDrive d=new PracticeDrive();
        for(Alliance side:Alliance.values()){
            ShooterAdapter aim=new ShooterAdapter(side);
            for(Ball lane:Ball.values()){
                Target face=Target.AUDIENCE_SIDE;
                Shot far=aim.solve(lane,face,0,144,90);
                assert !far.valid;
                Shot preview=aim.previewAngles(lane,face,0,144,90,true,far,0,0);
                assert !preview.valid && preview.rpm==0 && Double.isFinite(preview.turretDeg);
                assert preview.hoodDeg>=55 && preview.hoodDeg<=80;
                Shot manual=aim.previewAngles(lane,face,0,0,0,false,far,2,0);
                assert !manual.valid && manual.hoodDeg==67 && Double.isNaN(manual.turretDeg);
                Shot loaded=new Shot(true,-5,71,3033,36,90,100);
                Shot normal=aim.previewAngles(lane,face,64,18,82,true,loaded,0,0);
                assert normal.hoodDeg==71 && normal.turretDeg==-5 && !normal.valid && normal.rpm==0;
                System.out.println("PASS preview "+side+" "+lane+" manual, out of range, tuned");
            }
            d.update(1,0,0,0,side,false,false,false,false,false);
            off(d);
            d.update(1,0,0,0,side,false,true,false,false,false);
            off(d);
            d.update(0,0,0,0,side,false,true,false,false,false);
            assert d.stopped();
            d.update(1,0,0,90,side,false,true,false,false,false);
            assert Math.abs(d.forward)<.0001;
            assert Math.abs(d.strafe-(side==Alliance.RED?-.60:.60))<.0001;
            d.update(1,1,1,34,side,true,true,false,false,false);
            assert Math.hypot(d.forward,d.strafe)<=.25001 && d.turn==.25;
            d.update(0,0,0,90,side,false,true,false,true,false);
            off(d);assert !d.cancelled;
            d.update(0,0,.2,90,side,false,true,false,true,false);
            off(d);assert d.cancelled;
            d.update(0,0,.2,90,side,false,true,false,false,false);
            off(d);
            d.update(0,0,0,90,side,false,true,false,false,false);
            d.update(1,0,0,90,side,false,true,false,false,true);
            off(d);
            d.update(0,0,0,90,side,false,true,true,true,false);
            off(d);assert d.cancelled;
            d.update(0,0,0,90,side,false,false,false,true,false);
            off(d);assert d.cancelled;
        }
        File path=Files.createTempFile("drive-trials",".csv").toFile();
        try{
            BoxCalibration data=new BoxCalibration();
            for(Alliance side:Alliance.values()){
                ShooterAdapter solver=new ShooterAdapter(side);
                assert solver.allianceNectarColorId()==(side==Alliance.RED?2:3);
                for(Ball lane:Ball.values()){
                    for(int i=0;i<PracticeDrive.MARKS;i++){
                        double x=PracticeDrive.markX(side,i), y=PracticeDrive.markY(i);
                        assert PracticeDrive.recordIndex(i,side,x+7,y)==-1;
                        Shot raw=solver.solve(lane,Target.AUDIENCE_SIDE,x,y,90);
                        assert raw.valid && Math.abs(raw.turretDeg)<105:side+" "+lane+" "+i;
                        Shot cmd=BoxCalibration.adjust(lane,raw,50,-1,1);
                        data.save(path,BoxCalibration.row(side,lane,i,"MISS",x,y,90,raw,cmd,3000,0));
                        assert !data.saved(side,lane,i);
                        data.save(path,BoxCalibration.row(side,lane,i,"HIT",x,y,90,raw,cmd,3000,0));
                        assert data.saved(side,lane,i);
                    }
                    assert data.count(side,lane)==6;
                }
            }
            BoxCalibration reload=new BoxCalibration();reload.load(path);
            for(Alliance side:Alliance.values())for(Ball lane:Ball.values()){
                ShooterAdapter solver=new ShooterAdapter(side);
                for(int i=0;i<PracticeDrive.MARKS;i++){
                    double x=PracticeDrive.markX(side,i),y=PracticeDrive.markY(i);
                    Shot raw=solver.solve(lane,Target.AUDIENCE_SIDE,x,y,90);
                    Shot trial=reload.practice(side,lane,i,x,y,90,raw);
                    assert Math.abs(trial.rpm-raw.rpm-50)<.01;
                    assert Math.abs(trial.turretDeg-raw.turretDeg-1)<.01;
                    assert Math.abs(trial.hoodDeg-raw.hoodDeg+1)<.01;
                }
            }
        } finally {Files.deleteIfExists(path.toPath());}
        System.out.println("PASS drive interlocks, frame, precision, 48 valid poses, HIT/MISS and recall");
    }
}

