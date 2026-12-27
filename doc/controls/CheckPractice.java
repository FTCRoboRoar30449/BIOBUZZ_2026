package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.nio.file.Files;
import static org.firstinspires.ftc.teamcode.robot.ShotPlanner.*;

public final class CheckPractice {
    public static void main(String[] args) throws Exception {
        ShotPlanner p=ShotPlanner.forPractice();
        Target t=Target.AUDIENCE_SIDE;
        FirePlan pair=p.planForLoad(t,42,19,90,1,1);
        assert pair.mode==FireMode.SIMULTANEOUS && Math.abs(pair.sharedTurretDeg-23.165)<.001;
        assert HiveGuard.bothAligned(pair,23.2);
        assert !HiveGuard.bothAligned(pair,21.9) && !HiveGuard.bothAligned(pair,24.43);
        assert !HiveGuard.bothAligned(pair,Double.NaN);
        assert p.planForLoad(t,60,19,90,2,2).mode==FireMode.SEQUENTIAL;
        assert p.planForLoad(t,42,19,90,2,0).mode==FireMode.SEQUENTIAL;
        assert !p.planForLoad(t,42,19,90,0,0).valid;
        p.sequentialOnly();
        assert p.planForLoad(t,42,19,90,1,1).mode==FireMode.SEQUENTIAL;
        p.resetPracticePair();
        assert p.planForLoad(t,42,19,90,1,1).mode==FireMode.SIMULTANEOUS;
        assert ShotPlanner.forTeleop(Alliance.RED).planForLoad(t,42,19,90,1,1).mode==FireMode.SEQUENTIAL;
        HiveGuard g=new HiveGuard();
        assert g.hold(0,3,false,true,true,true,150,370)!=null;
        assert g.hold(370,3,false,true,true,false,150,370)!=null;
        assert g.hold(450,3,false,true,true,true,150,370)!=null;
        assert g.hold(820,3,false,true,true,true,150,370)==null;
        assert g.hold(840,1,false,true,true,true,150,370)!=null;
        assert g.hold(1220,1,true,true,true,true,150,370)!=null;
        var v=new PracticeVolley(1,100,42,19,90,12.6,2,2);
        v.sample(110,12.2,0,0,0,0,0);
        v.sample(210,12.1,3,3085,3270,0,0);
        v.sample(300,11.2,3,2600,2870,1,1);
        v.sample(320,11.5,0,2780,2900,2,1);
        v.end(330,"BRAKE");
        assert v.dual && v.minimum==11.2 && v.lanes[0].firstV==12.1;
        assert v.lanes[0].drop==485 && v.lanes[1].drop==400 && v.lanes[1].feedMs==110;
        assert v.lanes[0].launched==2 && v.lanes[1].launched==1;
        assert !v.edit(0,-1) && v.edit(0,1) && v.edit(0,1) && !v.edit(0,1) && !v.edit(-1,0);
        File dir=Files.createTempDirectory("PracticeTest").toFile();
        PracticeLog files=new PracticeLog(dir);
        files.result(v.result(0)); files.result(v.result(1));
        v.lanes[0].confirmed=true;
        assert v.pending() && !v.edit(0,-1);
        files.result(v.result(0));
        v.selected=1;
        assert v.edit(1,0) && !v.edit(1,0);
        v.lanes[1].confirmed=true;
        files.result(v.result(1));
        assert !v.pending();
        files.close();
        assert files.error==null;
        var rows=Files.readAllLines(new File(new File(dir,files.id),"results.csv").toPath());
        assert rows.size()==5;
        for(String line:rows) assert line.split(",",-1).length==22;
        assert rows.get(1).contains("PENDING,BRAKE,2,2,,,");
        assert rows.get(3).contains("CONFIRMED,BRAKE,2,2,2,2,");
        assert rows.get(4).contains("NECTAR,CONFIRMED,BRAKE,2,1,2,0,");
        var single=new PracticeVolley(2,0,60,24,90,Double.NaN,0,3);
        single.end(10,"STOP");
        assert single.selected==1 && single.pending() && single.result(1).contains("PENDING,STOP,3,0,,,");
        assert single.edit(1,0) && single.edit(1,0) && single.edit(1,0) && !single.edit(1,0);
        System.out.println("Practice mixed aim, stall counts, grading limits, blank vs zero, voltage, speed dips and CSV flush passed");
    }
}
