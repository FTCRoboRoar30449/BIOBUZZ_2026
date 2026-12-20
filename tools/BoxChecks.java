package org.firstinspires.ftc.teamcode.robot;

import java.nio.file.Files;
import java.io.File;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.*;

public class BoxChecks {
    public static void main(String[] args) throws Exception {
        File dir = Files.createTempDirectory("boxchecks").toFile();
        File file = new File(dir,BoxCalibration.FILE);
        try {
            BoxCalibration c = new BoxCalibration();
            for (Alliance a : Alliance.values()) for (Ball b : Ball.values()) {
                ShooterAdapter solver = new ShooterAdapter(a);
                for (int i=0; i<6; i++) {
                    double x=BoxCalibration.x(a,i), y=BoxCalibration.y(i);
                    Shot raw=solver.solve(b,Target.AUDIENCE_SIDE,x,y,90);
                    assert raw.valid && Math.abs(raw.turretDeg)<105;
                    System.out.printf(Locale.US,"%s %s %d (%.0f,%.0f) %.0f RPM %.1f hood %+.1f pivot%n",
                            a,b,i+1,x,y,raw.rpm,raw.hoodDeg,raw.turretDeg);
                    if (a!=Alliance.RED || b!=Ball.POLLEN) continue;
                    Shot test=BoxCalibration.adjust(b,raw,25+raw.rangeIn,-1,2);
                    c.save(file,BoxCalibration.row(a,b,i,"MISS",x,y,90,raw,test,2900,1));
                    assert c.count(a,b)==i;
                    assert c.predict(a,b,raw)==raw;
                    c.save(file,BoxCalibration.row(a,b,i,"HIT",x,y,90,raw,test,2900,1));
                    assert c.done(a,b,i) && c.count(a,b)==i+1;
                }
            }
            BoxCalibration read=new BoxCalibration();
            read.load(file);
            assert read.count(Alliance.RED,Ball.POLLEN)==6;
            assert read.count(Alliance.BLUE,Ball.POLLEN)==0;
            for (Alliance a:Alliance.values()) {
                ShooterAdapter original=new ShooterAdapter(a),fit=new ShooterAdapter(a);
                fit.loadBoxes(dir);
                for(Target t:Target.values()){
                    double x=a==Alliance.RED?54:90;
                    double y=t==Target.AUDIENCE_SIDE?24:120;
                    double heading=t==Target.AUDIENCE_SIDE?90:270;
                    Shot before=original.solve(Ball.POLLEN,t,x,y,heading);
                    FirePlan plan=fit.planForLoad(t,x,y,heading,1,0);
                    assert plan.valid;
                    Shot after=plan.pollen;
                    assert Math.abs(after.rpm-before.rpm-25-before.rangeIn)<.01;
                    assert Math.abs(after.turretDeg-before.turretDeg-2)<.01;
                    assert Math.abs(after.hoodDeg-before.hoodDeg+1)<.01;
                    assert original.solve(Ball.NECTAR,t,x,y,heading).rpm==fit.solve(Ball.NECTAR,t,x,y,heading).rpm;
                    assert !fit.solve(Ball.POLLEN,t,0,0,heading).valid;
                }
            }
            System.out.println("PASS 24 poses, CSV, misses, live interpolation, lane isolation and opposite sides");
        } finally {
            Files.deleteIfExists(file.toPath());
            Files.deleteIfExists(dir.toPath());
        }
    }
}

