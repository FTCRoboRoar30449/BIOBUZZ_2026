package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.ShotPlanner.*;
import java.io.*;
import java.nio.file.*;
import java.util.Locale;

public final class CheckRedMap {
    static final Target SIDE=Target.AUDIENCE_SIDE;
    static final ShotPlanner tuned=ShotPlanner.forTeleop(Alliance.RED), raw=new ShotPlanner(Alliance.RED);
    static Shot solve(Ball b,double x,double y) {return tuned.solve(b,SIDE,x,y,90);}
    static String derivatives(Shot a, Shot b) {
        if (!a.valid || !b.valid) return ",,";
        return String.format(Locale.US,"%.4f,%.4f,%.4f",(b.rpm-a.rpm)*5,(b.hoodDeg-a.hoodDeg)*5,(b.turretDeg-a.turretDeg)*5);
    }
    public static void main(String[] args) throws Exception {
        Locale.setDefault(Locale.US);
        Path out=Paths.get(args[0]);
        int checks=0;
        double[] total=new double[3], baseline=new double[3];
        try(PrintWriter cv=new PrintWriter(out.resolve("Red-holdout.csv").toFile())) {
            cv.println("station,ball,rpm_error,hood_error_deg,turret_error_deg,original_rpm_error,original_hood_error,original_turret_error");
            for(String line:Files.readAllLines(out.resolve("Red-tested.csv")).subList(1,15)){
                String[] row=line.replace("\"","").split(",");
                int id=Integer.parseInt(row[0]),index=java.util.Arrays.asList(1,2,3,4,5,7,9).indexOf(id);
                Ball b=Ball.valueOf(row[4]);
                double x=Double.parseDouble(row[1]),y=Double.parseDouble(row[2]);
                Shot s=solve(b,x,y), ref=raw.solve(b,SIDE,x,y,90);
                assert s.valid && index>=0;
                assert Math.abs(s.rpm-Double.parseDouble(row[5]))<.001 : line;
                assert Math.abs(s.hoodDeg-Double.parseDouble(row[6]))<.001 : line;
                assert Math.abs(s.turretDeg-Double.parseDouble(row[7]))<.001 : line;
                FirePlan p=tuned.planForLoad(SIDE,x,y,90,b==Ball.POLLEN?1:0,b==Ball.NECTAR?1:0);
                assert p.valid && (b==Ball.POLLEN?p.pollen:p.nectar).rpm==s.rpm;
                FirePlan pair=tuned.planForLoad(SIDE,x,y,90,1,1);
                assert pair.valid && pair.mode==FireMode.SEQUENTIAL;
                Shot h=RedShotMap.interpolate(ref,b,x,y,90,index);
                assert h.valid;
                double[] errors={h.rpm-s.rpm,h.hoodDeg-s.hoodDeg,h.turretDeg-s.turretDeg};
                double[] base={ref.rpm-s.rpm,ref.hoodDeg-s.hoodDeg,ref.turretDeg-s.turretDeg};
                cv.printf("%d,%s",id,b);
                for(int i=0;i<3;i++){total[i]+=Math.abs(errors[i]);baseline[i]+=Math.abs(base[i]);cv.printf(",%.4f",errors[i]);}
                for(double v:base)cv.printf(",%.4f",v);
                cv.println();checks++;
            }
        }
        System.out.printf("%d exact. Held out %.2f RPM %.2f hood %.2f turret. Raw %.2f %.2f %.2f%n",checks,
                total[0]/checks,total[1]/checks,total[2]/checks,baseline[0]/checks,baseline[1]/checks,baseline[2]/checks);
        assert !tuned.usesShotMap(Target.SCORING_SIDE,60,24,90);
        assert !ShotPlanner.forTeleop(Alliance.BLUE).usesShotMap(SIDE,60,24,90);
        assert !tuned.planForLoad(SIDE,60,24,90,0,0).valid;
        assert !tuned.solve(Ball.NECTAR,SIDE,60,Double.NaN,90).valid;
        double tx=74.36,ty=10.65,th=99.75;
        Shot before=raw.solve(Ball.POLLEN,SIDE,tx,ty,th);
        FirePlan trial=tuned.planForLoad(SIDE,tx,ty,th,2,1);
        assert trial.valid && Math.abs(trial.pollen.rpm-before.rpm-15)<1e-6;
        assert trial.pollen.turretDeg==before.turretDeg && trial.pollen.hoodDeg==before.hoodDeg;
        assert trial.nectar.rpm==raw.solve(Ball.NECTAR,SIDE,tx,ty,th).rpm;
        assert tuned.solve(Ball.POLLEN,SIDE,tx+4,ty,th).rpm==raw.solve(Ball.POLLEN,SIDE,tx+4,ty,th).rpm;
        System.out.println("Trial RPM "+before.rpm+" -> "+trial.pollen.rpm);
        for (double[] q : new double[][]{{69.815,9.699,93.382},{69.912,9.797,93.845},{63.257,13.699,79.62},{76.343,12.762,96.717},{73.633,13.251,96.646},{73.638,13.260,96.673},{73.652,13.265,96.729}}) {
            Shot n=raw.solve(Ball.NECTAR,SIDE,q[0],q[1],q[2]);
            FirePlan pair=tuned.planForLoad(SIDE,q[0],q[1],q[2],1,1);
            assert pair.valid && Math.abs(pair.nectar.rpm-n.rpm+15)<1e-6;
            assert pair.nectar.turretDeg==n.turretDeg && pair.nectar.hoodDeg==n.hoodDeg;
            Shot priorPollen=RedShotMap.lowRimTrial(raw.solve(Ball.POLLEN,SIDE,q[0],q[1],q[2]),q[0],q[1],q[2]);
            assert pair.pollen.rpm==priorPollen.rpm;
            assert tuned.planForLoad(SIDE,q[0],q[1],q[2],0,1).nectar.rpm==pair.nectar.rpm;
            System.out.println("Nectar "+n.rpm+" -> "+pair.nectar.rpm);
        }
        int valid=0;
        try(PrintWriter csv=new PrintWriter(out.resolve("Red-gradient.csv").toFile())){
            csv.println("x_in,y_in,heading_deg,ball,source,rpm,hood_deg,turret_cw_deg,dRPM_dx,dHood_dx,dTurret_dx,dRPM_dy,dHood_dy,dTurret_dy");
            for(int y=0;y<=36;y++)for(int x=24;x<=96;x++)for(Ball b:Ball.values()){
                Shot s=solve(b,x,y); double w=RedShotMap.weight(x,y,90);
                csv.printf("%d,%d,90,%s,",x,y,b);
                if(!s.valid){csv.println("invalid,,,,,,,,,");continue;}
                assert raw.solve(b,SIDE,x,y,90).valid;
                assert Double.isFinite(s.rpm) && s.hoodDeg>=55 && s.hoodDeg<=80 && Math.abs(s.turretDeg)<=105;
                boolean local = b==Ball.NECTAR && Math.hypot(x-69.86,y-9.75)<3;
                if(w==0) {
                    double delta=s.rpm-raw.solve(b,SIDE,x,y,90).rpm;
                    assert local ? delta>=-15 && delta<=0 : delta==0;
                }
                csv.printf("%s,%.3f,%.3f,%.3f,%s,%s%n",local?"trial":w==0?"base":w==1?"map":"blend",s.rpm,s.hoodDeg,s.turretDeg,
                    derivatives(solve(b,x-.1,y),solve(b,x+.1,y)),derivatives(solve(b,x,y-.1),solve(b,x,y+.1)));
                valid++;
            }
        }
        System.out.println("Grid valid lane poses "+valid+" / 5402");
    }
}
