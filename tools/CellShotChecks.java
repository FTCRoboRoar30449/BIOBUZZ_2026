package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.*;
import org.firstinspires.ftc.teamcode.field.ShooterRed;

public final class CellShotChecks {
    static void check(ShooterAdapter s, Target t, Ball b, double x, double y, double yaw,
                      double hood, double rpm, double pivot) {
        boolean nectar = b==Ball.NECTAR;
        FirePlan plan=s.planForLoad(t,x,y,yaw,nectar?0:4,nectar?3:0);
        assert plan.valid;
        Shot shot=nectar?plan.nectar:plan.pollen;
        assert shot.valid && Math.abs(shot.rpm-rpm)<.05 : shot.rpm;
        assert Math.abs(shot.hoodDeg-hood)<.01 : shot.hoodDeg;
        assert Math.abs(shot.turretDeg-pivot)<.03 : shot.turretDeg;
    }

    public static void main(String[] args) {
        double[][] rows={{34.22,59,2882,0},{29.72,58.1,2962,0},{25.22,58,3082,0},
                         {34.22,70,3083,-21.8},{29.72,77,3383,-7.8}};
        ShooterAdapter red=new ShooterAdapter(Alliance.RED);
        for(int i=0;i<rows.length;i++) {
            double[] row=rows[i];
            Ball b=i<3?Ball.POLLEN:Ball.NECTAR;
            check(red,Target.AUDIENCE_SIDE,b,55.3,row[0],90,row[1],row[2],row[3]);
            for (Alliance a:Alliance.values()) for(Target t:Target.values()) {
                ShooterAdapter s=new ShooterAdapter(a);
                int sign=t==Target.AUDIENCE_SIDE?1:-1;
                double back=22+4.5*(i%3);
                check(s,t,b,s.goalX(t)-sign*ShooterRed.AXIS_LAT,s.goalY(t)-sign*back,
                        sign*90,row[1],row[2],row[3]);
            }
        }
        double x=red.goalX(Target.AUDIENCE_SIDE)-ShooterRed.AXIS_LAT;
        double y=red.goalY(Target.AUDIENCE_SIDE);
        check(red,Target.AUDIENCE_SIDE,Ball.POLLEN,x,y-24.25,90,58.55,2922,0);
        check(red,Target.AUDIENCE_SIDE,Ball.NECTAR,x,y-24.25,90,73.5,3233,-14.8);
        Shot far=red.solve(Ball.POLLEN,Target.AUDIENCE_SIDE,x,y-35.5,90);
        assert far.valid && far.hoodDeg>65;
        assert !red.solve(Ball.POLLEN,Target.AUDIENCE_SIDE,x,y-55,90).valid;
        assert red.solve(Ball.POLLEN,Target.AUDIENCE_SIDE,x+6,y-22,90).hoodDeg>70;
        System.out.println("PASS PDF 5 rows, 20 equivalent stands, both midpoints, fallback and range gates");
    }
}

