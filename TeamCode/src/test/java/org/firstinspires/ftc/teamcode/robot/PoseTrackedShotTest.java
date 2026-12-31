package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.field.ShooterRed;

/** Armed practice uses the current Pedro pose between whole-inch table entries. */
public final class PoseTrackedShotTest {
    public static void main(String[] args) {
        double x=78.8597,y=22.5616,yaw=108.5279;
        ShooterRed.Shot oldA=ShooterRed.solve(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,x,y,yaw);
        ShooterRed.Shot oldB=ShooterRed.solve(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,x+.15,y,yaw);
        ShooterRed.Shot smoothA=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,x,y,yaw);
        ShooterRed.Shot smoothB=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,x+.15,y,yaw);
        assert oldA.valid && oldB.valid && smoothA.valid && smoothB.valid;
        assert oldA.rpm==oldB.rpm : "recorded neighborhood used one whole-inch RPM";
        assert Math.abs(smoothA.rpm-smoothB.rpm)>.1 : "RPM follows current Pedro range";
        assert Math.abs(smoothA.turretDeg-smoothB.turretDeg)>.01;

        ShotPlanner moving=ShotPlanner.forPractice();
        moving.stationAverageTrial(true,48,24);
        ShotPlanner.Shot p=moving.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        ShotPlanner.Shot n=moving.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        moving.freezePractice(new ShotPlanner.Shot[]{p,n},new int[]{0,0});
        moving.trackPracticeMotion(x,y,yaw,11.64,new AdaptiveShotModel());
        ShotPlanner.Shot liveA=moving.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,x,y,yaw);
        ShotPlanner.Shot liveB=moving.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,x+.15,y,yaw);
        assert liveA.valid && liveB.valid && liveA.rpm!=liveB.rpm;
        assert liveA.turretDeg!=liveB.turretDeg;
        assert Math.abs(liveA.rpm-smoothA.rpm)>30 : "spatial station ballistics apply at varied heading";
        assert Math.abs(liveA.hoodDeg-smoothA.hoodDeg)>.1;
        assert Math.abs(liveA.turretDeg-smoothA.turretDeg)<1e-9
                : "untested heading does not inherit a station turret residual";
        moving.releasePractice();

        ShotPlanner reference=ShotPlanner.forPractice();
        ShotPlanner.Shot referenceP=reference.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        ShotPlanner.Shot referenceN=reference.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        reference.freezePractice(new ShotPlanner.Shot[]{referenceP,referenceN},new int[]{0,0});
        moving.freezePractice(new ShotPlanner.Shot[]{p,n},new int[]{0,0});
        reference.trackPracticeMotion(48,24,90,12,new AdaptiveShotModel());
        moving.trackPracticeMotion(48,24,90,12,new AdaptiveShotModel());
        ShotPlanner.Shot nearBase=reference.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        ShotPlanner.Shot nearTrial=moving.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,48,24,90);
        assert nearTrial.rpm==nearBase.rpm+75 : "station trial remains at measured pose";
        reference.trackPracticeMotion(x,y,yaw,12,new AdaptiveShotModel());
        moving.trackPracticeMotion(x,y,yaw,12,new AdaptiveShotModel());
        ShotPlanner.Shot farBase=reference.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,x,y,yaw);
        ShotPlanner.Shot farTrial=moving.solve(ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE,x,y,yaw);
        assert farTrial.valid && farBase.valid;
        assert Math.abs(farTrial.rpm-farBase.rpm)<1e-9
                : "station-only RPM trial must not transfer to a new pose";
        assert Math.abs(farTrial.hoodDeg-farBase.hoodDeg)<1e-9;
        assert Math.abs(farTrial.turretDeg-farBase.turretDeg)<1e-9;
        moving.releasePractice();
        reference.releasePractice();

        ShooterRed.Shot nearHiveRaw=ShooterRed.solveContinuous(ShooterRed.Ball.POLLEN,
                ShooterRed.Target.AUDIENCE_SIDE,69.60,38.12,107.93);
        ShotPlanner.Shot nearHiveBase=new ShotPlanner.Shot(true,nearHiveRaw.turretDeg,
                nearHiveRaw.hoodDeg,nearHiveRaw.rpm,nearHiveRaw.rangeIn,
                nearHiveRaw.bearingDeg,nearHiveRaw.confidencePct);
        ShotPlanner.Shot nearHiveTrial=RedShotMap.nearHivePollenShortTrial(nearHiveBase,
                69.60,38.12,107.93);
        assert nearHiveTrial.valid && Math.abs(nearHiveTrial.rpm-nearHiveBase.rpm-75)<1e-9;
        assert RedShotMap.nearHivePollenShortTrial(nearHiveBase,48,24,90).rpm==nearHiveBase.rpm;

        double sx=79.6325,sy=35.2359,sh=112.0206;
        moving.freezePractice(new ShotPlanner.Shot[]{p,n},new int[]{0,0});
        moving.trackPracticeMotion(sx,sy,sh,12.895,new AdaptiveShotModel());
        double nearX=78.2839,nearY=40.2732,nearYaw=108.0055;
        assert moving.inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,nearX,nearY);
        ShotPlanner.FirePlan nearPlan=moving.planForLoad(ShotPlanner.Target.AUDIENCE_SIDE,
                nearX,nearY,nearYaw,0,2);
        assert nearPlan.valid && nearPlan.nectar.valid;
        assert !ShotPlanner.forPractice().inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,nearX,nearY);
        assert !moving.inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,nearX,46.1);
        ShotPlanner.Shot corrected=moving.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,sx,sy,sh);
        ShooterRed.Shot rawShort=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,sx,sy,sh);
        assert corrected.valid && Math.abs(corrected.rpm-(rawShort.rpm+25))<.01;
        assert Math.abs(corrected.hoodDeg-(rawShort.hoodDeg+.25))<.01;
        assert Math.abs(corrected.turretDeg-rawShort.turretDeg)<.01;
        ShotPlanner.Shot away=moving.solve(ShotPlanner.Ball.NECTAR,
                ShotPlanner.Target.AUDIENCE_SIDE,sx-10,sy,sh);
        ShooterRed.Shot rawAway=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,sx-10,sy,sh);
        assert away.valid && Math.abs(away.rpm-rawAway.rpm)<.01;
        assert Math.abs(away.hoodDeg-rawAway.hoodDeg)<.01;
        moving.releasePractice();

        double boundaryX=82.198,boundaryY=44.018,boundaryYaw=115.19;
        moving.freezePractice(new ShotPlanner.Shot[]{p,n},new int[]{0,0});
        moving.trackPracticeMotion(boundaryX,boundaryY,boundaryYaw,12,new AdaptiveShotModel());
        assert moving.inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,boundaryX,boundaryY);
        ShotPlanner.FirePlan boundaryPlan=moving.planForLoad(ShotPlanner.Target.AUDIENCE_SIDE,
                boundaryX,boundaryY,boundaryYaw,2,2);
        assert boundaryPlan.valid && boundaryPlan.mode==ShotPlanner.FireMode.SEQUENTIAL
                && HiveGuard.reachable(boundaryPlan,105);
        assert HiveGuard.armedPracticePlan(boundaryPlan,2,2);
        moving.releasePractice();

        ShooterRed.Shot stationSource=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                ShooterRed.Target.AUDIENCE_SIDE,48,24,90);
        ShotPlanner.Shot stationRaw=new ShotPlanner.Shot(true,stationSource.turretDeg,
                stationSource.hoodDeg,stationSource.rpm,stationSource.rangeIn,
                stationSource.bearingDeg,stationSource.confidencePct);
        ShotPlanner.Shot oldStation=RedShotMap.interpolate(stationRaw,ShotPlanner.Ball.NECTAR,48,24,90,-1);
        ShotPlanner.Shot trackedStation=RedShotMap.interpolateTracked(stationRaw,
                ShotPlanner.Ball.NECTAR,48,24,90);
        assert oldStation.valid && trackedStation.valid;
        assert oldStation.rpm==trackedStation.rpm && oldStation.hoodDeg==trackedStation.hoodDeg
                && oldStation.turretDeg==trackedStation.turretDeg;
        System.out.printf("Recorded pose raw N %.1f RPM H%.2f T%+.2f; armed N %.1f RPM H%.2f T%+.2f%n",
                smoothA.rpm,smoothA.hoodDeg,smoothA.turretDeg,
                liveA.rpm,liveA.hoodDeg,liveA.turretDeg);

        boolean hoodResponds=false;
        for(double px=42;px<=84;px+=.25) {
            ShooterRed.Shot a=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                    ShooterRed.Target.AUDIENCE_SIDE,px,24,90);
            ShooterRed.Shot b=ShooterRed.solveContinuous(ShooterRed.Ball.NECTAR,
                    ShooterRed.Target.AUDIENCE_SIDE,px+.1,24,90);
            if(a.valid && b.valid && Math.abs(a.hoodDeg-b.hoodDeg)>.001) {
                hoodResponds=true;break;
            }
        }
        assert hoodResponds : "hood follows Pedro range where the measured table has a slope";
        System.out.println("Armed Pedro pose updates RPM, hood, and turret between table entries PASS");
    }
}
