package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.robot.ShotPlanner.FireMode;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.FirePlan;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Target;

/** Explicit shared-aim trials at each selectable Red practice station. */
public final class StationDualTrialTest {
    public static void main(String[] args) {
        assert HiveGuard.firstPracticeFeedSpeed(3128.57, 3152.18, true);
        assert !HiveGuard.firstPracticeFeedSpeed(3128.57, 3152.18, false);
        assert !HiveGuard.firstPracticeFeedSpeed(3100.0, 3152.18, true);
        assert HiveGuard.armedFirstNectarReserve(2866,79,true,true,0)==75;
        assert HiveGuard.armedFirstNectarReserve(3191,71,true,true,0)==0;
        assert HiveGuard.armedFirstNectarReserve(2866,79,true,true,1)==0;
        assert HiveGuard.armedFirstNectarReserve(2866,79,false,true,0)==0;
        ShotPlanner planner = ShotPlanner.forPractice();
        int[][] stations={{48,24},{60,24},{72,24},{84,24},{84,19},{72,19},{60,19},
                {48,19},{42,19},{42,29},{54,29},{66,29},{78,29},{84,29}};
        for(int[] station:stations) {
            int x=station[0],y=station[1];
            planner.stationAverageTrial(false,x,y);
            FirePlan ordinary=planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1);
            assert ordinary.valid;
            planner.stationAverageTrial(true,x,y);
            FirePlan trial=planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1);
            assert trial.valid && trial.stationAverageTrial && trial.mode==FireMode.SIMULTANEOUS;
            assert HiveGuard.armedPracticePlan(trial,1,1);
            assert !HiveGuard.armedPracticePlan(trial,1,0);
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,2,1).stationAverageTrial;
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,2).stationAverageTrial;
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,2,2).stationAverageTrial;
            assert trial.pollen.rpm==ordinary.pollen.rpm+75;
            assert trial.pollen.hoodDeg==(x==60 && y==24?68:ordinary.pollen.hoodDeg);
            assert trial.pollen.turretDeg==ordinary.pollen.turretDeg;
            assert trial.nectar.rpm==ordinary.nectar.rpm;
            assert trial.nectar.turretDeg==ordinary.nectar.turretDeg+(x==72 && y==24?2.2:0);
            assert trial.nectar.hoodDeg==ordinary.nectar.hoodDeg+(x==60 && y==24?1:0);
            assert Math.abs(trial.sharedTurretDeg-(trial.pollen.turretDeg+trial.nectar.turretDeg)/2)<1e-9;
            assert HiveGuard.bothAligned(trial,trial.sharedTurretDeg);
            assert !HiveGuard.bothAligned(trial,trial.sharedTurretDeg+1.1);
            planner.freezePractice(new ShotPlanner.Shot[]{trial.pollen,trial.nectar},new int[]{0,0});
            FirePlan frozen=planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1);
            assert frozen.pollen.rpm==trial.pollen.rpm;
            assert frozen.nectar.rpm==trial.nectar.rpm;
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1).pollen.rpm==frozen.pollen.rpm;
            planner.releasePractice();
            FirePlan pollenOnly=planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,0);
            FirePlan nectarOnly=planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,0,1);
            assert pollenOnly.valid && pollenOnly.mode==FireMode.SEQUENTIAL;
            assert HiveGuard.armedPracticePlan(pollenOnly,1,0);
            assert !HiveGuard.armedPracticePlan(pollenOnly,0,1);
            assert pollenOnly.pollen.rpm==ordinary.pollen.rpm+75
                    && !pollenOnly.nectar.valid;
            assert pollenOnly.pollen.hoodDeg==trial.pollen.hoodDeg;
            assert nectarOnly.valid && nectarOnly.mode==FireMode.SEQUENTIAL;
            assert HiveGuard.armedPracticePlan(nectarOnly,0,1);
            assert !HiveGuard.armedPracticePlan(nectarOnly,1,0);
            assert nectarOnly.nectar.rpm==ordinary.nectar.rpm && !nectarOnly.pollen.valid;
            assert nectarOnly.nectar.hoodDeg==trial.nectar.hoodDeg;
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,4,0).mode==FireMode.SEQUENTIAL;
            assert planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,0,3).mode==FireMode.SEQUENTIAL;
            assert !planner.planForLoad(Target.AUDIENCE_SIDE,x,y,90,0,0).valid;
            assert !planner.planForLoad(Target.AUDIENCE_SIDE,x+2,y,90,1,1).stationAverageTrial;
        }
        planner.stationAverageTrial(true,60,24);
        planner.sequentialOnly();
        assert planner.planForLoad(Target.AUDIENCE_SIDE,60,24,90,1,1).mode==FireMode.SEQUENTIAL;
        planner.resetPracticePair();planner.stationAverageTrial(false,60,24);
        assert planner.planForLoad(Target.AUDIENCE_SIDE,60,24,90,1,1).mode==FireMode.SEQUENTIAL;
        ShotPlanner baseline=ShotPlanner.forPractice();
        FirePlan stationThreeBase=baseline.planForLoad(Target.AUDIENCE_SIDE,72,24,90,2,2);
        ShotPlanner sequential=ShotPlanner.forPractice();
        sequential.stationAverageTrial(true,72,24);
        sequential.lockSequential();
        sequential.resetPracticePair();
        FirePlan nextStation=sequential.planForLoad(Target.AUDIENCE_SIDE,72,24,90,2,2);
        assert nextStation.valid && nextStation.mode==FireMode.SEQUENTIAL;
        assert nextStation.pollen.valid && nextStation.nectar.valid;
        assert !nextStation.stationAverageTrial;
        assert nextStation.pollen.rpm==stationThreeBase.pollen.rpm+75;
        assert nextStation.nectar.rpm==stationThreeBase.nectar.rpm;
        int ballisticChanges=0;
        for (int[] station:stations) {
            int x=station[0],y=station[1];
            ShotPlanner moving=ShotPlanner.forPractice();
            moving.lockSequential();
            moving.stationAverageTrial(true,x,y);
            assert moving.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1).mode==FireMode.SEQUENTIAL;
            moving.unlockSequential();
            FirePlan armed=moving.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1);
            assert armed.mode==FireMode.SIMULTANEOUS && armed.stationAverageTrial;
            FirePlan armedFull=moving.planForLoad(Target.AUDIENCE_SIDE,x,y,90,2,2);
            assert armedFull.mode==FireMode.SIMULTANEOUS && armedFull.stationAverageTrial;
            moving.freezePractice(new ShotPlanner.Shot[]{armed.pollen,armed.nectar},new int[]{0,0});
            moving.trackPracticeMotion(x,y,90,12.5,new AdaptiveShotModel());
            FirePlan translated=moving.planForLoad(Target.AUDIENCE_SIDE,x+2,y,90,1,1);
            assert translated.mode==FireMode.SIMULTANEOUS && translated.stationAverageTrial;
            assert HiveGuard.armedPracticePlan(moving.planForLoad(Target.AUDIENCE_SIDE,x+2,y,90,1,0),1,0);
            assert HiveGuard.armedPracticePlan(moving.planForLoad(Target.AUDIENCE_SIDE,x+2,y,90,0,1),0,1);
            FirePlan translatedFull=moving.planForLoad(Target.AUDIENCE_SIDE,x+2,y,90,2,2);
            assert translatedFull.mode==FireMode.SIMULTANEOUS && translatedFull.stationAverageTrial;
            assert translated.pollen.rangeIn!=armed.pollen.rangeIn;
            assert translated.sharedTurretDeg!=armed.sharedTurretDeg;
            if (translated.pollen.rpm!=armed.pollen.rpm || translated.pollen.hoodDeg!=armed.pollen.hoodDeg
                    || translated.nectar.rpm!=armed.nectar.rpm || translated.nectar.hoodDeg!=armed.nectar.hoodDeg)
                ballisticChanges++;
            moving.releasePractice();
            moving.lockSequential();
            assert moving.planForLoad(Target.AUDIENCE_SIDE,x,y,90,1,1).mode==FireMode.SEQUENTIAL;
        }
        assert ballisticChanges>0;
        // Both lanes solve at this recorded rejected pose, but the 24-degree
        // separation cannot share one turret aim. Armed fire can use each lane.
        ShotPlanner separated=ShotPlanner.forPractice();
        separated.stationAverageTrial(true,48,24);
        FirePlan start=separated.planForLoad(Target.AUDIENCE_SIDE,48,24,90,1,2);
        separated.freezePractice(new ShotPlanner.Shot[]{start.pollen,start.nectar},new int[]{0,0});
        separated.trackPracticeMotion(69.185,37.391,101.483,12,new AdaptiveShotModel());
        FirePlan separatedPlan=separated.planForLoad(Target.AUDIENCE_SIDE,
                69.185,37.391,101.483,1,2);
        assert separatedPlan.valid && separatedPlan.mode==FireMode.SEQUENTIAL;
        assert Math.abs(separatedPlan.nectar.turretDeg-separatedPlan.pollen.turretDeg)>15;
        assert HiveGuard.armedPracticePlan(separatedPlan,1,2);
        assert HiveGuard.reachable(separatedPlan,105);
        separated.releasePractice();
        // The two recorded no-feed poses are outside the stationary shot-map
        // heading window, yet their shared turret angles are mechanically
        // supported by the measured inverse map used for armed tracking.
        ShotPlanner headings=ShotPlanner.forPractice();
        headings.stationAverageTrial(true,48,24);
        for(double[] pose:new double[][]{{88.8605,28.9806,111.0042},{44.3210,19.2575,55.8796}}) {
            assert RedShotMap.weight(pose[0],pose[1],pose[2])==0;
            FirePlan initial=headings.planForLoad(Target.AUDIENCE_SIDE,48,24,90,1,1);
            headings.freezePractice(new ShotPlanner.Shot[]{initial.pollen,initial.nectar},new int[]{0,0});
            headings.trackPracticeMotion(pose[0],pose[1],pose[2],12,new AdaptiveShotModel());
            FirePlan trial=headings.planForLoad(Target.AUDIENCE_SIDE,pose[0],pose[1],pose[2],1,1);
            assert trial.valid && trial.stationAverageTrial && trial.mode==FireMode.SIMULTANEOUS;
            assert Double.isFinite(PreparedTurretAim.pulse(trial.sharedTurretDeg));
            headings.releasePractice();
        }
        System.out.println("Station dual trial and inventory gates PASS");
    }
}
