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
            assert pollenOnly.pollen.rpm==ordinary.pollen.rpm+75
                    && !pollenOnly.nectar.valid;
            assert pollenOnly.pollen.hoodDeg==trial.pollen.hoodDeg;
            assert nectarOnly.valid && nectarOnly.mode==FireMode.SEQUENTIAL;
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
        System.out.println("Station dual trial and inventory gates PASS");
    }
}
