package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.ShotPlanner.*;

/** Desktop replay. No hardware or live actuation. Run with assertions enabled. */
public final class CheckAdaptiveFeedback {
    private static void width(String row,int n) { assert row.split(",",-1).length==n : row; }

    public static void main(String[] args) {
        ShotPlanner planner=ShotPlanner.forPractice();
        AdaptiveShotModel model=new AdaptiveShotModel();
        PracticeVolley v=new PracticeVolley(1,100,42,19,90,12.6,2,2);
        ShotFeedback f=new ShotFeedback(v,planner,model);
        planner.freezePractice(f.target,new int[]{25,50});
        assert planner.recoveryWait(true,false)==25 && planner.recoveryWait(true,true)==50;
        assert planner.solve(Ball.POLLEN,Target.AUDIENCE_SIDE,42.2,19.2,90.1)==f.target[0];
        assert planner.planForLoad(Target.AUDIENCE_SIDE,42,19,90,2,2).mode==FireMode.SIMULTANEOUS;
        planner.releasePractice();
        assert !planner.adaptiveVolley() && planner.recoveryWait(true,true)==0;
        try {
            ShotPlanner.forTeleop(Alliance.RED).freezePractice(f.target,f.delay);
            throw new AssertionError("match planner accepted practice override");
        } catch (IllegalStateException expected) { }
        double p=f.target[0].rpm,n=f.target[1].rpm;
        v.sample(300,12.3,3,p,n,0,0);
        f.observe(200,3,p,n,0,0,23.165,23.2,100);
        v.sample(430,11.8,3,p-320,n-280,1,1);
        f.observe(330,3,p-320,n-280,1,1,23.165,23.2,200);
        v.sample(600,11.4,0,p-200,n,2,1);
        f.observe(500,0,p-200,n,2,1,23.165,23.2,300);
        v.end(700,"MANUAL");
        width(f.volleyRow(0,false),25);
        f.add("HIT"); f.select(1); f.add("BOUNCE"); f.select(0); f.add("LEFT");
        assert v.selected==1;
        f.undo();
        assert v.selected==0 && f.filled[0]==1 && f.filled[1]==1;
        f.add("SHORT"); f.add("FAILED"); f.add("HIT");
        assert f.complete() && f.launched(0)==2 && f.launched(1)==1;
        assert f.remaining(1,2,1)==2 && f.remaining(0,1,0)==1;
        assert f.reliable(0) && f.reliable(1);
        for (int i=0;i<2;i++) {
            width(f.volleyRow(i,true),25);
            for (int j=0;j<2;j++) width(f.ballRow(i,j),26);
            width(f.update(i,model,true),16);
        }
        assert f.ballRow(0,1).contains(",170,300,true,");
        assert f.ballRow(1,1).contains(",false,");
        assert model.revision==2;
        AdaptiveShotModel.Correction c=model.predict(0,42,19,90,12.6);
        assert c.recoveryMs==25 && c.rpm==0;
        assert model.predict(1,42,19,90,12.6).rpm==-5;
        assert model.predict(1,100,20,90,12.6).rpm==0;
        f.undo(); f.add("UNKNOWN");
        assert !f.reliable(1) && f.volleyRow(1,true).contains(",2,1,2,0,1,0,1,");
        f.update(1,model,false);
        v.reason="BRAKE";
        f.update(0,model,true);
        assert model.revision==2;
        c.turret=2;
        assert !ShotFeedback.adjust(new Shot(true,104,70,3000,20,30,100),c,0).valid;
        assert !ShotFeedback.adjust(Shot.invalid(),c,0).valid;
        ShotFeedback station=new ShotFeedback(new PracticeVolley(2,0,48,24,90,12.4,1,1),planner,model);
        assert station.target[0].valid && station.target[1].valid;
        System.out.println("Adaptive feedback, mixed launches, CSV, frozen targets and isolation passed");
    }
}
