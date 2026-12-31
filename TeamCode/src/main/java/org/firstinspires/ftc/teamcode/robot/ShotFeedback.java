package org.firstinspires.ftc.teamcode.robot;

import java.util.Arrays;

/** A volley retains the pose, model revision and targets from the instant A was accepted. */
final class ShotFeedback {
    static final String[] NAMES={"POLLEN","NECTAR"};
    final PracticeVolley v;
    final int revision;
    final ShotPlanner.Shot[] base=new ShotPlanner.Shot[2], target=new ShotPlanner.Shot[2];
    final int[] delay=new int[2];
    final String[][] labels;
    final int[] filled=new int[2];
    private final int[] history=new int[4];
    private final boolean[] expanded=new boolean[4];
    private int size;
    private final Trace[] trace={new Trace(),new Trace()};

    ShotFeedback(PracticeVolley v,ShotPlanner planner,AdaptiveShotModel model) {
        this.v=v;
        revision=model.revision;
        labels=new String[][]{new String[v.lanes[0].initial],new String[v.lanes[1].initial]};
        for (int i=0;i<2;i++) {
            base[i]=planner.solve(ShotPlanner.Ball.values()[i],ShotPlanner.Target.AUDIENCE_SIDE,v.x,v.y,v.yaw);
            AdaptiveShotModel.Correction c=prediction(model,i);
            target[i]=adjust(base[i],c,i);
            delay[i]=c.recoveryMs;
        }
    }

    static ShotPlanner.Shot adjust(ShotPlanner.Shot s,AdaptiveShotModel.Correction c,int lane) {
        double maxHood=Math.min(80,lane==0?HoodMap.POLLEN_MAX_DEG:HoodMap.NECTAR_MAX_DEG);
        double limit=Math.min(105,TurretController.TURRET_LIMIT_DEG);
        double angle=s.turretDeg+c.turret;
        if (!s.valid || !(Math.abs(s.turretDeg)<=limit && Math.abs(angle)<=limit)
                || !(s.hoodDeg>=55 && s.hoodDeg<=maxHood && s.rpm>0)
                || !Double.isFinite(s.rpm+c.rpm+c.hood)) return ShotPlanner.Shot.invalid();
        double rpm=s.rpm>=2500 && s.rpm<=3500 ? Math.max(2500,Math.min(3500,s.rpm+c.rpm)) : s.rpm;
        return new ShotPlanner.Shot(true,angle,Math.max(55,Math.min(maxHood,s.hoodDeg+c.hood)),
                rpm,s.rangeIn,s.bearingDeg,s.confidencePct);
    }
    private AdaptiveShotModel.Correction prediction(AdaptiveShotModel model,int i) {
        return model.predict(i,v.x,v.y,v.yaw,v.startV);
    }
    void recordArmedStartPlan(ShotPlanner.FirePlan plan) {
        target[0]=plan.pollen;
        target[1]=plan.nectar;
    }
    boolean complete() { return size==labels[0].length+labels[1].length; }
    void select(int i) { v.selected=i; }
    static boolean validLoad(int p,int n) { return p>=0 && n>=0 && n<=3 && p+n<=4; }
    boolean resize(int i,int step) {
        int n=labels[i].length+step;
        if (n<filled[i] || !validLoad(i==0?n:labels[0].length,i==1?n:labels[1].length)) return false;
        labels[i]=Arrays.copyOf(labels[i],n);
        v.selected=filled[i]==n && !complete()?1-i:i;
        return true;
    }
    boolean add(String outcome) {
        if (outcome==null || size==4) return false;
        int i=v.selected;
        expanded[size]=filled[i]==labels[i].length;
        if (expanded[size] && !resize(i,1)) return false;
        history[size++]=i;
        labels[i][filled[i]++]=outcome;
        if (filled[i]==labels[i].length && !complete()) select(1-i);
        return true;
    }
    void undo() {
        if (size==0) return;
        int i=history[--size];
        v.selected=i;
        labels[i][--filled[i]]=null;
        if (expanded[size] && filled[i]+1==labels[i].length)
            labels[i]=Arrays.copyOf(labels[i],filled[i]);
    }
    int count(int i,String outcome) {
        int n=0;
        for (String label:labels[i]) if (outcome.equals(label)) n++;
        return n;
    }
    int launched(int i) { return filled[i]-count(i,"FAILED"); }
    int remaining(int i,int live,int atEnd) { return live-atEnd+count(i,"FAILED"); }
    String summary(int i) {
        return NAMES[i]+" "+Arrays.toString(labels[i]).replace("null","_");
    }

    private static final class Exit {
        long ms,recovered=-1,gap;
        int belt;
        double before,min,encoder;
    }
    private static final class Trace {
        final Exit[] exits=new Exit[4];
        int seen;
        double peak=Double.NaN,previousRpm=Double.NaN,firstEncoder=Double.NaN;
        boolean badAim,ambiguous,underSpeed;
        void sample(long ms,boolean feed,double rpm,int total,double cmd,double encoder,int belt,
                    ShotPlanner.Shot shot,double tolerance) {
            if (feed) {
                if (!Double.isFinite(firstEncoder)) firstEncoder=encoder;
                badAim |= !(Math.abs(cmd-encoder)<=tolerance && Math.abs(shot.turretDeg-encoder)<=tolerance);
            }
            Exit last=seen==0?null:exits[seen-1];
            if (total>seen) {
                if (total!=seen+1 || seen==4 || !Double.isFinite(peak)) { ambiguous=true; return; }
                Exit e=new Exit();
                e.ms=ms; e.gap=last==null?0:ms-last.ms;
                // The exit detector confirms a dip on its second sample.
                e.before=peak; e.min=Math.min(previousRpm,rpm); e.encoder=encoder; e.belt=belt;
                underSpeed |= last!=null && (last.recovered<0 || peak<shot.rpm*.985);
                exits[seen++]=e;
                peak=rpm;
            } else {
                if (last!=null && last.recovered<0 && ms-last.ms<=1000) {
                    last.min=Math.min(last.min,rpm);
                    if (rpm>=shot.rpm*.985) last.recovered=ms-last.ms;
                }
                if (feed || last!=null) peak=Double.isNaN(peak)?rpm:Math.max(peak,rpm);
            }
            previousRpm=rpm;
        }
    }
    void observe(long elapsed,int mask,double p,double n,int pe,int ne,double cmd,double encoder,int belt) {
        trace[0].sample(elapsed,(mask&1)!=0,p,pe,cmd,encoder,belt,target[0],2);
        trace[1].sample(elapsed,(mask&2)!=0,n,ne,cmd,encoder,belt,target[1],2.1);
    }
    boolean reliable(int i) {
        return labels[i].length==v.lanes[i].initial && !"TIMEOUT".equals(v.reason)
                && !trace[i].ambiguous && trace[i].seen==launched(i) && launched(i)>0
                && v.lanes[i].estimated==launched(i) && count(i,"UNKNOWN")==0;
    }

    String volleyRow(int i,boolean confirmed) {
        PracticeVolley.Lane l=v.lanes[i];
        int hits=count(i,"HIT"),unknown=count(i,"UNKNOWN");
        String counts=confirmed?launched(i)+","+hits+","+(launched(i)-hits-unknown)+","+count(i,"FAILED")+","+unknown:",,,,";
        int initial=confirmed?labels[i].length:l.initial;
        return v.number+","+NAMES[i]+","+(confirmed?"CONFIRMED":"PENDING")+","+v.reason+","+initial+","
                +l.estimated+","+counts+","+v.x+","+v.y+","+v.yaw+","+v.startV+","+l.firstV+","+v.minimum+","
                +(v.startV-v.minimum)+","+l.firstRPM+","+l.low+","+l.high+","+l.feedMs+","+v.elapsed+","+v.dual+","+revision;
    }
    String ballRow(int i,int j) {
        int index=j;
        for (int k=0;k<j;k++) if ("FAILED".equals(labels[i][k])) index--;
        Exit e=reliable(i) && !"FAILED".equals(labels[i][j])?trace[i].exits[index]:null;
        ShotPlanner.Shot s=base[i],t=target[i];
        String timing=e==null?",,,,,":e.ms+","+e.before+","+e.min+","+(e.recovered<0?"":e.recovered)
                +","+(e.gap==0?"":e.gap)+","+e.belt;
        return v.number+","+NAMES[i]+","+(j+1)+","+labels[i][j]+","+v.x+","+v.y+","+v.yaw+","+s.rangeIn
                +","+s.rpm+","+t.rpm+","+s.hoodDeg+","+t.hoodDeg+","+s.turretDeg+","+t.turretDeg+","
                +(e==null?trace[i].firstEncoder:e.encoder)+","+v.startV+","+v.lanes[i].firstV+","+v.minimum+","
                +timing+","+(e!=null)+","+revision;
    }
    String update(int i,AdaptiveShotModel next,boolean enabled) {
        AdaptiveShotModel.Correction before=prediction(next,i);
        Trace t=trace[i];
        boolean verifiedTimeout="TIMEOUT".equals(v.reason) && launched(i)>0 && count(i,"HIT")==launched(i);
        boolean normal="EMPTY".equals(v.reason)||"COMPLETED".equals(v.reason)||"MANUAL".equals(v.reason)
                || verifiedTimeout;
        boolean aimed=!t.badAim && Double.isFinite(t.firstEncoder);
        boolean applied=complete() && enabled && normal && v.lanes[i].initial>0
                && next.learn(i,v.x,v.y,v.yaw,v.startV,labels[i],
                t.underSpeed,reliable(i),aimed,target[i].rpm,v.lanes[i].firstRPM,
                labels[0].length>0 && labels[1].length>0);
        String reason=!enabled?"BASELINE":!normal?"INTERRUPTED":!aimed?"CHECK_AIM_OR_FEED":
                !applied?"NO_VALID_LABEL":!reliable(i)?"SPATIAL_ONLY":t.underSpeed?"RPM_DIP":"GRADED";
        AdaptiveShotModel.Correction after=prediction(next,i);
        return v.number+","+NAMES[i]+","+revision+","+next.revision+","+applied+","+before.rpm+","+after.rpm
                +","+before.hood+","+after.hood+","+before.turret+","+after.turret+","+before.recoveryMs+","
                +after.recoveryMs+","+after.confidence+","+after.voltage+","+reason;
    }
}
