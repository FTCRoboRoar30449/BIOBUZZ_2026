package org.firstinspires.ftc.teamcode.robot;

/** Bounded delivery recovery. It never infers or increments a launch count. */
final class FeedProgressGuard {
    enum Action { NONE, RELOAD, STOP }
    private int lane,exits,anchor,retried,sequence;
    private long last=-1,run;
    void reset() {lane=exits=anchor=retried=sequence=0;last=-1;run=0;}
    int sequence() {return sequence;}
    Action sample(long now,int selected,int observedExits,int remaining,boolean feeding,
                  boolean ready,int ticks,int pitch) {
        if((selected!=1&&selected!=2&&selected!=3)||remaining<=0||pitch<=0) {
            lane=0;last=-1;run=0;return Action.NONE;
        }
        if(lane!=selected||observedExits!=exits||last<0||now<last||now-last>200) {
            lane=selected;exits=observedExits;anchor=ticks;run=0;
        } else if(feeding)run+=now-last;
        last=now;
        if(!feeding||!ready||run<900||ticks-anchor<Math.max(300,2*pitch))return Action.NONE;
        run=0;anchor=ticks;
        if((retried&selected)!=0)return Action.STOP;
        retried|=selected;sequence++;return Action.RELOAD;
    }
}
