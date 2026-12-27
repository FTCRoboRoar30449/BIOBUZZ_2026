package org.firstinspires.ftc.teamcode.robot;

/** Timed, measured-map candidate. No feedback or claim of measured accuracy. */
final class EncoderlessTurretAim {
    private enum Phase { OFF, HOME_BACKOFF, HOME_CENTER, BACKOFF, SETTLE, HOLD }
    private Phase phase=Phase.OFF;
    private double goal,pulse,finalPulse;
    private long deadline;
    private boolean homed,supported;

    void home(long now) {
        homed=supported=false;goal=0;pulse=-12;
        phase=Phase.HOME_BACKOFF;deadline=now+1000;
    }

    void command(double requested,long now) {
        if(!homed || !Double.isFinite(requested)) {supported=false;return;}
        double next=Math.max(-105,Math.min(105,requested));
        double mapped=PreparedTurretAim.pulse(next);
        if(!Double.isFinite(mapped)) {supported=false;return;}
        if(supported && Math.abs(next-goal)<=.25)return;
        double travel=Math.abs(mapped-pulse);
        goal=next;finalPulse=mapped;supported=true;
        // Clockwise commands use one final pulse. A reversal must approach
        // clockwise again to preserve the calibration's backlash direction.
        if(mapped<pulse-.25) {
            pulse=Math.max(-105,mapped-10);phase=Phase.BACKOFF;deadline=now+900;
        } else {
            pulse=mapped;phase=Phase.SETTLE;
            deadline=now+Math.max(750,120+(long)(travel*3.4));
        }
    }

    void update(long now) {
        if(now<deadline)return;
        switch(phase) {
            case HOME_BACKOFF:
                pulse=0;phase=Phase.HOME_CENTER;deadline=now+1200;break;
            case HOME_CENTER:
                homed=supported=true;goal=pulse=finalPulse=0;phase=Phase.HOLD;break;
            case BACKOFF:
                pulse=finalPulse;phase=Phase.SETTLE;deadline=now+750;break;
            case SETTLE: phase=Phase.HOLD;break;
            default: break;
        }
    }
    boolean ready() {return homed && supported && phase==Phase.HOLD;}
    boolean homed() {return homed;}
    double goal() {return goal;}
    double pulse() {return pulse;}
    String status() {return !supported&&homed?"MODEL OUT OF RANGE":phase.name();}
}
