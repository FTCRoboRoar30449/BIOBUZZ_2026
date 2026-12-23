package org.firstinspires.ftc.teamcode.robot;

/** One A press. Observations are independent of inventory and automatic exit estimates. */
final class PracticeVolley {
    static final class Lane {
        final int initial;
        int estimated, launched, scored;
        boolean confirmed;
        double firstV=Double.NaN, firstRPM=Double.NaN, low=Double.NaN, high=Double.NaN, drop;
        long feedMs;
        private boolean feeding;
        private double peak=Double.NaN;
        Lane(int count) { initial=count; }
        void sample(long dt, boolean powered, double rpm, double volts, int exits) {
            estimated=Math.max(estimated,exits);
            if (feeding) feedMs+=dt;
            if (powered && !feeding) peak=rpm;
            if (powered || feeding) {
                if (Double.isNaN(firstRPM)) { firstRPM=rpm; firstV=volts; }
                low=Double.isNaN(low)?rpm:Math.min(low,rpm);
                high=Double.isNaN(high)?rpm:Math.max(high,rpm);
                peak=Math.max(peak,rpm);
                drop=Math.max(drop,peak-rpm);
            }
            feeding=powered;
        }
    }
    final Lane[] lanes;
    final int number;
    final long start;
    final double x,y,yaw,startV;
    double minimum;
    int selected;
    boolean dual;
    long elapsed;
    String reason;

    PracticeVolley(int number,long now,double x,double y,double yaw,double volts,int pollen,int nectar) {
        this.number=number; start=now; this.x=x; this.y=y; this.yaw=yaw;
        minimum=startV=volts;
        lanes=new Lane[]{new Lane(pollen),new Lane(nectar)};
        selected=pollen>0?0:1;
    }

    void sample(long now,double volts,int feed,double p,double n,int pe,int ne) {
        if (Double.isFinite(volts) && volts>0 && (!Double.isFinite(minimum)||volts<minimum)) minimum=volts;
        long dt=Math.max(0,now-start-elapsed);
        elapsed=now-start;
        lanes[0].sample(dt,(feed&1)!=0,p,volts,pe);
        lanes[1].sample(dt,(feed&2)!=0,n,volts,ne);
        dual |= feed==3;
    }

    void end(long now,String why) {
        if (reason!=null) return;
        reason=why;
        for (Lane l:lanes) {
            if (l.feeding) l.feedMs+=Math.max(0,now-start-elapsed);
            l.launched=Math.min(l.initial,l.estimated);
        }
        elapsed=now-start;
    }

    boolean pending() {
        for (Lane l:lanes) if (l.initial>0 && !l.confirmed) return true;
        return false;
    }

    boolean edit(int launches,int hits) {
        Lane l=lanes[selected];
        int count=l.launched+launches, made=l.scored+hits;
        if (reason==null || l.confirmed || l.initial==0 || count<0 || count>(selected==0?4:3)
                || count+lanes[1-selected].launched>4 || made<0 || made>count) return false;
        l.launched=count; l.scored=made;
        return true;
    }

    String result(int i) {
        Lane l=lanes[i];
        return number+","+(i==0?"POLLEN":"NECTAR")+","+(l.confirmed?"CONFIRMED":"PENDING")
                +","+reason+","+l.initial+","+l.estimated+","
                +(l.confirmed?Integer.toString(l.launched):"")+","+(l.confirmed?Integer.toString(l.scored):"")
                +","+x+","+y+","+yaw+","+startV+","+l.firstV+","+minimum+","+(startV-minimum)
                +","+l.firstRPM+","+l.low+","+l.high+","+(Double.isNaN(l.firstRPM)?Double.NaN:l.drop)
                +","+l.feedMs+","+elapsed+","+dual;
    }
}
