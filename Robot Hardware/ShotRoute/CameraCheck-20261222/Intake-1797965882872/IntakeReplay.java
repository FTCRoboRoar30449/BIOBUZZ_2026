package org.firstinspires.ftc.teamcode.robot;
public final class IntakeReplay {
    public static void main(String[] args) throws Exception {
        for (int side=0;side<2;side++) for(int color=1;color<=3;color++) for(int initial:new int[]{28,50,60}) {
            IntakeController c = new IntakeController();
            if(args[0].equals("New")) IntakeController.class.getDeclaredMethod("useSharedEntrance").invoke(c);
            int p=0,n=0;
            for(int t=0;t<=1450;t+=25) {
                boolean hold=t<400;
                int mm=t==0?initial:t<200?35:t==200?54:60;
                if(hold)c.distances(side==0?mm:60,side==0?60:mm,50,55);
                int d=t>=300&&t<=350?39:60;
                int events=c.needsBed()?c.bedEdges(color==1?d:60,60,color==2?d:60,60,40):0;
                int vote=t>0&&t<200?color:0;
                int confirmed=c.update(t,hold,vote,2,0,p,n,events,t,1000);
                if(confirmed==1)p++;else if(confirmed>0)n++;
                System.out.println(side+","+color+","+initial+","+t+","+c.status()+","+c.leftArmed()+","+c.rightArmed()+","+c.active()+","+p+","+n+","+c.roller+","+c.belt+","+c.wheels+","+c.bedsUp+","+c.gateOpen(t));
            }
        }
    }
}
