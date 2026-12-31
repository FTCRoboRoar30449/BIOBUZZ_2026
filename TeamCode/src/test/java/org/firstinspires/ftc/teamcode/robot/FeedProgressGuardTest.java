package org.firstinspires.ftc.teamcode.robot;

public final class FeedProgressGuardTest {
    public static void main(String[] args) {
        for(int lane:new int[]{1,2,3}) {
            FeedProgressGuard g=new FeedProgressGuard();g.reset();
            for(int ms=0;ms<900;ms+=50)
                assert g.sample(ms,lane,3,1,true,true,ms,250)==FeedProgressGuard.Action.NONE;
            assert g.sample(900,lane,3,1,true,true,900,250)==FeedProgressGuard.Action.RELOAD;
            assert g.sequence()==1;
            g.sample(1500,lane,3,1,false,false,300,250); // reverse/load gap rebases
            for(int ms=1550;ms<2400;ms+=50)
                assert g.sample(ms,lane,3,1,true,true,ms-1200,250)==FeedProgressGuard.Action.NONE;
            assert g.sample(2400,lane,3,1,true,true,1200,250)==FeedProgressGuard.Action.STOP;
            g.reset();assert g.sequence()==0;
            for(int ms=0;ms<3000;ms+=50) {
                int exits=ms/400;
                assert g.sample(ms,lane,exits,4,true,true,ms,250)==FeedProgressGuard.Action.NONE;
            }
        }
        for(int scenario=0;scenario<6;scenario++) {
            FeedProgressGuard g=new FeedProgressGuard();
            for(int ms=0;ms<3000;ms+=50)
                assert g.sample(ms,scenario==0?0:1,0,scenario==1?0:1,scenario!=2,scenario!=3,
                        scenario==4?-ms:scenario==5?20:ms,250)==FeedProgressGuard.Action.NONE;
        }
        System.out.println("Feed recovery: forward/no-exit evidence, one retry per lane or mixed feed, progress reset, empty/paused/unready/reverse/stall rejection PASS");
    }
}
