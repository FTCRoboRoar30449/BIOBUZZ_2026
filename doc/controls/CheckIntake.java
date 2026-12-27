package org.firstinspires.ftc.teamcode.robot;

/** Run with -ea. Uses the same sensor polling gates as MechController. */
public class CheckIntake {
    final IntakeController c = new IntakeController();
    int pollen, nectar, route, alliance = 2, ticks;
    boolean held = true;
    double pl = 60, pr = 60, nl = 60, nr = 60;
    void sample(long ms, int mm, int color) {
        if (held && pollen + nectar < 4) c.distances(mm, 28, 50, 55);
        else color = 0;
        int edges = c.needsBed() ? c.bedEdges(pl,pr,nl,nr,40) : 0;
        int event = c.update(ms,held,color,alliance,route,pollen,nectar,edges,ticks,1000);
        if (event == 1) pollen++;
        else if (event != 0) nectar++;
        assert pollen + nectar <= 4 && nectar <= 3;
    }
    void ball(int color) {
        sample(0,60,0);
        assert c.roller == 1 && c.belt == 0 && c.wheels == 0;
        sample(10,49,color);
        assert c.roller == 0 && c.belt == 1 && c.wheels == -.2;
        sample(109,40,color);
        assert c.roller == 0;
        sample(110,40,color);
    }
    void reject() {
        assert c.roller == -.6 && c.belt == 0 && c.wheels == 0 && c.bedsUp;
    }
    static void shotRouteCycle() {
        IntakeController c = new IntakeController();
        c.useSharedEntrance();
        assert c.rightTrigger(50)==50 && c.rightRelease(55)==55;
        c.distances(49,28,50,55);
        assert !c.leftArmed() && !c.rightArmed() && !c.active();
        c.distances(50,50,50,55);
        assert c.leftArmed() && c.rightArmed() && !c.active();
        c.distances(60,49,50,55);
        assert c.active() && c.crossingPending();
        assert c.update(0,true,1,2,0,0,0,0,0,1000)==0;
        assert c.roller==0 && c.belt==1 && c.wheels==-.2;
        int edge=c.bedEdges(46,46,46,46,40);
        assert c.update(100,true,1,2,0,0,0,edge,0,1000)==0;
        c.distances(60,54,50,55);
        assert c.active();
        c.distances(60,55,50,55);
        assert !c.active();
        assert c.update(110,true,0,2,0,0,0,c.bedEdges(39,60,60,60,40),0,1000)==1;
        assert c.busy() && c.belt==1 && c.bedsUp;
        assert c.update(159,false,0,2,0,1,0,0,0,1000)==0;
        assert c.belt==1 && c.roller==0 && c.bedsUp;
        assert c.update(160,false,0,2,0,1,0,0,0,1000)==0;
        assert c.belt==-1 && c.wheels==-.2 && !c.bedsUp;
        c.update(559,false,0,2,0,1,0,0,-100,1000);
        assert c.belt==-1;
        c.update(560,false,0,2,0,1,0,0,-100,1000);
        assert c.belt==1 && c.bedsUp && c.wheels==0;
        c.update(600,false,0,2,0,1,0,0,149,1000);
        assert c.busy();
        c.update(620,false,0,2,0,1,0,0,150,1000);
        assert !c.busy() && c.belt==0;
        assert new IntakeController().rightTrigger(50)==20;
        System.out.println("Shot Route shared thresholds, vote, Pollen count, reversal and 250-tick index passed");
    }
    static void fastShotRouteCrossing() {
        // Route 1797967293623, after shot 2. Right ramp never armed.
        CheckIntake a = new CheckIntake();
        a.c.useSharedEntrance();
        a.sample(646372,98,0);
        a.sample(646466,25,1);
        a.pl=71; a.pr=79;
        a.sample(646534,25,1);
        assert a.c.waiting() && a.pollen == 0;
        a.sample(646594,77,0);
        assert a.c.busy() && !a.c.waiting() && a.pollen == 0;
        a.pl=40; a.pr=64;
        a.sample(646914,92,0);
        assert a.pollen == 0;
        a.pr=26;
        a.sample(647002,89,0);
        a.pl=10; a.pr=7;
        a.sample(647065,95,0);
        assert a.pollen == 1 && a.nectar == 0 && !a.c.bedsUp;

        for (int second : new int[]{0,1,2}) {
            a = new CheckIntake();
            a.c.useSharedEntrance();
            a.sample(0,90,0);
            a.sample(10,25,1);
            a.sample(55,25,second);
            a.sample(80,77,0);
            assert a.c.waiting();
            a.sample(110,80,0);
            assert a.c.busy() == (second == 1);
            a.pl=20;
            a.sample(300,80,0);
            assert a.pollen == (second == 1 ? 1 : 0) && a.nectar == 0;
        }
        a = new CheckIntake();
        a.c.useSharedEntrance();
        a.sample(0,90,0);
        a.sample(10,25,1);
        a.sample(50,25,1);
        a.sample(70,80,0);
        a.sample(90,25,2);
        a.sample(200,80,0);
        assert a.c.waiting() && !a.c.gateOpen(200) && a.pollen == 0;
        System.out.println("Fast Shot Route replay, early clear, ties and separate crossings passed");
    }
    public static void main(String[] args) {
        fastShotRouteCrossing();
        shotRouteCycle();
        IntakeController right = new IntakeController();
        right.distances(70, 15, 50, 55);
        assert !right.rightArmed() && !right.crossingPending();
        right.distances(70, 28, 50, 55);
        assert right.rightArmed() && !right.crossingPending();
        right.distances(70, 20, 50, 55);
        assert !right.active();
        right.distances(70, 19, 50, 55);
        assert right.active() && right.crossingPending();
        right.distances(70, 24, 50, 55);
        assert right.active();
        right.distances(70, 25, 50, 55);
        assert !right.active();
        CheckIntake a = new CheckIntake();
        a.sample(0,40,1);
        assert a.c.roller == 1 && a.pollen == 0;
        a.sample(1,60,0);
        // Recorded Red TeleOp: Blue at 23 mm, Pollen 54 ms later, clear at 91 ms.
        a.sample(10,23,3);
        a.sample(64,23,1);
        a.sample(101,61,0);
        a.sample(115,65,0);
        assert a.c.rejected == 0 && a.c.waiting() && a.c.roller == 0;
        a.sample(125,25,3);
        a.sample(225,25,1);
        assert a.c.waiting() && a.c.rejected == 0;
        a.sample(230,25,3);
        a.sample(280,25,1);
        a.sample(330,25,1);
        assert a.c.roller == 1 && a.pollen == 0 && !a.c.gateOpen(330);
        a.sample(350,60,0);
        a.sample(370,23,3);
        assert a.c.roller == 1 && !a.c.crossingPending();
        a.sample(12000,23,3);
        assert a.pollen == 0 && a.nectar == 0 && a.c.belt == 1;
        a.held = false;
        a.pl = 39;
        a.sample(12010,60,0);
        a.sample(12059,60,0);
        assert a.pollen == 1 && a.c.roller == 0 && a.c.belt == 1 && a.c.bedsUp;
        a.sample(12060,60,0);
        assert !a.c.bedsUp && a.c.belt == -1 && a.c.wheels == -.2;
        a.sample(12459,60,0);
        assert a.c.belt == -1;
        a.ticks=-100;
        a.sample(12460,60,0);
        assert a.c.belt == 1 && a.c.wheels == 0 && a.c.bedsUp;
        a.ticks=149;
        a.sample(13000,60,0);
        assert a.c.busy();
        a.ticks=150;
        a.sample(13001,60,0);
        assert !a.c.busy() && a.pollen == 1 && a.c.belt == 0;

        a = new CheckIntake();
        a.pl = 20;
        a.ball(2);
        assert a.nectar == 0 && a.c.gateOpen(110);
        a.sample(115,60,0);
        a.pl = 45; a.sample(116,60,0);
        a.pl = 30; a.sample(117,60,0);
        assert a.nectar + a.pollen == 0;
        a.pl = 46; a.sample(118,60,0);
        a.pl = 40; a.sample(119,60,0);
        assert a.pollen == 0;
        a.pl = 39; a.sample(120,60,0);
        assert a.pollen == 1 && a.nectar == 0;
        a.sample(130,30,1);
        a.sample(170,30,1);
        a.sample(230,30,1);
        assert a.c.roller == 0 && a.c.belt == -1 && a.c.gateOpen(230);
        a.sample(570,30,1);
        a.ticks=250;
        a.sample(580,30,1);
        a.sample(1109,30,1);
        assert a.c.roller == 0 && a.c.gateOpen(1109);
        a.sample(1110,30,1);
        a.sample(1111,30,1);
        assert a.c.roller == 1 && !a.c.gateOpen(1111) && a.pollen == 1;
        a.sample(1112,60,0);
        assert a.pollen == 1;
        a.nr=22; a.sample(1113,60,0);
        assert a.nectar == 1;
        a.c.cancel();
        assert !a.c.busy() && a.c.belt == 0 && a.c.wheels == 0 && a.c.bedsUp;

        for(int color : new int[]{1,2}) {
            a = new CheckIntake();
            a.pollen=3;
            a.ball(color);
            a.sample(450,60,0);
            assert a.c.roller == 1 && a.pollen == 3 && a.nectar == 0;
            a.pr=22; a.nl=20;
            a.sample(500,60,0);
            assert a.c.roller == 0 && a.pollen == (color == 1 ? 4 : 3) && a.pollen+a.nectar == 4;
            a.sample(550,60,0);
            assert a.c.belt == -1;
            a.sample(950,60,0);
            assert a.c.belt == 0 && a.c.bedsUp && a.c.roller == 0;
            a.sample(1110,60,0);
            assert !a.c.busy();
        }
        a = new CheckIntake();
        a.nectar=2;
        a.ball(1);
        a.nl=22; a.sample(120,60,0);
        assert a.nectar == 3 && a.pollen == 0;
        a.sample(170,60,0);
        a.sample(570,60,0);
        assert !a.c.busy() && a.c.belt == 0 && a.c.roller == 1;
        for(int i=0;i<5;i++) {
            a = new CheckIntake();
            if (i==0) a.alliance=3;
            if (i==1 || i==4) a.nectar=3;
            if (i==2) a.route=1;
            if (i==3) a.route=2;
            a.ball(i>=3 ? 1 : 2);
            int start=110;
            if(i==4) {
                assert a.c.roller == 1;
                a.nr=30; a.sample(120,60,0);
                start=120;
            }
            a.reject();
            a.sample(start+699,60,0);
            a.reject();
            a.sample(start+700,60,0);
            assert a.c.roller == 1 && a.c.rejected == 1;
            assert a.pollen==0 && a.nectar==(i==1 || i==4 ? 3 : 0);
        }
        System.out.println("Vote, log replay, fresh bed edges, queue, capacities, reversal and rejection passed");
    }
}
