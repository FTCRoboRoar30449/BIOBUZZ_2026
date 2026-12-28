package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.nio.file.Files;

/** Replays of the Dec 23 adaptive teleop incidents. Run with -ea. */
public final class AdaptiveRecoveryTest {
    private static IntakeController start(boolean adaptive) {
        IntakeController c=new IntakeController();
        if (adaptive) c.enablePractice(200,250);
        c.distances(100,100,50,55);
        c.distances(20,100,50,55);
        return c;
    }
    private static int step(IntakeController c,long ms,int color,int edge) {
        c.recoverSeek(ms,false,color);
        return c.update(ms,true,color,2,0,0,0,edge,0,500);
    }
    private static int sample(IntakeController c,int ms,double l,double r,double pl,double pr,int color) {
        c.distances(l,r,50,55);
        int edges=c.bedEdges(pl,pr,34.8,66,40);
        c.recoverSeek(ms,false,color);
        return c.update(ms,true,color,2,0,1,0,edges,0,500);
    }
    private static void indexPulse() {
        // 1798075295235. Recorded decision times and encoder positions.
        // Other cases keep an actual or ambiguous next crossing pending.
        for (int variant=0;variant<8;variant++) {
            IntakeController c=new IntakeController();
            c.enablePractice(200,250);
            sample(c,7546,68,34,68,87,0);
            sample(c,7644,68,16,70,89,0);
            sample(c,7746,22,16,70,93,1);
            assert sample(c,7815,82,34,9.7,6.4,0)==1;
            for(int ms:new int[]{7881,8049,8508,8690,8978}) {
                c.distances(72,34,50,55);
                assert c.update(ms,true,0,2,0,1,0,0,-418,500)==0;
            }
            assert c.positionIndex() && c.indexTarget()==-218;
            boolean ignored=false;
            int[] times={9089,9163,9212,9268,9324,9393,9465};
            int[] ticks={-244,-225,-223,-219,-218,-221,-224};
            for (int j=0;j<times.length;j++) {
                double left=j==0 ? (variant==1 ? 21 : 42.79) : (variant==2 && j==1 ? 44 : 71);
                c.distances(left,variant==3 && j==0?17:33.65,50,55);
                int edges=c.bedEdges(variant==4 && j==1?10:54,
                        variant==5 && j==0?Double.NaN:59,33,65,40);
                int color=j==0 && variant>=6 ? variant-5 : 0;
                assert c.update(times[j],true,color,2,0,1,0,edges,ticks[j],500)==0;
                ignored|=c.practiceEvent.equals("INDEX_ENTRANCE_CLEARED");
                assert !c.practiceFault;
            }
            assert !ignored : variant;
            assert c.crossingPending()==(variant>=6) : variant;
            if (variant==0) {
                assert c.status().equals("WAITING_FOR_BALL") && c.belt==0 && c.wheels==0 && c.roller==1;
                assert c.practiceEvent.equals("POLLEN_INDEX_TICKS_194");
                // A real subsequent Pollen still has to enter and reach the bed.
                assert sample(c,9600,22,34,70,86,1)==0;
                assert sample(c,9750,78,34,9,8,0)==1;
            }
        }
    }
    private static void shortNectarRoute() {
        for(int variant=0;variant<6;variant++) {
            IntakeController c=new IntakeController(); c.enablePractice(200,250);
            c.distances(79,35,50,55); c.bedEdges(66,87,48,68,40);
            c.distances(11.26,34.12,50,55);
            int edges=c.bedEdges(65.8,80.8,47.7,70.5,40);
            int color=variant==1?0:variant==2?3:2;
            int n=variant==3?3:0, p=variant==3?0:2, route=variant==4?1:0;
            assert c.update(43197,true,color,2,route,p,n,edges,116,500)==0;
            boolean permitted=variant==0 || variant==5;
            assert c.gateOpen(43198)==permitted : "gate case "+variant;
            c.distances(32.15,24.49,50,55);
            edges=c.bedEdges(65.3,82.6,49.6,70.5,40);
            assert c.update(43287,true,variant==5?1:0,2,route,p,n,edges,116,500)==0;
            c.distances(64.25,32.56,50,55);
            edges=c.bedEdges(68.6,90.7,47.7,68.1,40);
            assert c.update(43387,true,0,2,route,p,n,edges,219,500)==0;
            if(variant==0) {
                assert c.status().equals("NECTAR pending") && c.gateOpen(43387);
                c.distances(64,33,50,55);
                edges=c.bedEdges(69,91,10,9,40);
                assert c.update(43500,true,0,2,route,p,n,edges,400,500)==2;
                assert !c.practiceFault;
            } else assert !c.status().equals("NECTAR pending");
        }
    }
    private static void pairedLaneRecovery() {
        for(int lane=1;lane<=2;lane++) for(int variant=0;variant<7;variant++) {
            IntakeController c=new IntakeController(); c.enablePractice(200,250);
            c.distances(80,35,50,55); c.bedEdges(70,85,50,65,40);
            int[] times={16426,16491,16654,16736,16793,16872,16938,16991,17059,17112};
            double[][] bed={{67,6},{6,6},{54,21},{54,73},{48,20},{8,20},{8,6},{12,6},{13,6},{13,6}};
            int confirmed=0;
            for(int i=0;i<times.length;i++) {
                c.distances(i==0?32:79,i==0?30:35,50,55);
                double l=bed[i][0], r=bed[i][1];
                if(variant==2) {l=70;r=85;}
                if(variant==3 && i>=6) l=Double.NaN;
                if(variant==4 && i==8) l=70;
                int e=c.bedEdges(lane==1?l:70,lane==1?r:85,lane==2?l:49,lane==2?r:67,40);
                int color=i==0?(variant==1?0:lane):0;
                int n=c.update(times[i],true,color,2,variant==5?(lane==1?2:1):0,
                        lane==1?2:0,lane==2?(variant==6?3:1):0,e,1241,500);
                confirmed+=n;
            }
            assert confirmed==(variant==0 || (variant==6 && lane==1) || (lane==2 && (variant==3 || variant==4))?lane:0):"pair lane/variant "+lane+"/"+variant;
            if(variant==0 && lane==1) assert (c.status().equals("RELEASE") || c.status().equals("REVERSE"))
                    && c.belt<=0 && !c.bedsUp;
        }
    }
    private static void secondBall() {
        // Session 1798062331867. The entrance was blocked for just one poll.
        IntakeController c=start(true);
        c.togglePracticePollenTicks(); // replay the original 250-tick setting
        assert sample(c,114267,21.4,33.4,68.1,80.8,0)==0;
        assert sample(c,114328,88.5,28,51,90.7,0)==0;
        assert sample(c,114387,83.5,33.8,51,6.4,0)==0;
        assert sample(c,114439,83.5,34,6.4,30.2,0)==1;
        assert c.practiceEvent.equals("POLLEN_BED_PAIR_NO_VOTE");
        assert c.status().equals("DELAY");
        assert sample(c,114490,80.8,34,6.4,30.2,0)==0 && c.belt==0;
        assert !c.bedsUp && c.wheels==-.20 && c.status().equals("RELEASE");
        assert c.update(114639,false,0,2,0,2,0,0,0,500)==0 && c.belt==0;
        // Even after RB release, finish the accepted storage movement.
        for (int ms:new int[]{114640,114696,114748,114803,114877,115039}) {
            assert c.update(ms,false,0,2,0,2,0,0,0,500)==0;
            assert !c.bedsUp && c.wheels==-.20 && c.belt==-1 && c.roller==0;
        }
        assert c.update(115040,false,0,2,0,2,0,0,149,500)==0 && c.status().equals("REENGAGE");
        assert c.bedsUp && c.wheels==0 && c.belt==0;
        // Session 1798063703775. Reverse coasted from 149 to 104 ticks.
        assert c.update(115189,false,0,2,0,2,0,0,104,500)==0 && c.belt==0;
        assert c.update(115190,false,0,2,0,2,0,0,104,500)==0 && c.positionIndex();
        assert c.indexTarget()==354 && c.belt==.5 && c.bedsUp && c.wheels==0;
        assert c.update(115400,false,0,2,0,2,0,0,338,500)==0 && c.positionIndex();
        assert c.update(115496,false,0,2,0,2,0,0,349,500)==0 && c.positionIndex();
        assert c.update(115540,false,0,2,0,2,0,0,352,500)==0 && c.checkPlacement();
        assert c.belt==0 && !c.positionIndex() && c.busy();
        assert c.update(115690,false,0,2,0,2,0,0,356,500)==0 && !c.busy();
        assert c.practiceEvent.equals("POLLEN_INDEX_TICKS_252");
        assert c.bedsUp && c.belt==0 && c.wheels==0;
        step(c,115710,0,0);
        assert !c.practiceFault && c.roller==1;
        // Repeated events on one sensor, opposing color, simultaneous
        // lane activity, stale edges and pre-blocked beds cannot qualify.
        for (int i=0;i<5;i++) {
            c=start(true);
            sample(c,0,21,33,i==4?6:68,80,i==1?2:0);
            sample(c,50,85,33,i==4?6:68,6,0);
            if (i==2) c.bedEdges(68,6,34,9,40);
            if (i==0) c.bedEdges(68,75,34,66,40);
            assert sample(c,i==3?215:100,85,33,i==0?68:6,6,0)==0 : "negative second ball "+i;
            if(i==1) {
                assert c.practiceFault && c.practiceEvent.equals("BED_LANE_MISMATCH");
                continue;
            }
            assert sample(c,260,85,33,70,80,0)==0 && c.practiceEvent.equals("WAIT_BED_STOPPED");
            assert c.busy() && c.roller==0 && c.belt==0 && c.wheels==0;
            assert sample(c,660,85,33,70,80,0)==0 && !c.practiceFault;
            assert c.status().equals("RETRY_REVERSE") && c.roller<0 && c.belt==0;
            assert c.practiceEvent.equals("INTAKE_RETRY_UNKNOWN_BED_UNCONFIRMED");
        }
    }
    private static void occupiedBed() {
        // Session 1798063304655. Ball one left both Pollen sensors covered.
        // Ball two provided one color sample and a fresh right crossing.
        IntakeController c=new IntakeController();
        c.enablePractice(200,250);
        c.togglePracticePollenTicks(); // replay the original 250-tick setting
        c.distances(90,34,50,55);
        assert sample(c,7037,90.7,13.1,6.4,6.4,0)==0;
        assert sample(c,7120,30.3,34,6.4,6.4,1)==0;
        assert sample(c,7188,87.4,34.2,6.4,24.9,0)==0;
        assert sample(c,7249,81.7,34.2,25.8,24.9,0)==0;
        assert sample(c,7302,80.8,33.7,19.1,58.3,0)==0;
        assert sample(c,7379,80.8,33.8,19.1,15.1,0)==1;
        assert c.practiceEvent.equals("POLLEN_LOADED_BED_EDGE") && c.status().equals("DELAY");
        assert c.update(7479,true,0,2,0,2,0,0,866,500)==0;
        assert !c.bedsUp && c.belt==0 && c.wheels==-.20;
        assert c.update(7629,true,0,2,0,2,0,0,866,500)==0;
        assert !c.bedsUp && c.belt==-1 && c.wheels==-.20;
        assert c.update(7878,false,0,2,0,2,0,0,302,500)==0 && !c.bedsUp;
        assert c.update(8029,false,0,2,0,2,0,0,301,500)==0 && c.bedsUp && c.belt==0 && c.wheels==0;
        assert c.update(8179,false,0,2,0,2,0,0,280,500)==0 && c.indexTarget()==530 && c.positionIndex();
        assert c.update(8579,false,0,2,0,2,0,0,530,500)==0 && c.checkPlacement() && c.belt==0;
        assert c.update(8729,false,0,2,0,2,0,0,530,500)==0 && !c.busy();

        // Left crossing after 200 ms, then negative controls for stale,
        // missing, invalid, conflicting, wrong route and empty inventory.
        for (int i=0;i<=9;i++) {
            c=start(true);
            sample(c,0,22,34,i==1?65:6,6,i==2?0:1);
            sample(c,50,85,34,6,6,i==3?2:0);
            assert sample(c,270,85,34,i==4?30:70,6,0)==0;
            c.distances(85,34,50,55);
            int edges=c.bedEdges(10,i==5?Double.NaN:i==6?60:6,35,i==7?8:65,40);
            int result=c.update(330,true,0,2,i==8?2:0,i==9?0:1,0,edges,0,500);
            assert result==(i==0?1:0) : "loaded bed case "+i;
        }
    }
    private static int emptyBed(IntakeController c,int ms,double l,double pl,double pr,int color) {
        c.distances(l,33,50,55);
        int edges=c.bedEdges(pl,pr,35,66,40);
        return c.update(ms,true,color,2,0,0,0,edges,0,500);
    }
    private static void pairedEntrance() {
        // Session 1798064793096. Earlier READY samples had similar left
        // distances but the right side stayed above 33 mm.
        for (boolean practice:new boolean[]{false,true}) {
            IntakeController c=new IntakeController();
            if (practice) c.enablePractice(200,250);
            c.distances(60.5,32.7,50,55);
            assert !c.active(); // no clear baseline
            c.distances(89.5,34.1,50,55);
            c.distances(57.9,33.9,50,55);
            assert !c.active();
            c.distances(80,31.5,50,55);
            assert !c.active();
            c.distances(77.5,33.3,50,55);
            c.distances(60.5,32.7,50,55);
            assert c.active()==practice;
            assert c.leftColorLimit(50)==(practice?65:50);
            assert step(c,3915,0,0)==0;
            if (!practice) {
                assert c.belt==0 && c.episodes==0;
                continue;
            }
            assert c.practiceEvent.equals("ENTRANCE_WAIT_COLOR") && c.needsBed() && c.belt==0;
            c.bedEdges(68,88,35,66,40);
            c.distances(60.5,32.7,50,55);
            assert step(c,3953,1,0)==0;
            c.distances(59.6,31.5,50,55);
            assert step(c,3994,0,0)==0;
            c.distances(59.6,31.5,50,55);
            assert step(c,4069,0,0)==0 && c.episodes==1;
            c.distances(85.4,34.2,50,55);
            assert step(c,4113,0,0)==0 && !c.active() && c.leftColorLimit(50)==50;
            // Bed readings were absent in this log. Simulate a fresh pair.
            assert emptyBed(c,4190,85,6,6,0)==1;
            assert c.status().equals("DELAY");
            assert step(c,4240,0,0)==0 && !c.bedsUp && c.belt==0;
            assert step(c,4390,0,0)==0 && !c.bedsUp && c.belt==-1;
            c.cancel();
            c.distances(60,31,50,55);
            assert !c.active();
        }
        IntakeController c=new IntakeController();
        c.enablePractice(200,250);
        c.distances(85,34,50,55);
        c.distances(60,32,50,55);
        assert step(c,0,0,0)==0;
        c.distances(85,34,50,55);
        assert step(c,150,0,0)==0 && step(c,350,0,0)==0;
        assert step(c,750,0,0)==0 && !c.practiceFault && c.bedsUp && c.belt==0;
    }
    private static void lateBed() {
        for (int i=0;i<6;i++) {
            IntakeController c=start(true);
            // Actual first pickup through the last bed reading of session 1798064282492.
            assert emptyBed(c,2705,17.4,68.6,88.5,1)==0;
            assert emptyBed(c,2841,86.4,67.5,85.4,0)==0;
            assert emptyBed(c,2905,87.4,65.3,76.7,0)==0;
            assert emptyBed(c,2973,90.7,50.7,49.6,0)==0;
            assert emptyBed(c,3050,90.7,50.7,49.6,0)==0;
            assert c.needsBed() && c.status().equals("VERIFY_BED");
            assert c.roller==0 && c.belt==0 && c.wheels==0 && c.bedsUp;
            // The old build stopped sampling here. Test possible continuations.
            if (i==0) {
                assert emptyBed(c,3110,87,32,49,0)==0;
                assert emptyBed(c,3170,87,6.4,6.4,0)==1;
                assert c.practiceEvent.equals("LATE_POLLEN_BED_PAIR_NO_VOTE");
                assert c.status().equals("RELEASE") && c.belt==0 && !c.bedsUp;
                assert c.update(3320,false,0,2,0,1,0,0,528,500)==0;
                assert c.belt==-1 && c.wheels==-.20 && !c.bedsUp;
                continue;
            }
            if (i==1) assert emptyBed(c,3110,87,49,32,0)==0;
            if (i==2) assert emptyBed(c,3110,17,6,6,1)==0;
            if (i==3) assert c.update(3110,false,0,2,0,0,0,0,0,500)==0;
            if (i==4) assert emptyBed(c,3451,87,6,6,0)==0;
            if (i==5) assert emptyBed(c,3110,87,6,6,2)==0;
            if (i==1 || i==5) assert emptyBed(c,3450,87,49,32,0)==0;
            if (i==3) {
                assert c.practiceFault && c.practiceEvent.equals("BED_UNCONFIRMED");
                assert !c.busy() && c.roller==0;
            } else {
                assert !c.practiceFault && c.practiceEvent.equals("INTAKE_RETRY_POLLEN_BED_UNCONFIRMED")
                        : "late bed variant="+i+" status="+c.status()+" event="+c.practiceEvent;
                assert c.status().equals("RETRY_REVERSE") && c.roller<0;
            }
            assert c.bedsUp && c.belt==0 && c.wheels==0;
        }
    }
    private static void intake() {
        IntakeController c=start(false);
        assert c.stopForVote();
        step(c,0,0,0);
        assert c.roller==0;
        c=start(true);
        assert !c.stopForVote();
        step(c,0,1,0);
        assert c.roller==1;
        step(c,160,0,0);
        assert c.roller==1;
        step(c,450,0,0);
        assert c.roller==1;
        step(c,600,0,0);
        assert c.roller==1;
        step(c,1200,0,0);
        assert !c.practiceFault && c.practiceEvent.equals("INTAKE_RETRY_POLLEN_COLOR_TIMEOUT")
                && c.status().equals("RETRY_REVERSE") && c.roller<0 && c.belt==0 && c.wheels==0;
        c=start(true);
        step(c,48334,1,0);
        c.distances(100,100,50,55);
        step(c,48488,0,0);
        step(c,48687,0,0);
        assert c.waiting();
        step(c,48688,0,0);
        assert c.waiting() && c.busy() && c.roller==0 && c.belt==0 && c.unread==0;
        step(c,49088,0,0);
        assert !c.practiceFault && c.status().equals("RETRY_REVERSE")
                && c.roller<0 && c.belt==0 && c.unread==1;
        c=start(true);
        c.distances(100,100,50,55);
        c.distances(20,100,50,55);
        step(c,49100,1,0);
        step(c,49150,1,0);
        c.distances(100,100,50,55);
        step(c,49205,0,0);
        assert c.status().equals("POLLEN pending");
        assert c.update(51205,false,0,2,0,0,0,0,0,500)==0;
        assert c.practiceFault && c.practiceEvent.equals("BED_TIMEOUT") && !c.busy() && c.belt==0;
        c=start(true);
        step(c,0,1,0);
        step(c,110,1,0);
        assert step(c,310,0,1)==1;
        step(c,360,0,0);
        assert c.belt==0 && !c.bedsUp;
        step(c,510,0,0);
        assert c.belt==-1;
        step(c,910,0,0);
        assert c.belt==0 && c.bedsUp;
        step(c,1060,0,0);
        assert c.positionIndex();
        step(c,2560,0,0);
        assert c.practiceFault && c.practiceEvent.equals("INDEX_TIMEOUT") && c.belt==0 && !c.positionIndex();
        c=start(true);
        step(c,0,1,0);
        step(c,110,1,0);
        assert c.update(310,true,0,2,0,3,0,1,0,500)==1;
        for (int ms:new int[]{360,510,910,1060}) {
            assert c.update(ms,true,0,2,0,4,0,0,0,500)==0;
            assert c.roller==0 && c.belt<=0 && !c.positionIndex();
        }
        assert !c.busy() && c.bedsUp && c.belt==0 && c.wheels==0;
        c=start(true);
        step(c,0,2,0);
        step(c,110,2,0);
        assert step(c,310,0,2)==2;
        step(c,360,0,0);
        assert c.belt==-1;
        step(c,760,0,0);
        assert c.belt==1 && !c.positionIndex();
    }
    private static void shortIndex() {
        IntakeController c=start(true);
        assert c.practicePollenTicks()==200;
        c.togglePracticePollenTicks();
        assert c.practicePollenTicks()==250;
        assert start(true).practicePollenTicks()==200;
        c.togglePracticePollenTicks();
        c.enablePractice(200,250); // Recorded replay keeps its original profile.
        c.cancel();
        c.distances(90,34,50,55);
        c.distances(22,34,50,55);
        step(c,0,1,0);
        step(c,110,1,0);
        assert c.update(310,true,0,2,0,1,0,1,175,500)==1;
        c.togglePracticePollenTicks(); // no change while storing
        for (int ms:new int[]{360,510,910,1060})
            assert c.update(ms,false,0,2,0,2,0,0,-379,500)==0;
        assert c.positionIndex() && c.indexTarget()==-179 && c.belt==.5;
        assert c.update(1510,false,0,2,0,2,0,0,-189,500)==0 && c.positionIndex();
        assert c.update(1560,false,0,2,0,2,0,0,-181,500)==0 && c.checkPlacement();
        assert c.update(1710,false,0,2,0,2,0,0,-179,500)==0 && !c.busy();
        assert c.practiceEvent.equals("POLLEN_INDEX_TICKS_200");
        assert c.practicePollenTicks()==200 && start(true).practicePollenTicks()==200;
        assert IntakeController.INDEX_TICKS==250;

        // Nectar keeps the existing shared travel with the short Pollen option selected.
        c.cancel();
        c.distances(90,34,50,55);
        c.distances(22,34,50,55);
        step(c,0,2,0);
        step(c,110,2,0);
        assert step(c,310,0,2)==2;
        step(c,360,0,0);
        step(c,760,0,0);
        assert c.update(1100,false,0,2,0,0,1,0,200,500)==0 && c.belt==1;
        assert c.update(1200,false,0,2,0,0,1,0,250,500)==0 && c.belt==0;
    }
    private static int fourthSample(IntakeController c,int ms,double l,double r,int color,
                                    double pl,double pr,double nr,int route,int pollen,int nectar) {
        c.distances(l,r,50,55);
        int edges=c.bedEdges(pl,pr,34,nr,40);
        return c.update(ms,true,color,2,route,pollen,nectar,edges,0,500);
    }
    private static void splitVote() {
        // Session 1798067869860. Blank at pickup, then Pollen at +102
        // and +190 ms. Entrance clears on the one fresh Pollen bed edge.
        for (int i=0;i<9;i++) {
            IntakeController c=start(i!=7);
            int route=i==6?2:0;
            assert fourthSample(c,12420,34.6,34,0,68.1,85.4,65.3,route,2,0)==0;
            assert fourthSample(c,12522,34.6,14.8,i==2?0:1,69.2,89.5,68.6,route,2,0)==0;
            assert fourthSample(c,i==1?12570:12610,20.3,29.2,i==3?2:1,69.2,85.4,64.3,route,2,0)==0;
            int ms=i==1?12597:12681;
            int count=fourthSample(c,ms,i==8?20:88.5,34.7,0,i==4?68.1:6.4,41.6,
                    i==5?8:65.8,route,2,0);
            if (i>=2) {
                assert count==0 && c.bedsUp : "split vote case "+i;
                continue;
            }
            assert count==1 && c.practiceEvent.equals("POLLEN_VOTE_BED_EDGE");
            assert c.status().equals("DELAY") && c.practicePollenTicks()==200;
            assert c.update(ms+73,true,0,2,0,3,0,0,85,500)==0 && !c.bedsUp;
            assert c.update(ms+230,true,0,2,0,3,0,0,150,500)==0 && c.belt==-1;
            assert c.update(ms+640,true,0,2,0,3,0,0,-311,500)==0 && c.bedsUp;
            assert c.update(ms+800,true,0,2,0,3,0,0,-400,500)==0 && c.indexTarget()==-200;
            assert c.update(ms+1799,false,0,2,0,3,0,0,-206,500)==0 && c.positionIndex();
            assert c.update(ms+1800,false,0,2,0,3,0,0,-206,500)==0 && c.checkPlacement();
        }
    }
    private static void offCenterPollen() {
        // Session 1798069126568, decision_ms. Replay for each starting
        // inventory, then follow the commanded sequence with synthetic ticks.
        for (int p=0;p<4;p++) for (int i=0;i<8;i++) {
            IntakeController c=new IntakeController();
            if (i!=7) c.enablePractice(200,250);
            c.distances(76.7,33.8,50,55);
            boolean mirror=i==1;
            double start=i==2?80:88.46, partner=i==3?61:57.16;
            assert fourthSample(c,8521,31.16,33.77,0,mirror?start:69.24,mirror?69.24:start,64.77,0,p,0)==0;
            assert fourthSample(c,8636,41.27,21.95,i==4?0:1,70.47,86.39,68.05,0,p,0)==0;
            assert fourthSample(c,8708,94.19,34.35,0,70.47,75.96,66.36,0,p,0)==0;
            assert fourthSample(c,8766,94.19,34.35,0,mirror?partner:9.63,mirror?9.63:partner,69.24,0,p,0)==0;
            int count=fourthSample(c,8828,90.66,34.35,0,mirror?partner:i==5?25:13.84,
                    mirror?13.84:partner,i==6?8:69.24,0,p,0);
            if (i>=2) {
                assert count==0 && c.bedsUp : "false confirmation "+p+"/"+i;
                continue;
            }
            assert count==1 && c.practiceEvent.equals(p==3?"POLLEN_FOURTH_HELD_EDGE":"POLLEN_HELD_EDGE") : "held "+p+"/"+i+" count="+count+" event="+c.practiceEvent+" state="+c.status();
            assert c.update(8910,true,0,2,0,p+1,0,0,400,500)==0 && !c.bedsUp;
            assert c.update(9060,true,0,2,0,p+1,0,0,470,500)==0 && c.belt==-1 && c.wheels==-.20;
            assert c.update(9460,true,0,2,0,p+1,0,0,-80,500)==0 && c.bedsUp;
            assert c.update(9610,true,0,2,0,p+1,0,0,-120,500)==0;
            if (p==3) assert !c.busy() && c.practiceEvent.equals("POLLEN_FULL_SKIP_INDEX");
            else assert c.positionIndex() && c.indexTarget()==80;
        }
    }
    private static void fourthBall() {
        // Session 1798067087180. With three Pollen stored only the right
        // sensor crossed. The other sensor approached on the following poll.
        for (int i=0;i<=15;i++) {
            IntakeController c=new IntakeController();
            if (i!=14) c.enablePractice(200,250);
            c.distances(73.1,33.8,50,55);
            int pollen=i==3 || i==4?2:3, nectar=i==4?1:0, route=i==5?2:0;
            boolean mirror=i==1;
            double startR=i==6?6.4:83.5;
            assert fourthSample(c,43482,25.8,33.8,i==2?0:1,
                    mirror?startR:68.6,mirror?68.6:startR,69.2,route,pollen,nectar)==0;
            assert fourthSample(c,43563,80.8,14.6,i==7?2:0,
                    mirror?84.4:69.8,mirror?69.8:84.4,65.3,route,pollen,nectar)==0;
            assert fourthSample(c,43654,80.8,33.8,0,
                    mirror?6.4:69.8,mirror?69.8:i==15?32:6.4,69.2,route,pollen,nectar)==0;
            int ms=i==8?43805:i==9?43674:43704;
            double near=i==10?65:i==11?Double.NaN:6.4;
            double other=i==12?68.6:47.2;
            int count=fourthSample(c,ms,73.1,34,0,mirror?near:other,mirror?other:near,
                    i==13?8:69.2,route,pollen,nectar);
            if (i==3 || i==4) {
                assert count==1 && c.practiceEvent.equals("POLLEN_HELD_EDGE");
                continue;
            }
            if (i>=2) {
                assert count==0 && c.bedsUp : "unsafe fourth case "+i;
                continue;
            }
            assert count==1 && c.practiceEvent.equals("POLLEN_FOURTH_HELD_EDGE");
            assert c.status().equals("DELAY") && c.roller==0;
            // Continue with simulated observations after the new decision.
            assert c.update(43787,true,0,2,0,4,0,0,145,500)==0;
            assert !c.bedsUp && c.belt==0 && c.wheels==-.20;
            assert c.update(43937,true,0,2,0,4,0,0,211,500)==0;
            assert !c.bedsUp && c.belt==-1 && c.wheels==-.20 && c.roller==0;
            assert c.update(44337,true,0,2,0,4,0,0,-300,500)==0;
            assert c.bedsUp && c.belt==0 && c.wheels==0;
            assert c.update(44487,true,0,2,0,4,0,0,-360,500)==0;
            assert !c.busy() && c.practiceEvent.equals("POLLEN_FULL_SKIP_INDEX");
            assert c.update(44540,true,0,2,0,4,0,1,-360,500)==0;
            assert c.roller==0 && c.belt==0 && c.wheels==0 && !c.practiceFault;
        }
    }
    private static void emptyRightWaiting() {
        for(int contact=0;contact<4;contact++) for(int lane:new int[]{1,2,3}) for(int[] stored:new int[][]{{0,0},{1,1},{3,0},{0,2}}) {
            IntakeController c=new IntakeController();c.enablePractice();
            int alliance=lane==3?3:2;
            c.distances(80,35,50,55);c.bedEdges(70,85,50,65,40);
            assert c.update(0,true,0,alliance,0,stored[0],stored[1],0,0,1000)==0;
            for(int ms=50;ms<=60000;ms+=50) {
                c.distances(contact==0?71.1:contact==3?60:44.44,contact==1?35:contact==3?32:18.3,50,55);int edge=c.bedEdges(70,85,50,65,40);
                assert c.update(ms,true,0,alliance,0,stored[0],stored[1],edge,0,1000)==0;
                assert !c.practiceFault && !c.busy() && !c.crossingPending();
                assert c.roller==1 && c.belt==0 && c.wheels==0 && c.bedsUp && !c.gateOpen(ms);
            }
            assert c.episodes==0;
            c.distances(contact==0?71.1:contact==3?60:44.44,contact==1?35:contact==3?32:18.3,50,55);int edge=c.bedEdges(70,85,50,65,40);
            assert c.update(60050,true,lane,alliance,0,stored[0],stored[1],edge,0,1000)==0;
            c.distances(contact==0?71.1:contact==3?60:44.44,contact==1?35:contact==3?32:18.3,50,55);edge=c.bedEdges(70,85,50,65,40);
            assert c.update(60160,true,lane,alliance,0,stored[0],stored[1],edge,0,1000)==0;
            c.distances(80,35,50,55);
            edge=c.bedEdges(lane==1?6:70,lane==1?6:85,lane!=1?6:50,lane!=1?6:65,40);
            assert c.update(60210,true,0,alliance,0,stored[0],stored[1],edge,100,1000)==lane : "contact="+contact+" lane="+lane+" state="+c.status()+" event="+c.practiceEvent;
            assert c.episodes==1;
        }
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(80,35,50,55);c.distances(70,18,50,55);
        assert c.update(0,true,0,2,0,0,0,0,0,1000)==0 && c.belt==0;
        assert c.update(5000,false,0,2,0,0,0,0,0,1000)==0;
        assert c.roller==0 && c.belt==0 && !c.busy() && !c.active();
        // Empty left background cannot start a timeout either.
        c.distances(80,35,50,55);c.distances(20,35,50,55);
        assert c.update(6000,true,0,2,0,0,0,0,0,1000)==0;
        assert c.update(7200,true,0,2,0,0,0,0,0,1000)==0;
        assert !c.practiceFault && !c.crossingPending() && c.belt==0;
        // Once color corroborates arrival, retain bounded transport/jam handling.
        c.update(7300,true,1,2,0,0,0,0,0,1000);
        assert c.roller==1 && !c.practiceEvent.equals("COLOR_CAPTURE_ROLLER_PAUSE");
        c.update(7410,true,1,2,0,0,0,0,0,1000);
        assert c.roller==1;
        c.update(7430,true,1,2,0,0,0,0,0,1000);
        assert c.roller==1;
        c.update(9500,true,0,2,0,0,0,0,0,1000);
        assert !c.practiceFault && c.practiceEvent.equals("INTAKE_RETRY_POLLEN_BED_TIMEOUT");
        assert c.status().equals("RETRY_REVERSE") && c.roller<0 && c.belt==0;
    }
    private static void storageProfile() {
        for(boolean stuck:new boolean[]{false,true}) for(int lane=1;lane<=2;lane++) {
            IntakeController c=new IntakeController();c.enablePractice();
            assert c.practicePollenTicks()==200 && c.practiceNectarTicks()==175;
            assert c.practiceNectarReverseMs()==500;
            int count=0,ticks=0,limit=lane==1?4:3;
            for(int ball=0;ball<limit;ball++) {
                int base=ball*4000,p=lane==1?count:0,n=lane==2?count:0;
                c.distances(stuck && ball>0?32:80,35,50,55);c.bedEdges(70,85,60,70,40);
                assert c.update(base,true,0,2,0,p,n,0,ticks,1000)==0;
                if(stuck && ball>0) {
                    c.distances(32,35,50,55);c.bedEdges(70,85,60,70,40);
                    assert c.update(base+160,true,0,2,0,p,n,0,ticks,1000)==0;
                    assert c.belt==0 && !c.practiceFault;
                }
                base+=200;
                c.distances(20,35,50,55);int edge=c.bedEdges(70,85,60,70,40);
                assert c.update(base+10,true,lane,2,0,p,n,edge,ticks,1000)==0;
                c.distances(20,35,50,55);edge=c.bedEdges(70,85,60,70,40);
                assert c.update(base+120,true,lane,2,0,p,n,edge,ticks,1000)==0;
                c.distances(stuck?32:80,35,50,55);edge=c.bedEdges(lane==1?6:70,lane==1?6:85,lane==2?6:60,lane==2?6:70,40);
                assert c.update(base+200,true,0,2,0,p,n,edge,ticks,1000)==lane;
                count++;p=lane==1?count:0;n=lane==2?count:0;
                assert c.update(base+250,true,0,2,0,p,n,0,ticks,1000)==0;
                int reverseStart=lane==1?400:250;
                if(lane==1) {
                    assert c.belt==0 && !c.bedsUp;
                    assert c.update(base+400,true,0,2,0,p,n,0,ticks,1000)==0;
                }
                assert c.belt==-1 && c.wheels==-.20 && !c.bedsUp;
                ticks-=500;
                int reverseMs=lane==1?400:500;
                assert c.update(base+reverseStart+reverseMs-1,true,0,2,0,p,n,0,ticks,1000)==0 && c.belt==-1;
                assert c.update(base+reverseStart+reverseMs,true,0,2,0,p,n,0,ticks,1000)==0;
                int indexAt=reverseStart+reverseMs;
                if(lane==1) {
                    assert c.bedsUp && c.belt==0;
                    indexAt+=150;
                    assert c.update(base+indexAt,true,0,2,0,p,n,0,ticks,1000)==0;
                }
                if(count==limit) {
                    assert c.belt==0 && c.bedsUp && !c.positionIndex();
                } else if(lane==1) {
                    assert c.positionIndex() && c.indexTarget()==ticks+200;
                    ticks+=200;
                    assert c.update(base+indexAt+400,true,0,2,0,p,n,0,ticks,1000)==0 && c.checkPlacement();
                    assert c.update(base+indexAt+550,true,0,2,0,p,n,0,ticks,1000)==0;
                    assert c.practiceEvent.equals("POLLEN_INDEX_TICKS_200");
                } else {
                    assert c.belt==1;
                    assert c.update(base+indexAt+100,true,0,2,0,p,n,0,ticks+174,1000)==0 && c.belt==1;
                    ticks+=175;
                    assert c.update(base+indexAt+150,true,0,2,0,p,n,0,ticks,1000)==0 && c.belt==0;
                    assert c.practiceEvent.equals("NECTAR_INDEX_TICKS_175");
                }
                assert c.update(base+2500,stuck,0,2,0,p,n,0,ticks,1000)==0;
                assert !c.busy() && c.belt==0 && c.wheels==0;
            }
            assert count==limit;
        }
        assert IntakeController.INDEX_TICKS==250 && IntakeController.REVERSE_MS==400;
    }
    private static void storagePauseAndBandCrossing() {
        for(int lane:new int[]{1,2,3})for(int variant=0;variant<5;variant++) {
            IntakeController c=new IntakeController();c.enablePractice();int alliance=lane==3?3:2;
            c.distances(80,35,50,55);c.distances(20,35,50,55);
            c.bedEdges(lane==1?44.2:70,lane==1?65:85,lane==1?60:44.2,lane==1?70:65,40);
            c.update(0,true,variant==1?0:lane,alliance,0,lane==1?1:0,lane==1?0:1,0,0,1000);
            c.update(120,true,variant==1?0:lane,alliance,0,lane==1?1:0,lane==1?0:1,0,0,1000);
            int total=0;
            for(int ms=200;ms<=250;ms+=50) {
                c.distances(80,35,50,55);
                double left=variant==2?39:ms==200?6:variant==3?44:38.7;
                double right=variant==4?Double.NaN:ms==200?52:40.73;
                int e=c.bedEdges(lane==1?left:70,lane==1?right:85,lane==1?60:left,lane==1?70:right,40);
                total+=c.update(ms,true,0,alliance,0,lane==1?1:0,lane==1?0:1,e,100,1000);
            }
            assert total==(variant==0?lane:0):"band lane/variant "+lane+"/"+variant;
        }
        for(boolean longPause:new boolean[]{false,true}) {
            IntakeController c=new IntakeController();c.enablePractice();
            c.distances(80,35,50,55);c.distances(20,35,50,55);
            c.update(0,true,2,2,0,0,2,0,0,1000);
            c.update(120,true,2,2,0,0,2,0,0,1000);
            assert c.update(200,true,0,2,0,0,2,2,100,1000)==2;
            c.update(250,true,0,2,0,0,3,0,100,1000);assert c.belt==-1;
            assert c.pauseStorage(450) && c.pauseStorage(470);
            assert c.belt==0 && c.wheels==0 && c.roller==0 && !c.bedsUp;
            int result=c.update(longPause?1451:510,true,0,2,0,0,3,0,-100,1000);
            assert result==0;
            if(longPause) {
                assert c.practiceFault && c.practiceEvent.equals("STORAGE_INTERRUPTED");
                assert c.belt==0&&c.wheels==0&&c.bedsUp;
            } else {
                assert !c.practiceFault && c.belt==-1;
                c.update(809,true,0,2,0,0,3,0,-200,1000);assert c.belt==-1;
                c.update(810,true,0,2,0,0,3,0,-200,1000);assert c.belt==0&&c.bedsUp;
            }
        }
    }
    private static void occupiedReturn() {
        for(int lane:new int[]{1,2,3})for(int stored=1;stored<=(lane==1?3:2);stored++)
        for(int variant=0;variant<5;variant++) {
            IntakeController c=new IntakeController();c.enablePractice();
            int p=lane==1?stored:0,n=lane==1?0:stored,alliance=lane==3?3:2;
            c.distances(80,35,50,55);
            c.distances(20,35,50,55);
            c.bedEdges(lane==1?6.35:70,lane==1?6.35:85,lane==1?60:6.35,lane==1?70:6.35,40);
            assert c.update(0,true,variant==1?0:lane,alliance,variant==4?(lane==1?2:1):0,p,n,0,0,1000)==0;
            int count=0;
            for(int ms=100;ms<=500;ms+=50) {
                double l=ms<250?34:10,r=variant==2?6.35:ms<250?34:10;
                if(variant==3)l=6.35;
                c.distances(80,35,50,55);
                int e=c.bedEdges(lane==1?l:70,lane==1?r:85,lane==1?60:l,lane==1?70:r,40);
                int got=c.update(ms,true,0,alliance,variant==4?(lane==1?2:1):0,p,n,e,200,1000);
                if(got!=0) {
                    assert variant==0 && got==lane && count==0;
                    assert c.practiceEvent.equals(lane==1?"POLLEN_OCCUPIED_BED_RETURN":"NECTAR_OCCUPIED_BED_RETURN");
                    count++;if(lane==1)p++;else n++;
                }
            }
            assert count==(variant==0?1:0):"occupied lane="+lane+" variant="+variant;
        }
    }
    private static void unclassifiedCapture() {
        for(int lane:new int[]{1,2,3}) {
            IntakeController c=new IntakeController();c.enablePractice();
            c.distances(80,35,50,55);c.update(0,true,0,lane==3?3:2,0,0,0,0,0,1000);
            c.distances(14,19,50,55);
            for(int ms:new int[]{10,50,129}) {
                c.update(ms,true,0,2,0,0,0,0,0,1000);
                assert c.roller==0 && c.belt==0 && c.wheels==0;
                assert !c.crossingPending() && !c.practiceFault && c.episodes==0;
            }
            c.update(130,true,0,2,0,0,0,0,0,1000);assert c.roller==1;
            // Continuous ambiguous contact is a bounded capture, not a timeout.
            c.update(500,true,0,2,0,0,0,0,0,1000);assert c.roller==1 && !c.practiceFault;
            c.update(510,true,lane,lane==3?3:2,0,0,0,0,0,1000);
            c.update(620,true,lane,lane==3?3:2,0,0,0,0,0,1000);
            assert c.belt==1 && !c.practiceFault;
            c.cancel();assert c.roller==0 && c.belt==0 && !c.crossingPending();
        }
    }
    private static void aimRecoveryInterlocks() {
        for(boolean feeding:new boolean[]{false,true}) for(boolean loading:new boolean[]{false,true})
        for(boolean moving:new boolean[]{false,true}) {
            boolean allowed=HiveGuard.aimCorrectionAllowed(feeding,loading,moving);
            if(feeding || loading || moving)assert !allowed;
            else assert allowed; // Also true after prior shots: no historical-feed veto.
        }
        assert !HiveGuard.preparedMotionAllowed(true,true,1000,0);
        assert !HiveGuard.preparedMotionAllowed(false,false,1000,0);
        assert !HiveGuard.preparedMotionAllowed(false,true,1149,1150);
        assert HiveGuard.preparedMotionAllowed(false,true,1150,1150);
    }
    private static void continuousArrivals() {
        int cases=0;
        for(boolean bounce:new boolean[]{false,true})
        for(int alliance:new int[]{2,3}) for(int gap:new int[]{160,60000})
        for(int length=1;length<=4;length++) for(int mask=0;mask<(1<<length);mask++) {
            if(Integer.bitCount(mask)>3)continue;
            IntakeController c=new IntakeController();c.enablePractice();
            c.distances(80,35,50,55);
            int p=0,n=0,next=0,ticks=0;long offerAt=200,routedAt=-1;
            boolean offered=false,queued=false,finished=false;
            for(long ms=0;ms<=300000;ms+=20) {
                if(!offered && next<length && ms>=offerAt) {offered=true;routedAt=-1;}
                int lane=((mask>>next)&1)==0?1:alliance;
                boolean routed=offered && (c.status().startsWith("POLLEN pending")
                        || c.status().startsWith("NECTAR pending"));
                if(routed && routedAt<0)routedAt=ms;
                boolean atEntrance=offered && (routedAt<0 || ms-routedAt<100);
                boolean atBed=offered && routedAt>=0 && ms-routedAt>=200;
                // Never give the entrance a distance-clear reset after ball1.
                c.distances(atEntrance?20:bounce&&ms%200<100?80:next==0&&!offered?80:32,35,50,55);
                int edge=c.needsBed()?c.bedEdges(atBed&&lane==1?6:70,atBed&&lane==1?6:85,
                        atBed&&lane!=1?6:60,atBed&&lane!=1?6:70,40):0;
                int result=c.update(ms,true,atEntrance?lane:0,alliance,0,p,n,edge,ticks,1000);
                assert !c.practiceFault : "arrival fault "+length+"/"+mask+"/"+gap+" "+c.practiceEvent;
                String state=c.status();
                boolean storing=state.startsWith("DELAY") || state.startsWith("RELEASE")
                        || state.startsWith("REVERSE") || state.startsWith("REENGAGE")
                        || state.startsWith("INDEX") || state.startsWith("SETTLE") || state.startsWith("GATE");
                if(storing && (c.crossingPending() || c.active() || p+n>=4))
                    assert c.roller==0 : "roller pushing a sensed ball during storage";
                if(storing && c.crossingPending())queued=true;
                if(result!=0) {
                    assert atBed && result==lane : "count without current bed evidence";
                    if(result==1)p++;else n++;
                    next++;offered=false;routedAt=-1;offerAt=ms+gap;
                }
                if(c.positionIndex())ticks=c.indexTarget();
                else ticks+=(int)(c.belt*20);
                if(next==length && !c.busy() && !c.crossingPending()) {finished=true;break;}
            }
            assert finished && p+n==length : "arrival stalled "+length+"/"+mask+"/"+gap+" "+c.status();
            if(gap==160 && length>1)assert queued : "next color was not queued during storage";
            cases++;
        }
        assert cases==232;
    }
    private static void lateNectarVote() {
        // Session1798344183379: blank crossing, then valid Nectar samples at
        // +946 and+1029ms. Old expired blank window discarded each sample.
        for(int variant=0;variant<=7;variant++) {
            IntakeController c=new IntakeController();
            if(variant!=3)c.enablePractice(200,250);
            c.distances(70.47,35.34,50,55);
            int p=variant==6?0:2,n=variant==6?3:1,route=variant==5?1:0;
            int[] times={35494,35582,35641,35721,35802,35874,35937,36011,36120,36178,36268,36358,36440,36523,36622};
            double[] left={60.91,35.46,60.91,60.91,49.88,50.75,50.75,43.81,44.66,55.29,45.33,44.44,44.44,44.88,45.33};
            double[] right={14.76,30.79,30.79,30.79,32.46,31.07,31.07,30.42,32.56,31.65,31.65,30.51,30.24,30.69,30.33};
            for(int i=0;i<times.length;i++) {
                c.distances(left[i],right[i],50,55);
                int edges=c.bedEdges(66,87,49,68,40);
                int color=i==12||i==13?2:0;
                if(variant==1 && i==13)color=0;
                if(variant==2)color=0;
                if(variant==4 && color!=0)color=3;
                if(variant==7 && i==13)color=1;
                assert c.update(times[i],true,color,2,route,p,n,edges,1000,500)==0;
            }
            boolean routed=variant==0;
            assert c.status().equals("NECTAR pending")==routed : "late Nectar vote "+variant+" "+c.status();
            if(routed) {
                assert c.gateOpen(36623) && c.roller==1 && c.belt==1 && !c.practiceFault;
                c.distances(70,35,50,55);
                int edges=c.bedEdges(66,87,10,8,40);
                assert c.update(36780,true,0,2,0,p,n,edges,1100,500)==2;
                assert c.update(36850,true,0,2,0,2,2,0,1100,500)==0;
                assert c.belt==-1 && c.roller==0;
            }
        }
    }
    private static void mixedNearClearBed() {
        // Session1798343518661, second Pollen after one Pollen + one Nectar.
        // Partner starts41mm: above trigger40, but not rearmed above45.
        for(int variant=0;variant<=14;variant++) {
            IntakeController c=new IntakeController();
            if(variant!=10)c.enablePractice(200,250);
            c.distances(72.42,35.08,50,55);
            boolean mirror=variant==1;
            int route=variant==9?2:0, p=variant==11?2:1, n=variant==11?2:1;
            double startNear=variant==14?39:64.77;
            double startOther=variant==4?Double.NaN:variant==5?6:41.27;
            int[] times={192775,192844,192902,variant==12?193250:192960};
            int confirmed=0;
            for(int i=0;i<4;i++) {
                c.distances(i==0?31.65:69.85,i==0?12.25:35.46,50,55);
                double near=i<2?startNear:6.36;
                double other=i<2?startOther:variant==7?39:6.36;
                if(i==3 && variant==6)near=Double.NaN;
                if(i==3 && variant==13)near=65;
                int edges=c.bedEdges(mirror?other:near,mirror?near:other,
                        variant==8 && i>=2?6:49,68,40);
                int color=i==0?(variant==2?0:variant==3?2:1):0;
                int count=c.update(times[i],true,color,2,route,p,n,edges,1052+i*60,500);
                if(i<3)assert count==0 : "early mixed count "+variant;
                confirmed+=count;
            }
            boolean accepted=variant==0 || variant==1;
            assert confirmed==(accepted?1:0) : "mixed near-clear case "+variant+" count="+confirmed;
            if(accepted) {
                assert (c.practiceEvent.equals("POLLEN_HELD_EDGE") || c.practiceEvent.equals("POLLEN_BED_PAIR_NO_VOTE")) && c.status().equals("DELAY");
                assert c.update(193035,true,0,2,0,2,1,0,1274,500)==0;
                assert !c.bedsUp && c.belt==0 && c.wheels==-.20;
            }
        }
    }
    private static void grades() {
        AdaptiveShotModel m=new AdaptiveShotModel();
        PracticeVolley v=new PracticeVolley(1,0,55.567,22.385,84.974,11.584,2,0);
        ShotFeedback f=new ShotFeedback(v,ShotPlanner.forPractice(),m);
        double t=f.target[0].turretDeg;
        v.sample(100,11.33,1,3042,0,0,0);
        f.observe(100,1,3042,0,0,0,t,t,0);
        v.sample(500,10.225,0,2785,0,1,0);
        f.observe(500,0,2785,0,1,0,t,t,300);
        v.end(12045,"TIMEOUT");
        for (int j=0;j<4;j++) assert f.add("HIT");
        assert !f.add("HIT") && !f.resize(1,1);
        f.undo();
        assert f.complete() && f.launched(0)==3 && f.add("HIT");
        assert f.volleyRow(0,false).contains(",TIMEOUT,2,1,");
        assert f.volleyRow(0,true).contains(",TIMEOUT,4,1,4,4,0,0,0,");
        assert !f.reliable(0) && f.ballRow(0,3).contains(",false,");
        assert f.update(0,m,true).endsWith("SPATIAL_ONLY") && m.revision==1;
        assert f.remaining(0,2,1)==1;
        f=new ShotFeedback(new PracticeVolley(2,0,48,24,90,13,1,1),ShotPlanner.forPractice(),m);
        assert f.resize(1,-1) && !f.resize(1,-1);
        for (int j=0;j<4;j++) assert f.add("HIT");
        assert f.complete() && f.launched(0)==4 && f.launched(1)==0;
        assert !ShotFeedback.validLoad(0,4) && !ShotFeedback.validLoad(4,1);
    }
    private static void pose() throws Exception {
        File dir=Files.createTempDirectory("practice-pose").toFile();
        PracticePose.Tracker s=new PracticePose.Tracker();
        AdaptivePracticeLog log=new AdaptivePracticeLog(dir,new AdaptiveShotModel().toJson(),"ADAPTIVE");
        log.checkpoint(s.observe(0,70.74,24.79,95.27,true));
        assert s.observe(499,70.74,24.79,95.27,true)==null;
        log.checkpoint(s.observe(500,70.74,24.79,95.27,true));
        log.close();
        assert log.error==null && log.poseSaved;
        PracticePose p=PracticePose.read(dir);
        assert p!=null && p.x==70.74 && p.y==24.79 && p.heading==95.27;
        AdaptiveModelStore.write(PracticePose.file(dir),p.encode().replace("70.74","70.75"));
        assert PracticePose.read(dir)==null;
        assert PracticePose.INVALID.equals(s.observe(510,71,25,95,false));
        s.observe(600,71,25,95,true);
        s.observe(1110,71,25,95,true);
        assert PracticePose.INVALID.equals(s.observe(1200,55,-17.71,82.58,true));
        assert !PracticePose.inField(71,Double.NaN,95);
        assert !PracticePose.inField(145,22,80);
    }
    public static void main(String[] args) throws Exception {
        storagePauseAndBandCrossing(); occupiedReturn(); unclassifiedCapture(); aimRecoveryInterlocks(); emptyRightWaiting(); storageProfile(); continuousArrivals(); lateNectarVote(); mixedNearClearBed(); intake(); indexPulse(); shortNectarRoute(); pairedLaneRecovery(); secondBall(); occupiedBed(); pairedEntrance(); lateBed(); shortIndex(); splitVote(); offCenterPollen(); fourthBall();
        if (args.length>0 && args[0].equals("intake-only")) {
            System.out.println("Adaptive intake recovery replay passed");
            return;
        }
        grades(); pose();
        System.out.println("Adaptive intake recovery, timeouts, four-hit override and pose round trip passed");
    }
}
