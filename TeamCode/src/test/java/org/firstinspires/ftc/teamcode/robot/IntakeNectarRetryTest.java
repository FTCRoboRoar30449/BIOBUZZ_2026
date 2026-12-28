package org.firstinspires.ftc.teamcode.robot;

/** Replays the third Nectar at the gate in session 1798398661681. Run with -ea. */
public final class IntakeNectarRetryTest {
    private static IntakeController thirdAtGate() {
        IntakeController c=new IntakeController();
        c.enablePractice();
        c.distances(70,33,50,55);
        c.bedEdges(65,85,49,67,40);
        c.distances(16.9,32.8,50,55);
        int armed=c.bedEdges(65,85,49,67,40);
        assert c.update(64832,true,2,2,0,0,2,armed,1821,500)==0;
        assert c.gateOpen(64832) && c.roller>0 && c.belt>0;
        c.distances(32.5,26.1,50,55);
        assert c.update(64926,true,0,2,0,0,2,0,1861,500)==0;
        c.distances(53.6,29.1,50,55);
        assert c.update(64994,true,0,2,0,0,2,0,1960,500)==0;
        assert c.status().equals("COLOR") && c.roller>0;
        return c;
    }

    private static void heldGateThenCount() {
        IntakeController c=thirdAtGate();
        assert c.update(65500,true,0,2,0,0,2,0,2800,500)==0;
        assert c.gateOpen(65500) && c.roller>0 && c.unread==0;
        c.distances(70,34,50,55);
        assert c.update(65570,true,0,2,0,0,2,0,2900,500)==0;
        assert c.status().equals("NECTAR pending") && c.gateOpen(65570);
        int edges=c.bedEdges(65,85,6,6,40);
        int result=c.update(65900,true,0,2,0,0,2,edges,3000,500);
        assert result==2 : "edges="+edges+" result="+result+" status="+c.status()+" event="+c.practiceEvent;
        assert !c.practiceFault && c.unread==0;
    }

    private static void timeoutReverseAndResume() {
        IntakeController c=thirdAtGate();
        assert c.update(65900,true,0,2,0,0,2,0,3500,500)==0;
        assert c.gateOpen(65900) && c.roller>0;
        assert c.update(66044,true,0,2,0,0,2,0,4007,500)==0;
        assert c.status().equals("RETRY_REVERSE") && !c.practiceFault;
        assert c.practiceEvent.equals("INTAKE_RETRY_NECTAR_COLOR_TIMEOUT");
        assert !c.gateOpen(66044) && c.roller<0 && c.belt==0 && c.wheels==0;
        assert c.unread==1;
        assert c.update(66745,true,0,2,0,0,2,0,4007,500)==0;
        assert c.status().equals("READY") && c.roller>0 && !c.practiceFault;
    }

    private static void transportTimeoutAndStop() {
        IntakeController c=thirdAtGate();
        c.distances(70,34,50,55);
        assert c.update(65000,true,0,2,0,0,2,0,2100,500)==0;
        assert c.status().equals("NECTAR pending");
        assert c.update(67001,true,0,2,0,0,2,0,3300,500)==0;
        assert c.status().equals("RETRY_REVERSE") && !c.practiceFault;
        assert c.practiceEvent.equals("INTAKE_RETRY_NECTAR_BED_TIMEOUT");
        assert c.update(67002,false,0,2,0,0,2,0,3300,500)==0;
        assert c.status().equals("READY") && c.roller==0 && !c.gateOpen(67002);
    }

    private static void captureEndsOnColor() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(70,34,50,55);
        c.distances(18,16,50,55);
        assert c.update(100,true,0,2,0,0,0,0,0,500)==0;
        assert c.roller==0 && !c.gateOpen(100);
        assert c.update(150,true,2,2,0,0,0,0,0,500)==0;
        assert c.roller>0 && c.gateOpen(150);
        assert c.unread==0;
    }

    private static void conflictingColorClosesGate() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(70,34,50,55);
        c.distances(17,16,50,55);
        assert c.update(100,true,2,2,0,0,0,0,0,500)==0;
        assert c.gateOpen(100);
        assert c.update(180,true,1,2,0,0,0,0,0,500)==0;
        assert !c.gateOpen(180);
    }

    private static void entranceBounceKeepsKnownPass() {
        IntakeController c=thirdAtGate();
        c.distances(70,34,50,55);
        assert c.update(65050,true,0,2,0,0,2,0,2100,500)==0;
        c.distances(20,29,50,55);
        assert c.update(65110,true,0,2,0,0,2,0,2200,500)==0;
        assert c.gateOpen(65110) && c.status().equals("NECTAR pending") && c.roller>0;
    }

    private static void pollenBedTimeoutReversesAndResumes() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(70,34,50,55);
        c.distances(17,32,50,55);
        assert c.update(100,true,1,2,0,0,0,0,0,500)==0;
        assert c.roller>0 && !c.gateOpen(100);
        assert c.update(210,true,1,2,0,0,0,0,100,500)==0;
        assert c.status().equals("POLLEN pending");
        assert c.update(2211,true,0,2,0,0,0,0,2500,500)==0;
        assert c.status().equals("RETRY_REVERSE") && !c.practiceFault;
        assert c.practiceEvent.equals("INTAKE_RETRY_POLLEN_BED_TIMEOUT");
        assert c.roller<0 && c.belt==0 && !c.gateOpen(2211);
        assert c.update(2912,true,0,2,0,0,0,0,2500,500)==0;
        assert c.status().equals("READY") && c.roller>0;
    }

    private static void fourthPollenOccupiedReturn() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(70,34,50,55);
        c.distances(23.45,11.70,50,55);
        int edges=c.bedEdges(11.60,7.27,49,67,40);
        assert c.update(134853,true,1,2,0,3,0,edges,0,500)==0;
        long[] time={134914,134971,135037,135092,135151,135229,135302,135385};
        double[] left={11.24,11.24,6.36,44.01,44.01,6.36,6.36,61.82};
        double[] right={6.55,6.55,6.36,6.36,32.14,32.14,6.36,84.42};
        int counted=0;
        for(int i=0;i<time.length;i++) {
            c.distances(i==0?56.39:71.10,i==0?30.78:33.99,50,55);
            edges=c.bedEdges(left[i],right[i],49,67,40);
            int got=c.update(time[i],true,0,2,0,3+counted,0,edges,i*100,500);
            assert got==(i==time.length-1?1:0) : "fourth Pollen i="+i+" state="+c.status()+" event="+c.practiceEvent;
            counted+=got;
        }
        assert counted==1 && c.practiceEvent.equals("POLLEN_OCCUPIED_BED_RETURN");
    }

    // Session 1798401889289: an unclassified third Pollen remained at the
    // throat after one occupied bed sensor moved. No bed or color confirmation
    // means no count, but continued driver request should retry the intake.
    private static void unknownThroatRetriesWithoutCounting() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(71,33,50,55);
        c.bedEdges(6.36,6.36,44,68,40);
        assert c.update(100,true,0,2,0,2,0,0,0,500)==0;
        c.distances(49,33,50,55);
        assert c.update(200,true,0,2,0,2,0,0,0,500)==0;
        c.distances(71,33,50,55);
        assert c.update(300,true,0,2,0,2,0,c.bedEdges(6.36,49.3,44,68,40),0,500)==0;
        c.distances(71,33,50,55);
        assert c.update(450,true,0,2,0,2,0,c.bedEdges(6.36,6.36,44,68,40),0,500)==0;
        long retryAt=-1;
        for(long ms=500;ms<=1500;ms+=100) {
            assert c.update(ms,true,0,2,0,2,0,0,0,500)==0;
            if(c.status().equals("RETRY_REVERSE")) { retryAt=ms; break; }
        }
        assert retryAt>0 : c.status();
        assert c.status().equals("RETRY_REVERSE") : c.status();
        assert c.practiceEvent.equals("INTAKE_RETRY_UNKNOWN_BED_UNCONFIRMED")
                || c.practiceEvent.equals("INTAKE_RETRY_UNKNOWN_COLOR_TIMEOUT") : c.practiceEvent;
        assert c.roller<0 && c.belt==0 && !c.practiceFault;
        assert c.update(retryAt+701,true,0,2,0,2,0,0,0,500)==0;
        assert c.status().equals("READY") && c.roller>0 && !c.practiceFault;
    }

    private static void silentPairThenOccupiedPollen() {
        // Session 1798404420684 began physically empty. The first Pollen
        // brushed the pair entrance and both Pollen bed sensors blocked.
        IntakeController first=new IntakeController();first.enablePractice();
        first.distances(70.47,32.77,50,55);
        first.bedEdges(66.92,83.48,44,68,40);
        assert first.update(6380,true,0,2,0,0,0,0,0,500)==0;
        first.distances(70.47,22.93,50,55);
        first.bedEdges(68.64,79.94,44,68,40);
        assert first.update(6571,true,0,2,0,0,0,0,0,500)==0;
        first.distances(59.60,22.93,50,55);
        assert first.update(6622,true,0,2,0,0,0,0,0,500)==0;
        first.distances(71.11,32.46,50,55);
        assert first.update(6741,true,0,2,0,0,0,0,0,500)==0;
        first.distances(71.11,32.56,50,55);
        int edges=first.bedEdges(14.09,6.36,44,68,40);
        assert first.update(6803,true,0,2,0,0,0,edges,0,500)==1
                : "first Pollen edges="+edges+" state="+first.status()+" event="+first.practiceEvent;

        // The next colored Pollen met two already-covered bed sensors,
        // moved both modestly, then cleared them. One-sided clear is unsafe.
        IntakeController second=new IntakeController();second.enablePractice();
        second.distances(71,33,50,55);
        second.bedEdges(6.36,6.36,44,68,40);
        second.distances(26.19,22.65,50,55);
        edges=second.bedEdges(6.36,6.36,44,68,40);
        assert second.update(8584,true,1,2,0,1,0,edges,0,500)==0;
        long[] times={8666,8787,8860,8968,9060};
        double[] left={6.36,24.17,24.17,6.36,58.76};
        double[] right={6.36,18.78,7.08,14.37,86.39};
        for(int i=0;i<times.length;i++) {
            second.distances(71,31,50,55);
            edges=second.bedEdges(left[i],right[i],44,68,40);
            int got=second.update(times[i],true,0,2,0,1,0,edges,0,500);
            assert got==(i==times.length-1?1:0)
                    : "second Pollen i="+i+" state="+second.status()+" event="+second.practiceEvent;
        }
    }

    private static void stageNextBallWhileStoring() {
        IntakeController c=new IntakeController();c.enablePractice();
        c.distances(80,34,50,55);
        c.distances(20,34,50,55);
        assert c.update(0,true,1,2,0,0,0,0,0,500)==0;
        assert c.update(110,true,1,2,0,0,0,0,0,500)==0;
        c.distances(80,34,50,55);
        assert c.update(310,true,0,2,0,0,0,1,0,500)==1;
        c.distances(80,34,50,55);
        assert c.update(360,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==1 && c.belt==0 && !c.stopForVote();
        c.distances(80,34,50,55);
        assert c.update(510,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==1 && c.belt==-1 && !c.stopForVote();
        // Next ball reaches both entrance sensors during belt reversal.
        c.distances(59.6,22.9,50,55);
        assert c.stopForVote(); // VisionController stops motor before RGB I/O.
        assert c.update(530,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==0 && c.belt==-1 && !c.practiceFault;
        c.distances(80,34,50,55); // sensor bounce cannot restart roller
        assert c.update(600,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==0 && c.belt==-1;
        assert c.update(910,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==0 && c.belt==0;
        assert c.update(1060,true,0,2,0,1,0,0,0,500)==0;
        assert c.roller==0 && c.positionIndex();
        assert c.update(1500,true,0,2,0,1,0,0,200,500)==0;
        assert c.roller==0 && c.checkPlacement();
        assert c.update(1650,true,0,2,0,1,0,0,200,500)==0;
        assert c.status().equals("WAITING_FOR_BALL") && c.roller==1 && !c.practiceFault;
    }

    public static void main(String[] args) {
        heldGateThenCount();
        timeoutReverseAndResume();
        transportTimeoutAndStop();
        captureEndsOnColor();
        conflictingColorClosesGate();
        entranceBounceKeepsKnownPass();
        pollenBedTimeoutReversesAndResumes();
        fourthPollenOccupiedReturn();
        unknownThroatRetriesWithoutCounting();
        silentPairThenOccupiedPollen();
        stageNextBallWhileStoring();
        System.out.println("Nectar gate, retry and color capture replay passed");
    }
}
