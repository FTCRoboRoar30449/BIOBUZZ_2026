package org.firstinspires.ftc.teamcode.robot;

import java.nio.file.*;

public class CheckIndexPulse {
    public static void main(String[] args) throws Exception {
        IntakeController c=new IntakeController();
        c.enablePractice();
        int count=0, clears=0, rows=0;
        for(String row:Files.readAllLines(Paths.get(args[0]))) {
            String[] x=row.split(",",-1);
            if(x[0].equals("session_ms"))continue;
            long now=Long.parseLong(x[31]);
            c.distances(Double.parseDouble(x[2]),Double.parseDouble(x[3]),50,55);
            int edges=0;
            if(c.needsBed() || c.crossingPending()){
                edges=c.bedEdges(Double.parseDouble(x[7]),Double.parseDouble(x[8]),
                        Double.parseDouble(x[9]),Double.parseDouble(x[10]),40);
            }
            count+=c.update(now,true,Integer.parseInt(x[6]),2,0,count,0,edges,Integer.parseInt(x[22]),500);
            if(!c.practiceEvent.isEmpty())System.out.println(now+" "+c.practiceEvent+" "+c.status());
            if(c.practiceEvent.equals("INDEX_ENTRANCE_CLEARED"))clears++;
            assert !c.practiceFault;
            if(now>=9268) assert c.belt==0 && c.wheels==0 && count==1;
            rows++;
        }
        assert count==1 && clears==1 && c.status().equals("READY") && c.roller==1 && !c.crossingPending();
        System.out.println("Full retry "+rows+" samples, P1, no extra belt or wheel power, no RB lock.");
    }
}
