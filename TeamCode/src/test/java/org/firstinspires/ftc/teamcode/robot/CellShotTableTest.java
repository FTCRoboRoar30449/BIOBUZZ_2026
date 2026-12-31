package org.firstinspires.ftc.teamcode.robot;

import java.io.FileInputStream;
import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.nio.charset.StandardCharsets;

/** Run with assertions enabled against the packaged CSV templates. */
public final class CellShotTableTest {
    public static void main(String[] args) throws Exception {
        String root="TeamCode/src/main/assets/CSV/";
        CellShotTable table=CellShotTable.load(
                new FileInputStream(root+"CELLSHOT_template.csv"),
                new FileInputStream(root+"CELLSHOT_simultaneous_template.csv"));
        CellShotTable.Row pollen=table.nearest(48,24,90,false,0,4,0);
        CellShotTable.Row nectar=table.nearest(48,24,90,false,1,0,3);
        CellShotTable.Row station3=table.nearest(72,24,90,false,0,4,0,"MAGAZINE");
        CellShotTable.Row dualOne=table.nearest(48,24,90,true,0,1,1);
        CellShotTable.Row dualTwo=table.nearest(48,24,90,true,0,2,2);
        assert pollen!=null && pollen.pollen.rpm==2995 && pollen.pollen.hoodDeg==70
                && pollen.pollen.turretDeg==12.58 && pollen.plannedP==4;
        assert nectar!=null && nectar.nectar.rpm==3200 && nectar.plannedN==3;
        assert station3!=null && station3.finalSeed && !station3.confirmed
                && station3.pollen.hoodDeg==67 && station3.pollen.rpm==3020
                && station3.pollen.turretDeg==-34.99;
        assert dualOne!=null && dualOne.plannedP==1 && dualOne.plannedN==1;
        assert dualTwo!=null && dualTwo.plannedP==2 && dualTwo.plannedN==2;
        assert !pollen.confirmed && !nectar.confirmed && !dualOne.confirmed;
        assert table.nearest(48,24,105,true,0,1,1)==null;
        assert pollen.station==1 && nectar.station==1 && dualOne.station==1;
        for (int station=1;station<=14;station++) {
            boolean p=false,n=false,both=false;
            for (CellShotTable.Row row:table.viewRows(false,0,"MAGAZINE"))
                if (row.station==station) p=true;
            for (CellShotTable.Row row:table.viewRows(false,1,"MAGAZINE"))
                if (row.station==station) n=true;
            for (CellShotTable.Row row:table.viewRows(true,0))
                if (row.station==station) both=true;
            assert p && n && both;
        }
        assert table.viewRows(false,0,"SEQUENTIAL").size()>0;
        String single=new String(Files.readAllBytes(Paths.get(root+"CELLSHOT_template.csv")),
                StandardCharsets.UTF_8);
        String dual=new String(Files.readAllBytes(Paths.get(root+"CELLSHOT_simultaneous_template.csv")),
                StandardCharsets.UTF_8);
        assert single.contains("POLLEN,MAGAZINE,48,24,90,");
        String drift=single.replaceFirst("POLLEN,MAGAZINE,48,24,90,",
                "POLLEN,MAGAZINE,49,24,90,");
        boolean rejected=false;
        try {
            CellShotTable.load(new ByteArrayInputStream(drift.getBytes(StandardCharsets.UTF_8)),
                    new ByteArrayInputStream(dual.getBytes(StandardCharsets.UTF_8)));
        } catch (IOException expected) { rejected=true; }
        assert rejected;

        ShotPlanner planner=ShotPlanner.forPractice();
        planner.cellPracticeRegion(true);
        assert planner.inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,60,40);
        planner.freezePractice(new ShotPlanner.Shot[]{dualOne.pollen,dualOne.nectar},
                new int[]{0,0});
        planner.cellSharedTrial(true);
        ShotPlanner.FirePlan plan=planner.planForLoad(ShotPlanner.Target.AUDIENCE_SIDE,
                48,24,90,1,1);
        assert plan.valid && plan.mode==ShotPlanner.FireMode.SIMULTANEOUS
                && plan.stationAverageTrial && Math.abs(plan.sharedTurretDeg-17.36)<.01;
        planner.releasePractice();
        planner.cellSharedTrial(false);
    }
}
