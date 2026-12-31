package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.File;
import java.io.IOException;
import java.util.Locale;
import java.util.Iterator;
import java.util.List;
import java.util.HashSet;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.RedStations;

/** Two-person data collection with slow CSV pose travel and no automatic ball seeking. */
@TeleOp(name="Cell Shot Practice RED",group="calibration")
public final class CellShotPracticeRed extends DriveOpMode {
    private static final int A=1,X=2,Y=4,LB=8,RB=16,UP=32,DOWN=64,LEFT=128,RIGHT=256,LS=512,RS=1024;
    private final DriveController driveControl=new DriveController(0);
    private final CellTargetDrive targetDrive=new CellTargetDrive();
    private final RedStations.Selector station=new RedStations.Selector(1);
    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private MechController mech;
    private VoltageSensor sensor;
    private PracticeLog files;
    private CellShotTable table;
    private CellShotTable.Row selectedCsv;
    private int selectedCsvIndex;
    private boolean selectedCsvExplicit;
    private double liveX=Double.NaN,liveY,liveYaw;
    private long lastVizMs;
    private final ShotPlanner.Shot[] command=new ShotPlanner.Shot[2];
    private int editLane,editField;
    private int trialMode;
    private static final String[] TRIAL_MODES={"SINGLE","MAGAZINE","SEQUENTIAL","SIMULTANEOUS"};
    private boolean simultaneous;
    private String seed="planner";
    private double seedX=Double.NaN,seedY,seedYaw;
    private int seedCountP=-1,seedCountN=-1;
    private double geometricGap=Double.NaN;
    private long shotDeadlineMs;
    private PracticeVolley volley;
    private int previous1,previous2,sequence;
    private boolean moving,collecting,waitRB,stopping,started;
    private long lastDriveTraceMs;
    private int anchorTicks;
    private long beltSince;
    private final int[] launched=new int[2], made=new int[2];
    private String note="G1 RB collect. G2 X choose field, D-pad tune, A fire.";
    private static long now() { return System.nanoTime()/1000000L; }
    private boolean active() { return volley!=null && volley.reason==null; }
    private boolean grading() { return volley!=null && !active() && volley.pending(); }

    @Override protected Pose initialPose() {
        return station.number()==0 ? Red.START : RedStations.pose(station.number());
    }
    @Override protected boolean brakeHeld() { return gamepad1.b || gamepad2.b; }
    @Override protected double powerLimit() {
        return targetDrive.active()?CellTargetDrive.MAX_POWER:gamepad1.left_trigger>.5?.35:1;
    }
    @Override protected boolean directPoseDrive() { return targetDrive.active(); }

    @Override public void init() {
        super.init();
        RobotHardware robot=new RobotHardware(hardwareMap,telemetry);
        planner=ShotPlanner.forPractice();
        planner.cellPracticeRegion(true);
        try {
            table=CellShotTable.load(
                    hardwareMap.appContext.getAssets().open("CSV/CELLSHOT_template.csv"),
                    hardwareMap.appContext.getAssets().open("CSV/CELLSHOT_simultaneous_template.csv"));
        } catch (IOException e) { note="Cell CSV unavailable: "+e.getMessage(); }
        turret=new TurretController(robot);
        vision=new VisionController(robot,planner);
        mech=new MechController(robot,vision,planner,turret);
        mech.enableAdaptiveIntake();
        mech.enablePracticePollenControl();
        mech.requireHiveSide(ShotPlanner.Target.AUDIENCE_SIDE);
        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.initPositions(true);
        turret.zeroForPreparedPractice();
        mech.setState(MechState.IDLE);
        Iterator<VoltageSensor> sources=hardwareMap.voltageSensor.iterator();
        if (sources.hasNext()) sensor=sources.next();
        files=new PracticeLog(new File(AppUtil.FIRST_FOLDER,"CellShotPractice"));
        mech.startRunLog("Practice_"+files.id.replace('-','_'));
        mech.logTrialEvent("CSV "+files.id);
        belt=robot.conveyorMot;
    }

    private com.qualcomm.robotcore.hardware.DcMotor belt;
    @Override public void init_loop() {
        boolean stationChanged=station.update(gamepad1.dpad_left,gamepad1.dpad_right);
        if (stationChanged) resetInitialPose();
        super.init_loop();
        vision.serviceDashboardStream();
        turret.update();
        Pose measured=currentPose();
        Pose p=measured==null?initialPose():measured;
        if (stationChanged || selectedCsv==null) selectNearestCsv(p);
        int b2=buttons(gamepad2),two=previous2==0?b2:0;
        previous2=b2;
        if (two==RS) {
            trialMode=(trialMode+1)%TRIAL_MODES.length;
            simultaneous=trialMode==3;
            selectNearestCsv(p);
        } else if (two==LB || two==RB) {
            editLane=two==LB?0:1;
            selectNearestCsv(p);
        } else if (two==LEFT || two==RIGHT) browseCsv(p,two==RIGHT?1:-1);
        Pose preset=initialPose();
        telemetry.addData("G1 left/right", "%s (%.0f, %.0f) heading %.0f",
                station.number()==0?"Red start":"Station "+station.number(),
                preset.x(),preset.y(),Math.toDegrees(preset.heading()));
        if (measured==null) telemetry.addLine("CSV pose match waits for Pinpoint READY");
        else showCsvTarget(p.x(),p.y(),Math.toDegrees(p.heading()));
        telemetry.addLine("G2 Left/Right browse CSV | drive starts in Play | RS mode");
        telemetry.addLine("G1 drive + RB intake | G2 A fire | either B brake");
        showFiles();
        drawViz(p.x(),p.y(),Math.toDegrees(p.heading()),measured!=null);
    }
    private static int buttons(Gamepad g) {
        return (g.a?A:0)|(g.x?X:0)|(g.y?Y:0)|(g.left_bumper?LB:0)|(g.right_bumper?RB:0)
                |(g.dpad_up?UP:0)|(g.dpad_down?DOWN:0)|(g.dpad_left?LEFT:0)|(g.dpad_right?RIGHT:0)
                |(g.left_stick_button?LS:0)|(g.right_stick_button?RS:0);
    }
    private void resetButtons() {
        previous1=buttons(gamepad1); previous2=buttons(gamepad2);
        waitRB=gamepad1.right_bumper;
    }
    @Override public void start() { started=true; resetButtons(); }
    private double volts() {
        try {
            double v=sensor==null?Double.NaN:sensor.getVoltage();
            return v>0 && Double.isFinite(v)?v:Double.NaN;
        } catch (RuntimeException e) { return Double.NaN; }
    }
    private List<CellShotTable.Row> csvRows() {
        return table==null?java.util.Collections.<CellShotTable.Row>emptyList():
                table.viewRows(simultaneous,editLane,simultaneous?null:TRIAL_MODES[trialMode]);
    }
    private static boolean atRow(CellShotTable.Row row,double x,double y,double yaw) {
        return row!=null && Math.hypot(x-row.x,y-row.y)<=2
                && Math.abs(ShotPlanner.wrap180(yaw-row.heading))<=4;
    }
    private static boolean loadMatches(CellShotTable.Row row,int pollen,int nectar) {
        return row!=null && (pollen==0 || row.plannedP==pollen)
                && (nectar==0 || row.plannedN==nectar);
    }
    private void selectNearestCsv(Pose pose) {
        List<CellShotTable.Row> rows=csvRows();
        selectedCsv=null;selectedCsvIndex=0;selectedCsvExplicit=false;
        double best=Double.POSITIVE_INFINITY;
        double yaw=Math.toDegrees(pose.heading());
        for (int i=0;i<rows.size();i++) {
            CellShotTable.Row row=rows.get(i);
            double score=Math.hypot(pose.x()-row.x,pose.y()-row.y)
                    +.25*Math.abs(ShotPlanner.wrap180(yaw-row.heading))
                    +(simultaneous && mech!=null && mech.countPollen>0
                            && row.plannedP!=mech.countPollen?1000:0)
                    +(simultaneous && mech!=null && mech.countNectar>0
                            && row.plannedN!=mech.countNectar?1000:0);
            if (score<best) { best=score;selectedCsv=row;selectedCsvIndex=i; }
        }
    }
    private void browseCsv(Pose pose,int delta) {
        if (started && (mech.getState()!=MechState.IDLE || mech.practiceIndexBusy() || collecting)) {
            note="Wait for intake and storage to finish before changing CSV target";
            return;
        }
        List<CellShotTable.Row> rows=csvRows();
        if (rows.isEmpty()) { note="No CSV rows for this lane/mode"; return; }
        if (selectedCsv==null) selectNearestCsv(pose);
        selectedCsvIndex=(selectedCsvIndex+delta+rows.size())%rows.size();
        selectedCsv=rows.get(selectedCsvIndex);
        selectedCsvExplicit=true;
        seedX=Double.NaN; // A selected target needs an explicit pose check and reload.
        seedCountP=seedCountN=-1;
        command[0]=ShotPlanner.Shot.invalid();
        command[1]=ShotPlanner.Shot.invalid();
        seed="CSV target selected; reload required";
        note=String.format(Locale.US,"CSV target %.2f,%.2f @ %.1f | move there, then G2 LS",
                selectedCsv.x,selectedCsv.y,selectedCsv.heading);
        if (started && mech!=null && mech.getState()==MechState.IDLE
                && !mech.practiceIndexBusy() && !collecting) {
            Pose to=new Pose(selectedCsv.x,selectedCsv.y,Math.toRadians(selectedCsv.heading));
            targetDrive.start(pose,to,now());
            lastDriveTraceMs=0;
            note=targetDrive.status();
            mech.logTrialEvent("CSV drive "+(selectedCsvIndex+1)+" to "
                    +selectedCsv.x+"/"+selectedCsv.y+"/"+selectedCsv.heading
                    +" "+targetDrive.status());
        }
    }
    private void showCsvTarget(double x,double y,double yaw) {
        if (selectedCsv==null) { telemetry.addLine("CSV target: none"); return; }
        telemetry.addData("CSV target",String.format(Locale.US,
                "%d/%d S%d %s P%d N%d | %.2f, %.2f @ %.1f",
                selectedCsvIndex+1,csvRows().size(),selectedCsv.station,selectedCsv.mode,
                selectedCsv.plannedP,selectedCsv.plannedN,
                selectedCsv.x,selectedCsv.y,selectedCsv.heading));
        telemetry.addData("CSV settings",String.format(Locale.US,"P %s | N %s | shared T%+.2f",
                selectedCsv.pollen==null?"--":String.format(Locale.US,"%.0f/H%.1f/T%+.2f",
                        selectedCsv.pollen.rpm,selectedCsv.pollen.hoodDeg,selectedCsv.pollen.turretDeg),
                selectedCsv.nectar==null?"--":String.format(Locale.US,"%.0f/H%.1f/T%+.2f",
                        selectedCsv.nectar.rpm,selectedCsv.nectar.hoodDeg,selectedCsv.nectar.turretDeg),
                selectedCsv.turret));
        telemetry.addData("CSV seed status",selectedCsv.finalSeed?"FINAL OPERATOR SEED":
                selectedCsv.confirmed?"4-HIT CONFIRMED":"TRIAL SEED");
        telemetry.addData("Pose to CSV",String.format(Locale.US,"%+.2f, %+.2f in | %+.1f deg | %s",
                x-selectedCsv.x,y-selectedCsv.y,
                ShotPlanner.wrap180(yaw-selectedCsv.heading),
                atRow(selectedCsv,x,y,yaw)?"MATCH":"MOVE / CHECK"));
        if (mech!=null && mech.countPollen+mech.countNectar>0)
            telemetry.addData("Load to CSV",loadMatches(selectedCsv,mech.countPollen,mech.countNectar)
                    ?"MATCH":"DIFF - use a matching row or planner");
    }
    private static void drawCsvMarkers(Canvas field,List<CellShotTable.Row> rows,
                                       String color,double radius) {
        HashSet<String> seen=new HashSet<>();
        field.setStroke(color).setStrokeWidth(1);
        for (CellShotTable.Row row:rows) {
            String key=row.x+":"+row.y+":"+row.heading;
            if (!seen.add(key)) continue;
            double cx=MechController.fieldCx(row.y),cy=MechController.fieldCy(row.x);
            double angle=Math.toRadians(MechController.fieldCdeg(row.heading));
            field.strokeCircle(cx,cy,radius);
            field.strokeLine(cx,cy,cx+3.5*Math.cos(angle),cy+3.5*Math.sin(angle));
        }
    }
    private void drawViz(double x,double y,double yaw,boolean poseValid) {
        if (table==null || !MechController.DASHBOARD_FIELD || now()-lastVizMs<200) return;
        lastVizMs=now();
        TelemetryPacket packet=MechController.newPacket();
        packet.put("cell_live_x",x);
        packet.put("cell_live_y",y);
        packet.put("cell_live_heading",yaw);
        packet.put("cell_live_pose_valid",poseValid?1:0);
        packet.put("cell_mode",TRIAL_MODES[trialMode]);
        packet.put("cell_csv_count",csvRows().size());
        if (selectedCsv!=null) {
            packet.put("cell_csv_index",selectedCsvIndex+1);
            packet.put("cell_csv_station",selectedCsv.station);
            packet.put("cell_csv_x",selectedCsv.x);
            packet.put("cell_csv_y",selectedCsv.y);
            packet.put("cell_csv_heading",selectedCsv.heading);
            packet.put("cell_csv_distance",Math.hypot(x-selectedCsv.x,y-selectedCsv.y));
            packet.put("cell_csv_turn_error",ShotPlanner.wrap180(yaw-selectedCsv.heading));
            packet.put("cell_csv_match",poseValid && atRow(selectedCsv,x,y,yaw)?1:0);
            packet.put("cell_csv_load_match",mech!=null
                    && loadMatches(selectedCsv,mech.countPollen,mech.countNectar)?1:0);
        }
        Canvas field=packet.fieldOverlay();
        MechController.drawFieldImage(field);
        drawCsvMarkers(field,table.viewRows(false,0),"#22A463",0.8);
        drawCsvMarkers(field,table.viewRows(false,1),"#2196F3",1.3);
        drawCsvMarkers(field,table.viewRows(true,0),"#B455D4",1.8);
        if (selectedCsv!=null) {
            field.setStroke("#FFC107").setStrokeWidth(2);
            MechController.strokeFieldCircle(field,selectedCsv.x,selectedCsv.y,3.0);
            double cx=MechController.fieldCx(selectedCsv.y),cy=MechController.fieldCy(selectedCsv.x);
            double angle=Math.toRadians(MechController.fieldCdeg(selectedCsv.heading));
            field.strokeLine(cx,cy,cx+6*Math.cos(angle),cy+6*Math.sin(angle));
        }
        MechController.drawRobotOn(field,x,y,yaw,poseValid);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
    private void showFiles() {
        telemetry.addData("CSV",files.error!=null?files.error:files.ready?files.id:"Opening...");
    }
    private void end(String why) {
        if (!active()) return;
        String shotStatus=mech.getShotNote();
        mech.cancelPractice();
        mech.setCellCalibrationTrial(false);
        planner.releasePractice();
        planner.cellSharedTrial(false);
        volley.end(now(),why);
        for (int i=0;i<2;i++) if (volley.lanes[i].initial>0) files.result(volley.result(i));
        note=why+(shotStatus==null || shotStatus.isEmpty()?"":" | "+shotStatus)
                +" | Verify actual launches and hits.";
        beltSince=0;
        waitRB=gamepad1.right_bumper;
    }
    private void grade(int tap) {
        if (tap==0) return;
        if (tap==LB || tap==RB) {
            int i=tap==LB?0:1;
            if (volley.lanes[i].initial>0 && !volley.lanes[i].confirmed) volley.selected=i;
            return;
        }
        int i=volley.selected;
        PracticeVolley.Lane l=volley.lanes[i];
        if (tap==X && !l.confirmed) {
            if (files.error!=null || !files.ready) { note="Log unavailable"; return; }
            l.confirmed=true;
            files.result(volley.result(i));
            launched[i]+=l.launched; made[i]+=l.scored;
            note=(i==0?"Pollen":"Nectar")+" saved "+l.scored+"/"+l.launched;
            if (volley.pending()) volley.selected=1-i;
        } else if (tap==UP || tap==DOWN || tap==LEFT || tap==RIGHT) {
            note=volley.edit(tap==UP?1:tap==DOWN?-1:0,tap==RIGHT?1:tap==LEFT?-1:0)
                    ?"Check values then X":"Check count limits. Hits cannot exceed launches.";
        }
    }

    private static ShotPlanner.Shot edit(ShotPlanner.Shot shot,int field,double change) {
        if (shot==null || !shot.valid) return shot;
        double rpm=shot.rpm,hood=shot.hoodDeg,turret=shot.turretDeg;
        if (field==0) rpm=Math.max(100,Math.min(6500,rpm+change));
        if (field==1) hood=Math.max(HoodMap.HOOD_MIN_DEG,Math.min(HoodMap.HOOD_MAX_DEG,hood+change));
        if (field==2) turret=Math.max(-105,Math.min(105,turret+change));
        return new ShotPlanner.Shot(true,turret,hood,rpm,shot.rangeIn,shot.bearingDeg,shot.confidencePct);
    }

    private void loadSeed(Pose pose) {
        double x=pose.x(),y=pose.y(),yaw=Math.toDegrees(pose.heading());
        if (selectedCsvExplicit && !atRow(selectedCsv,x,y,yaw)) {
            seedX=Double.NaN;
            note="Live pose must be within 2 in / 4 deg of selected CSV target";
            return;
        }
        int pc=mech.countPollen,nc=mech.countNectar;
        if (selectedCsvExplicit && pc+nc>0 && !loadMatches(selectedCsv,pc,nc)) {
            seedX=Double.NaN;
            note="Counted P/N differs from selected CSV load";
            return;
        }
        ShotPlanner.Target side=ShotPlanner.Target.AUDIENCE_SIDE;
        command[0]=planner.solve(ShotPlanner.Ball.POLLEN,side,x,y,yaw);
        command[1]=planner.solve(ShotPlanner.Ball.NECTAR,side,x,y,yaw);
        geometricGap=command[0].valid && command[1].valid
                ?Math.abs(ShotPlanner.wrap180(command[1].turretDeg-command[0].turretDeg))
                :Double.NaN;
        seed="planner";
        CellShotTable.Row row=selectedCsvExplicit && simultaneous?selectedCsv:
                table==null||!simultaneous?null:
                table.nearest(x,y,yaw,true,editLane,pc,nc);
        if (row!=null && pc+nc>0 && !loadMatches(row,pc,nc)) row=null;
        if (row!=null) {
            if (row.pollen!=null && command[0].valid) command[0]=row.pollen;
            if (row.nectar!=null && command[1].valid) command[1]=row.nectar;
            seed=row.source+(row.confirmed?" confirmed":" estimate");
        }
        if (!simultaneous && table!=null) {
            CellShotTable.Row p=table.nearest(x,y,yaw,false,0,pc,0,TRIAL_MODES[trialMode]);
            CellShotTable.Row n=table.nearest(x,y,yaw,false,1,0,nc,TRIAL_MODES[trialMode]);
            if (p!=null && pc>0 && p.plannedP!=pc) p=null;
            if (n!=null && nc>0 && n.plannedN!=nc) n=null;
            if (selectedCsvExplicit && selectedCsv!=null) {
                if (selectedCsv.pollen!=null) p=selectedCsv;
                if (selectedCsv.nectar!=null) n=selectedCsv;
            }
            if (p!=null && command[0].valid) command[0]=p.pollen;
            if (n!=null && command[1].valid) command[1]=n.nectar;
            seed=(p==null?"planner":p.source)+"/"+(n==null?"planner":n.source);
            if ((p!=null && p.finalSeed) || (n!=null && n.finalSeed)) seed+=" FINAL SEED";
        }
        if (simultaneous && command[0].valid && command[1].valid) {
            double shared=row!=null?row.turret:command[0].turretDeg
                    +.5*ShotPlanner.wrap180(command[1].turretDeg-command[0].turretDeg);
            command[0]=edit(command[0],2,shared-command[0].turretDeg);
            command[1]=edit(command[1],2,shared-command[1].turretDeg);
        }
        seedX=x;seedY=y;seedYaw=yaw;
        seedCountP=pc;seedCountN=nc;
        if (!selectedCsvExplicit) selectNearestCsv(pose);
        note="Loaded "+seed+" | check physical pose and settings";
    }

    private void tune(int tap) {
        if (tap==LB || tap==RB) { editLane=tap==LB?0:1; note=editLane==0?"Pollen selected":"Nectar selected"; return; }
        if (tap==X) { editField=(editField+1)%3; return; }
        if (tap!=UP && tap!=DOWN) return;
        double increment=editField==0?(gamepad2.left_trigger>.5?10:50)
                :editField==1?(gamepad2.left_trigger>.5?.1:.5)
                :(gamepad2.left_trigger>.5?.2:1);
        double delta=(tap==UP?1:-1)*increment;
        if (command[editLane]==null || !command[editLane].valid) { note="No valid shot at this pose"; return; }
        command[editLane]=edit(command[editLane],editField,delta);
        if (simultaneous && editField==2)
            command[1-editLane]=edit(command[1-editLane],2,delta);
        if (!seed.startsWith("manual from ")) seed="manual from "+seed;
    }
    private void shoot(Pose p) {
        if (files.error!=null || !files.ready) { note="Check CSV storage"; return; }
        if (moving || !mech.isSteadyEnoughToFire() || collecting || mech.practiceIndexBusy()
                || mech.getState()!=MechState.IDLE || turret.isZeroing() || !turret.isHomed()) {
            note="Release intake, wait for storage and stop. Tap A again."; return;
        }
        int pc=mech.countPollen,nc=mech.countNectar;
        if (pc+nc==0) { note="No inventory. Check the beds."; return; }
        if (pc!=seedCountP || nc!=seedCountN) {
            note="Load changed; verify P/N and click G2 left stick to reload CSV"; return;
        }
        if ((trialMode==0 && (editLane==0?pc!=1 || nc!=0:nc!=1 || pc!=0))
                || (trialMode==1 && (editLane==0?pc<1 || nc!=0:nc<1 || pc!=0))
                || (trialMode>=2 && (pc<1 || nc<1))) {
            note="Load must match "+TRIAL_MODES[trialMode]+" and selected lane"; return;
        }
        double yaw=Math.toDegrees(p.heading());
        if (!Double.isFinite(seedX) || Math.hypot(p.x()-seedX,p.y()-seedY)>2
                || Math.abs(ShotPlanner.wrap180(yaw-seedYaw))>4) {
            note="Pose changed; stop and click G2 left stick to reload CSV"; return;
        }
        if (simultaneous && pc>0 && nc>0 && !(geometricGap<=15)) {
            note="Barrel aims exceed 15 deg; choose another pose"; return;
        }
        ShotPlanner.Target side=ShotPlanner.Target.AUDIENCE_SIDE;
        planner.resetPracticePair();
        if (trialMode==2) planner.sequentialOnly();
        planner.cellSharedTrial(simultaneous && pc>0 && nc>0);
        if ((pc>0 && (command[0]==null || !command[0].valid))
                || (nc>0 && (command[1]==null || !command[1].valid))) {
            note="No valid command for loaded lane"; return;
        }
        planner.freezePractice(command,new int[]{0,0});
        ShotPlanner.FirePlan plan=planner.planForLoad(side,p.x(),p.y(),yaw,pc,nc);
        if ((simultaneous && pc>0 && nc>0
                && (plan.mode!=ShotPlanner.FireMode.SIMULTANEOUS || !plan.stationAverageTrial))
                || !planner.inHiveZone(side,p.x(),p.y())
                || !HiveGuard.reachable(plan,Math.min(105,TurretController.TURRET_LIMIT_DEG))
                || (vision.getRaisedTarget()!=null && vision.getRaisedTarget()!=side)) {
            planner.releasePractice();
            note="No reachable Red audience shot or shared aim. Reposition."; return;
        }
        volley=new PracticeVolley(++sequence,now(),p.x(),p.y(),yaw,volts(),pc,nc);
        shotDeadlineMs=volley.start+(trialMode==0?12000:20000);
        files.command(String.format(Locale.US,
                "%d,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.1f,%.2f,%.2f",
                sequence,seed.replace(',',' '),plan.mode,p.x(),p.y(),yaw,volts(),
                plan.pollen.valid?plan.pollen.hoodDeg:Double.NaN,
                plan.pollen.valid?plan.pollen.rpm:Double.NaN,
                plan.pollen.valid?plan.pollen.turretDeg:Double.NaN,
                plan.nectar.valid?plan.nectar.hoodDeg:Double.NaN,
                plan.nectar.valid?plan.nectar.rpm:Double.NaN,
                plan.nectar.valid?plan.nectar.turretDeg:Double.NaN,
                plan.mode==ShotPlanner.FireMode.SIMULTANEOUS?plan.sharedTurretDeg:Double.NaN));
        mech.logTrialEvent("Attempt "+sequence+" initial "+pc+"/"+nc+" "+plan.mode);
        mech.setPracticePollenOnly(pc>0 && nc==0);
        mech.setCombinedGains(AdaptivePollenSpeed.combinedProfile(volley.startV));
        mech.setAdaptiveStartVoltage(volley.startV);
        mech.setCellCalibrationTrial(true);
        if (trialMode==0) mech.startSetupSingle(editLane==1);
        else mech.setState(MechState.SHOOTING_HIVE);
        note="Firing | Y end | B brake";
    }

    @Override protected DrivePowers request(Pose p) {
        double yaw=Math.toDegrees(p.heading());
        liveX=p.x();liveY=p.y();liveYaw=yaw;
        mech.updatePose(p.x(),p.y(),yaw);
        vision.setPose(p.x(),p.y(),yaw);
        DrivePowers input=driveControl.command(gamepad1.left_stick_x,gamepad1.left_stick_y,
                gamepad1.right_stick_x,p.heading());
        boolean manualMoving=input.forward()!=0 || input.strafe()!=0 || input.turn()!=0;
        if (targetDrive.active() && (manualMoving || gamepad1.right_bumper)) {
            targetDrive.cancel("CSV drive cancelled by G1");
            note=targetDrive.status();
            mech.logTrialEvent(note);
            moving=false;
            return DrivePowers.zero();
        }
        moving=manualMoving || targetDrive.active();
        int b1=buttons(gamepad1),b2=buttons(gamepad2);
        int one=previous1==0?b1:0, two=previous2==0?b2:0;
        previous1=b1; previous2=b2;
        mech.logControls(gamepad1,gamepad2);
        if (!gamepad1.right_bumper) waitRB=false;
        if (active()) {
            if (moving || two==Y || now()>=shotDeadlineMs || files.error!=null)
                end(moving?"MOVE":two==Y?"MANUAL":files.error!=null?"LOG_ERROR":"TIMEOUT");
            return DrivePowers.zero();
        }
        boolean review=grading();
        if (review) grade(two);
        if (!review && !active() && !moving && !collecting) {
            if (command[0]==null && command[1]==null) loadSeed(p);
            else if (two==LEFT || two==RIGHT) browseCsv(p,two==RIGHT?1:-1);
            else if (two==LS) loadSeed(p);
            else if (two==RS) {
                trialMode=(trialMode+1)%TRIAL_MODES.length;
                simultaneous=trialMode==3;
                selectNearestCsv(p);
                loadSeed(p);
            }
            else {
                int before=editLane;
                tune(two);
                if (before!=editLane && !selectedCsvExplicit) selectNearestCsv(p);
            }
        }
        moving=manualMoving || targetDrive.active();
        boolean intake=gamepad1.right_bumper && !waitRB && !targetDrive.active();
        if (intake && !collecting && !mech.practiceIndexBusy()) {
            collecting=true;
            mech.setState(MechState.INTAKE_FIELD);
        } else if (!intake && collecting) {
            collecting=false;
            mech.setState(MechState.IDLE);
        }
        if (!intake && !moving && !mech.practiceIndexBusy() && mech.getState()==MechState.IDLE) {
            int count=mech.countPollen+mech.countNectar;
            if (one==UP && count<4) mech.countPollen++;
            if (one==DOWN && count<4 && mech.countNectar<3) mech.countNectar++;
            if (one==RIGHT && mech.countPollen>0) mech.countPollen--;
            if (one==LEFT && mech.countNectar>0) mech.countNectar--;
            if (one==X) mech.indexPollen();
            if (one==Y) mech.indexNectar();
        }
        if (!review && two==A && b1==0) shoot(p);
        if (review && two==A) note="Confirm results before the next shot";
        if (targetDrive.active()) {
            long driveNow=now();
            DrivePowers travel=targetDrive.update(p,driveNow);
            if (targetDrive.active() && driveNow-lastDriveTraceMs>=500) {
                lastDriveTraceMs=driveNow;
                mech.logTrialEvent(String.format(Locale.US,
                        "CSV drive pose %.2f/%.2f/%.1f cmd %.2f/%.2f/%.2f",
                        p.x(),p.y(),Math.toDegrees(p.heading()),
                        travel.forward(),travel.strafe(),travel.turn()));
            }
            Pose arrived=targetDrive.takeArrival();
            if (arrived!=null) {
                follower.hold(arrived);
                mech.logTrialEvent("CSV drive arrived " + arrived.x()+"/"+arrived.y());
            }
            if (!targetDrive.active()) {
                note=targetDrive.status();
                if (arrived==null) mech.logTrialEvent(note+" pose="
                        +p.x()+"/"+p.y()+"/"+Math.toDegrees(p.heading()));
            }
            moving=targetDrive.active();
            return travel;
        }
        double s=powerLimit();
        return new DrivePowers(input.forward()*s,input.strafe()*s,input.turn()*s);
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech==null) return;
        if (!enabled) {
            if (targetDrive.active()) targetDrive.cancel("CSV drive stopped by brake or pose gate");
            if (active()) end(stopping?"STOP":brakeHeld()?"BRAKE":"POSE_OR_LOOP");
            else mech.cancelPractice();
            collecting=false; resetButtons();
            return;
        }
        mech.setHiveDriveState(true,moving);
        mech.update();
        if (active()) {
            if (mech.correctPracticeAim(System.currentTimeMillis())) {
                shotDeadlineMs=Math.min(volley.start+24000,Math.max(shotDeadlineMs,now()+6000));
                mech.logTrialEvent("Cell turret trim cmd="+turret.getCommandedDeg()
                        +" encoder="+turret.getMeasuredDeg());
            }
            long ms=now();
            mech.practiceFrame(volley,files,ms,volts());
            if (mech.isFlowing()) {
                int ticks=belt.getCurrentPosition();
                if (beltSince==0 || Math.abs(ticks-anchorTicks)>=5) { beltSince=ms; anchorTicks=ticks; }
                else if (ms-beltSince>=750) end("BELT_STALL");
            } else beltSince=0;
            if (mech.countPollen+mech.countNectar==0) end("EMPTY");
            else if (mech.isOperationComplete()) end(mech.getOperationStatus().name());
        }
        telemetry.addData("Inventory","P %d N %d | %s",mech.countPollen,mech.countNectar,mech.intakeStatus());
        telemetry.addData("Cell mode",TRIAL_MODES[trialMode]);
        telemetry.addData("CSV drive",targetDrive.status());
        showCsvTarget(liveX,liveY,liveYaw);
        telemetry.addData("Seed",seed);
        telemetry.addData("Edit",(editLane==0?"Pollen":"Nectar")+" "+new String[]{"RPM","hood","turret"}[editField]);
        telemetry.addData("P command",command[0]==null||!command[0].valid?"invalid":
                String.format(Locale.US,"%.0f RPM H%.1f T%+.1f",command[0].rpm,command[0].hoodDeg,command[0].turretDeg));
        telemetry.addData("N command",command[1]==null||!command[1].valid?"invalid":
                String.format(Locale.US,"%.0f RPM H%.1f T%+.1f",command[1].rpm,command[1].hoodDeg,command[1].turretDeg));
        telemetry.addLine("G2 Left/Right browse + drive | LS load | RS mode | LB/RB lane");
        telemetry.addLine("G2 X field | Up/Down edit | LT fine | A fire");
        telemetry.addData("Last intake",mech.lastIntakeEvent());
        if (active()) {
            telemetry.addData("Aim",mech.hiveAimStatus());
            telemetry.addData("Shot",mech.hiveShotStatus());
            telemetry.addData("Turret cmd / enc", "%.1f / %.1f deg",
                    turret.getCommandedDeg(),turret.getMeasuredDeg());
        }
        if (grading()) {
            int i=volley.selected;
            PracticeVolley.Lane l=volley.lanes[i];
            telemetry.addData("Review","#%d %s | estimated %d | launched %d | scored %d",
                    volley.number,i==0?"POLLEN":"NECTAR",l.estimated,l.launched,l.scored);
            telemetry.addLine("G2 Up/down launched | Right/left scored | X save | LB P / RB N");
        }
        telemetry.addData("Confirmed hits / shots","P %d/%d | N %d/%d",made[0],launched[0],made[1],launched[1]);
        telemetry.addLine(note);
        showFiles();
        drawViz(liveX,liveY,liveYaw,Double.isFinite(liveX));
    }

    @Override public void stop() {
        stopping=true;
        started=false;
        targetDrive.cancel("CSV drive stopped");
        try { super.stop(); }
        finally {
            if (files!=null) files.close();
            if (mech!=null) mech.closeRunLog();
            if (vision!=null) { vision.stopDashboardStream(); vision.stop(); }
        }
    }
}
