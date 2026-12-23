package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.File;
import java.util.Iterator;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.RedStations;

/** Two-person data collection. No target macros and no automatic ball seeking. */
@TeleOp(name="Shot Practice RED",group="calibration")
public final class ShotPractice extends DriveOpMode {
    private static final int A=1,X=2,Y=4,LB=8,RB=16,UP=32,DOWN=64,LEFT=128,RIGHT=256;
    private final DriveController driveControl=new DriveController(0);
    private final RedStations.Selector station=new RedStations.Selector(0);
    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private MechController mech;
    private VoltageSensor sensor;
    private PracticeLog files;
    private PracticeVolley volley;
    private int previous1,previous2,sequence;
    private boolean moving,collecting,waitRB,stopping;
    private int anchorTicks;
    private long beltSince;
    private final int[] launched=new int[2], made=new int[2];
    private String note="G1 hold RB to collect. G2 tap A at rest.";
    private static long now() { return System.nanoTime()/1000000L; }
    private boolean active() { return volley!=null && volley.reason==null; }
    private boolean grading() { return volley!=null && !active() && volley.pending(); }

    @Override protected Pose initialPose() {
        return station.number()==0 ? Red.START : RedStations.pose(station.number());
    }
    @Override protected boolean brakeHeld() { return gamepad1.b || gamepad2.b; }
    @Override protected double powerLimit() { return gamepad1.left_trigger>.5?.35:1; }

    @Override public void init() {
        super.init();
        RobotHardware robot=new RobotHardware(hardwareMap,telemetry);
        planner=ShotPlanner.forPractice();
        turret=new TurretController(robot);
        vision=new VisionController(robot,planner);
        mech=new MechController(robot,vision,planner,turret);
        mech.requireHiveSide(ShotPlanner.Target.AUDIENCE_SIDE);
        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.initPositions(true);
        turret.zeroForRedMap();
        mech.setState(MechState.IDLE);
        Iterator<VoltageSensor> sources=hardwareMap.voltageSensor.iterator();
        if (sources.hasNext()) sensor=sources.next();
        files=new PracticeLog(new File(AppUtil.FIRST_FOLDER,"ShotPractice"));
        mech.startRunLog("Practice_"+files.id.replace('-','_'));
        mech.logTrialEvent("CSV "+files.id);
        belt=robot.conveyorMot;
    }

    private com.qualcomm.robotcore.hardware.DcMotor belt;
    @Override public void init_loop() {
        if (station.update(gamepad1.dpad_left,gamepad1.dpad_right)) resetInitialPose();
        super.init_loop();
        vision.serviceDashboardStream();
        turret.update();
        Pose p=initialPose();
        telemetry.addData("G1 left/right", "%s (%.1f, %.1f) heading %.1f",
                station.number()==0?"Red start":"Station "+station.number(),p.x(),p.y(),Math.toDegrees(p.heading()));
        telemetry.addLine("G1 drive + RB intake | G2 A shoots | either B brakes");
        showFiles();
    }
    private static int buttons(Gamepad g) {
        return (g.a?A:0)|(g.x?X:0)|(g.y?Y:0)|(g.left_bumper?LB:0)|(g.right_bumper?RB:0)
                |(g.dpad_up?UP:0)|(g.dpad_down?DOWN:0)|(g.dpad_left?LEFT:0)|(g.dpad_right?RIGHT:0);
    }
    private void resetButtons() {
        previous1=buttons(gamepad1); previous2=buttons(gamepad2);
        waitRB=gamepad1.right_bumper;
    }
    @Override public void start() { resetButtons(); }
    private double volts() {
        try {
            double v=sensor==null?Double.NaN:sensor.getVoltage();
            return v>0 && Double.isFinite(v)?v:Double.NaN;
        } catch (RuntimeException e) { return Double.NaN; }
    }
    private void showFiles() {
        telemetry.addData("CSV",files.error!=null?files.error:files.ready?files.id:"Opening...");
    }
    private void end(String why) {
        if (!active()) return;
        mech.cancelPractice();
        volley.end(now(),why);
        for (int i=0;i<2;i++) if (volley.lanes[i].initial>0) files.result(volley.result(i));
        note=why+" | Verify actual launches and hits.";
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
    private void shoot(Pose p) {
        if (files.error!=null || !files.ready) { note="Check CSV storage"; return; }
        if (moving || !mech.isSteadyEnoughToFire() || collecting || mech.practiceIndexBusy()
                || mech.getState()!=MechState.IDLE || turret.isZeroing() || !turret.isHomed()) {
            note="Release intake, wait for storage and stop. Tap A again."; return;
        }
        int pc=mech.countPollen,nc=mech.countNectar;
        if (pc+nc==0) { note="No inventory. Check the beds."; return; }
        double yaw=Math.toDegrees(p.heading());
        ShotPlanner.Target side=ShotPlanner.Target.AUDIENCE_SIDE;
        planner.resetPracticePair();
        ShotPlanner.FirePlan plan=planner.planForLoad(side,p.x(),p.y(),yaw,pc,nc);
        if (!planner.inHiveZone(side,p.x(),p.y()) || !HiveGuard.reachable(plan,Math.min(105,TurretController.TURRET_LIMIT_DEG))
                || (vision.getRaisedTarget()!=null && vision.getRaisedTarget()!=side)) {
            note="No reachable Red audience shot. Reposition."; return;
        }
        volley=new PracticeVolley(++sequence,now(),p.x(),p.y(),yaw,volts(),pc,nc);
        mech.logTrialEvent("Attempt "+sequence+" initial "+pc+"/"+nc+" "+plan.mode);
        mech.setState(MechState.SHOOTING_HIVE);
        note="Firing | Y end | B brake";
    }

    @Override protected DrivePowers request(Pose p) {
        double yaw=Math.toDegrees(p.heading());
        mech.updatePose(p.x(),p.y(),yaw);
        vision.setPose(p.x(),p.y(),yaw);
        DrivePowers input=driveControl.command(gamepad1.left_stick_x,gamepad1.left_stick_y,
                gamepad1.right_stick_x,p.heading());
        moving=input.forward()!=0 || input.strafe()!=0 || input.turn()!=0;
        int b1=buttons(gamepad1),b2=buttons(gamepad2);
        int one=previous1==0?b1:0, two=previous2==0?b2:0;
        previous1=b1; previous2=b2;
        mech.logControls(gamepad1,gamepad2);
        if (!gamepad1.right_bumper) waitRB=false;
        if (active()) {
            if (moving || two==Y || now()-volley.start>=12000 || files.error!=null)
                end(moving?"MOVE":two==Y?"MANUAL":files.error!=null?"LOG_ERROR":"TIMEOUT");
            return DrivePowers.zero();
        }
        boolean review=grading();
        if (review) grade(two);
        boolean intake=gamepad1.right_bumper && !waitRB;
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
        double s=powerLimit();
        return new DrivePowers(input.forward()*s,input.strafe()*s,input.turn()*s);
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech==null) return;
        if (!enabled) {
            if (active()) end(stopping?"STOP":brakeHeld()?"BRAKE":"POSE_OR_LOOP");
            else mech.cancelPractice();
            collecting=false; resetButtons();
            return;
        }
        mech.setHiveDriveState(true,moving);
        mech.update();
        if (active()) {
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
        telemetry.addData("Last intake",mech.lastIntakeEvent());
        if (active()) {
            telemetry.addData("Aim",mech.hiveAimStatus());
            telemetry.addData("Shot",mech.hiveShotStatus());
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
    }

    @Override public void stop() {
        stopping=true;
        try { super.stop(); }
        finally {
            if (files!=null) files.close();
            if (mech!=null) mech.closeRunLog();
            if (vision!=null) { vision.stopDashboardStream(); vision.stop(); }
        }
    }
}
