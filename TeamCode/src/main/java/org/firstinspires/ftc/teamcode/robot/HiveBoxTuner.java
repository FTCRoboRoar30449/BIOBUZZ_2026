package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.*;
import java.io.File;
import java.io.IOException;

/** Stationary, driver-confirmed trials. No drive commands except zero. */
@TeleOp(name="Hive Six Box Tuner", group="calibration")
public class HiveBoxTuner extends OpMode {
    private final BoxCalibration data = new BoxCalibration();
    private final File log = new File(new File(AppUtil.FIRST_FOLDER,"RoboRoarLogs"),BoxCalibration.FILE);
    private Alliance side = Alliance.RED;
    private Ball ball = Ball.POLLEN;
    private RobotHardware robot;
    private ShooterAdapter solver;
    private MechController mech;
    private TurretController turret;
    private VisionController vision;
    private Follower odo;
    private final DcMotor[] drive = new DcMotor[4];
    protected boolean driving(){ return false; }
    protected boolean redOnly(){ return false; }
    private Gamepad operator(){ return driving()?gamepad2:gamepad1; }
    private boolean intakeButton(){ return driving()?gamepad2.x:gamepad1.y; }
    private final PracticeDrive driver=new PracticeDrive();
    private final HivePoseSync hiveSync=new HivePoseSync();
    private boolean lastLB,lastRB;
    private int box, field, previous, trialMark;
    private boolean anchored, live, pending, inhibitY, savedFire, savedSpin, started;
    private int savedGate;
    private double x,y,h, sx,sy,sh, rpm, angle, dr,dh,dt;
    private long deadline, stillSince;
    private boolean lastPreview;
    private double refX,refY,refH;
    private Shot base,command;
    private Target trialSide;
    private String note="Choose alliance before START", error="";
    private static final String[] FIELDS={"RPM","Hood","Pivot"};

    @Override public void init(){
        telemetry = new MultipleTelemetry(telemetry,FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap,telemetry);
        vision=new VisionController(robot,new ShooterAdapter(side));
        vision.initAprilTag();
        vision.beginHivePreview(false);
        odo = Constants.create(hardwareMap);
        String[] names={"LFMot","RFMot","LBMot","RBMot"};
        for(int i=0;i<4;i++) drive[i]=hardwareMap.get(DcMotor.class,names[i]);
        zeroDrive();
        try { data.load(log); } catch(IOException e){ error="CSV read failed: "+e.getMessage(); }
    }

    private void zeroDrive(){
        for(DcMotor m:drive) if(m!=null) m.setPower(0);
    }

    @Override public void init_loop(){
        if(gamepad1.dpad_left) side=Alliance.RED;
        if(!redOnly() && gamepad1.dpad_right) side=Alliance.BLUE;
        telemetry.addLine(redOnly()?"RED locked | deploy arm first":"G1 D-pad Left RED / Right BLUE | deploy arm first");
        telemetry.addData("Cruise","P %.0f%% N %.0f%%",100*MechController.INTAKE_POWER,100*MechController.NECTAR_INTAKE_POWER);
        if(driving()) telemetry.addLine("G2 left click at mark OR G1 right facing +Y at audience hive");
        telemetry.addData("Side",side);
        telemetry.addData("Limelight",vision.hiveCameraStatus());
        telemetry.addLine("Menu > Camera Stream | tap for snapshot");
        telemetry.addData("First center","%.0f,16 in @ 90 deg",BoxCalibration.x(side,0));
        telemetry.addData("Hits","P %d/6 N %d/6",data.count(side,Ball.POLLEN),data.count(side,Ball.NECTAR));
        telemetry.addLine(error);
    }

    @Override public void start(){
        solver=new ShooterAdapter(side);
        turret=new TurretController(robot);
        vision.endHivePreview();
        vision.setSetupShooter(solver);
        mech=new MechController(robot,vision,solver,turret);
        savedFire=MechController.FIRE_DURING_FIELD_INTAKE;
        savedSpin=MechController.PRE_SPIN_ENABLED;
        savedGate=MechController.GATE_FORCE;
        started=true;
        MechController.FIRE_DURING_FIELD_INTAKE=false;
        MechController.PRE_SPIN_ENABLED=false;
        MechController.GATE_FORCE=0;
        mech.initPositions(true);
        turret.zeroAtServoZero();
        previous=buttons();
        lastPreview=gamepad1.y;
        inhibitY=intakeButton();
        if(driving()){
            lastLB=gamepad1.left_bumper;
            lastRB=gamepad1.right_bumper;
            mech.startRunLog(redOnly()?"teleopredtest":"DriveShotPractice");
        }
        note="Place at marked center facing +Y. Click left stick to anchor.";
    }

    private int buttons(){
        Gamepad pad=operator();
        return (pad.a?1:0)|((driving()?pad.y:pad.x)?2:0)|(pad.left_stick_button?4:0)
                |(pad.right_stick_button?8:0)|(pad.back?16:0)
                |(pad.dpad_left?32:0)|(pad.dpad_right?64:0)
                |(pad.dpad_up?128:0)|(pad.dpad_down?256:0)
                |(pad.left_bumper?512:0)|(pad.right_bumper?1024:0)
                |(pad.left_trigger>.5?2048:0)|(pad.right_trigger>.5?4096:0);
    }

    private void tune(int key){
        double d=key==512 || key==2048 ? -1 : 1;
        boolean fine=key>=2048;
        if(field==0) dr=limit(dr+d*(fine?10:50),500);
        if(field==1) dh=limit(dh+d*(fine?.1:1),6);
        if(field==2) dt=limit(dt+d*(fine?.2:1),10);
    }
    private static double limit(double v,double cap){ return Math.max(-cap,Math.min(cap,v)); }
    private void clear(){dr=dh=dt=0;}

    private void record(boolean hit){
        String line=BoxCalibration.row(side,ball,trialMark,hit?"HIT":"MISS",sx,sy,sh,base,command,rpm,angle);
        try {
            data.save(log,line);
            android.util.Log.i("HiveBoxes",line);
            pending=false;
            error="";
            note=hit?(trialMark<0?"Off-mark hit logged only":"Hit saved. D-pad right for next mark.")
                    :"Miss saved. Adjust and tap A to retry.";
            if(hit) clear();
        } catch(IOException e){ error="Save failed. Retry result: "+e.getMessage(); }
    }

    private void end(boolean completed,String message){
        if(driving() && live) mech.practiceEvent("END "+message);
        mech.setState(MechState.IDLE);
        solver.setupTrial(null,null,null);
        live=false;
        pending=completed;
        note=message;
    }

    @Override public void loop(){
        long now=System.nanoTime()/1000000L;
        int buttons=buttons(), key=buttons & ~previous;
        previous=buttons;
        if(Integer.bitCount(key)!=1) key=0;
        boolean stop=gamepad1.b || operator().b;
        boolean preview=driving() && gamepad1.y && !lastPreview;
        lastPreview=gamepad1.y;
        boolean jogP=driving() && gamepad1.left_bumper && !lastLB;
        boolean jogN=driving() && gamepad1.right_bumper && !lastRB;
        lastLB=gamepad1.left_bumper;
        lastRB=gamepad1.right_bumper;
        boolean busy=driving() && mech.practiceIndexBusy();
        if(!intakeButton()) inhibitY=false;
        // The automatic index can be active while X is held. Only block a new
        // intake request while a manual index is finishing.
        if(stop || live || pending || (busy && mech.getState()!=MechState.INTAKE_FIELD))
            inhibitY=intakeButton();
        boolean intake=intakeButton() && !inhibitY;
        if(stop){
            end(false,"Stopped. Pending trial discarded.");
            if(driving()) mech.cancelPractice();
            key=0;
        }
        if(driving()){
            mech.logControls(gamepad1,gamepad2);
            driver.update(-gamepad1.left_stick_y,-gamepad1.left_stick_x,gamepad1.right_stick_x,
                    h,side,gamepad1.left_trigger>.5,anchored,stop,live,pending);
            if(driver.cancelled) end(false,"Shot cancelled. Center sticks before driving.");
            odo.manual(driver.forward,driver.strafe,driver.turn);
        }
        odo.update();
        if(!driving()) zeroDrive();
        if(driving()){
            boolean fixIdle=!live && !pending && !intake && !stop && !busy && !jogP && !jogN
                    && !driver.sticks && !gamepad1.y && buttons==0 && mech.getState()==MechState.IDLE;
            if(hiveSync.update(gamepad1.dpad_right,fixIdle,!anchored,odo,robot,turret,solver)){
                anchored=true;
                stillSince=0;
                note="Hive XY updated. Wait for READY.";
            }
            telemetry.addData("Limelight",vision.hiveCameraStatus());
            telemetry.addData("Hive XY",hiveSync.status());
        }
        Pose p=odo.pose();
        x=p.x(); y=p.y(); h=Math.toDegrees(p.heading());
        boolean ready="READY".equals(robot.pinpoint.getDeviceStatus().toString())
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
        if(!ready){
            anchored=false; stillSince=0; x=y=h=0;
            if(driving()) { odo.manual(0,0,0); zeroDrive(); }
        }
        if(driving() && (!anchored || stop || live || pending || driver.cancelled)) zeroDrive();
        boolean centered=!driving() || !driver.sticks;
        boolean idle=!stop && !live && !pending && !intake && !busy && !driver.cancelled;
        if(idle && (jogP || jogN)){
            if(jogP!=jogN && key==0 && centered && !intakeButton()){
                mech.setState(MechState.IDLE);
                boolean ok=jogP?mech.indexPollen():mech.indexNectar();
                note=ok?(jogP?"Indexing pollen":"Indexing nectar"):"Indexer busy";
            }
            idle=false;
        }
        int marks=driving()?PracticeDrive.MARKS:6;
        if(idle){
            if(key==32 || key==64){ box=(box+(key==32?marks-1:1))%marks; clear(); note="Move to mark or re-anchor there"; }
            if(key==2){ ball=ball==Ball.POLLEN?Ball.NECTAR:Ball.POLLEN; clear(); }
            if(key==128 || key==256) field=(field+(key==128?2:1))%3;
            if(key>=512) tune(key);
        }
        double mx=PracticeDrive.markX(side,box), my=PracticeDrive.markY(box);
        if(idle && key==4 && ready && centered && !intakeButton()){
            odo.setPose(new Pose(mx,my,Math.PI/2));
            anchored=true; stillSince=0; note="Anchored. Wait for READY.";
        }
        if(stillSince==0 || Math.hypot(x-refX,y-refY)>.35 || Math.abs(ShooterAdapter.wrap180(h-refH))>1){
            refX=x;refY=y;refH=h;stillSince=now;
        }
        boolean nearby=Math.hypot(x-mx,y-my)<=6;
        mech.updatePose(x,y,h);
        vision.setPose(x,y,h);
        mech.setHiveDriveState(ready && anchored,!centered);
        Target target=driving() && y>72 ? Target.SCORING_SIDE : Target.AUDIENCE_SIDE;
        Shot raw=solver.solve(ball,target,x,y,h);
        Shot suggested=driving()?data.practice(side,ball,box,x,y,h,raw):data.predict(side,ball,raw);
        Shot next=BoxCalibration.adjust(ball,suggested,dr,dh,dt);
        boolean allowed=anchored && ready && (nearby || driving()) && now-stillSince>=400 && turret.isHomed()
                && (!driving() || (driver.stopped() && !busy && !jogP && !jogN))
                && next.valid && Math.abs(next.turretDeg)<=TurretController.TURRET_LIMIT_DEG
                && Math.abs(next.rpm-raw.rpm)<=500 && Math.abs(next.hoodDeg-raw.hoodDeg)<=6
                && Math.abs(next.turretDeg-raw.turretDeg)<=10;
        if(pending && (key==8 || key==16)) record(key==8);
        boolean hoodJog=driving() && field==1 && key>=512;
        if((preview || hoodJog) && idle && !intakeButton() && !gamepad1.dpad_right
                && (buttons==0 || hoodJog) && mech.getState()==MechState.IDLE){
            Shot angles=solver.previewAngles(ball,target,x,y,h,ready && anchored,next,dh,dt);
            boolean turn=preview && turret.isHomed() && Double.isFinite(angles.turretDeg)
                    && Math.abs(angles.turretDeg)<=TurretController.TURRET_LIMIT_DEG;
            if(turn) turret.setTurretDeg(angles.turretDeg);
            if(ball==Ball.POLLEN) robot.hoodPollen.setPosition(HoodMap.pollenPos(angles.hoodDeg));
            else robot.hoodNectar.setPosition(HoodMap.nectarPos(angles.hoodDeg));
            note=String.format(java.util.Locale.US,"%s hood %.1f | %s | %s",ball,angles.hoodDeg,
                    turn?"pivot "+Math.round(angles.turretDeg):"pivot held",
                    !anchored?"manual":next.valid?"aim only":"table preview only");
            mech.practiceEvent(note+" XY "+x+" "+y+" heading "+h);
        } else if(preview && !live && !pending && !stop) {
            note="Release intake, index and other buttons before Y";
        }
        if(idle && key==1 && !intakeButton() && (!driving() || (!gamepad1.y && !gamepad1.dpad_right))){
            if(!allowed) {
                note=!anchored || !ready?"Anchor first":!next.valid?"No valid shot at this position":
                    !turret.isHomed() || Math.abs(next.turretDeg)>TurretController.TURRET_LIMIT_DEG?
                    "Check turret zero / turn chassis":"Stop, wait 400 ms and check trims";
                if(driving()) mech.practiceEvent("A blocked "+note);
            }
            else {
                trialMark=PracticeDrive.recordIndex(box,side,x,y);
                sx=x;sy=y;sh=h;base=raw;command=next;
                trialSide=target;
                solver.setupTrial(trialSide,ball,command);
                mech.startSetupSingle(ball==Ball.NECTAR);
                live=true; deadline=now+12000; rpm=angle=Double.NaN;
                note="Aiming and spooling | B stop";
            }
        }
        if(live && (!ready || !anchored || target!=trialSide || now>=deadline || Math.hypot(x-sx,y-sy)>.75
                || Math.abs(ShooterAdapter.wrap180(h-sh))>2)) end(false,"Trial cancelled: movement, pose or timeout");
        if(!live) mech.setState(intake?MechState.INTAKE_FIELD:MechState.IDLE);
        mech.update();
        double measured=RobotHardware.ticksPerSecToRpm(
                (ball==Ball.POLLEN?robot.pollenShootingMot:robot.nectarShootingMot).getVelocity());
        if(live){
            if(mech.isSetupFeeding() && Double.isNaN(rpm)){
                rpm=measured; angle=turret.getMeasuredDeg();
            }
            MechController.OperationStatus status=mech.getOperationStatus();
            if(status==MechController.OperationStatus.COMPLETED) end(true,"Click right stick HIT | BACK miss");
            else if(status!=MechController.OperationStatus.RUNNING) end(false,String.format(java.util.Locale.US,
                    "%s %.0f/%.0f RPM | %s",status,measured,command.rpm,mech.getShotNote()));
        }
        Shot display=live || pending ? command : next;
        telemetry.addLine(note);
        telemetry.addData("Hood commands","P %.4f N %.4f",robot.hoodPollen.getPosition(),robot.hoodNectar.getPosition());
        if(live) telemetry.addData("Feed check","%s | %.0f RPM / need %.0f for 120 ms",
                mech.practicePhase(),measured,command.rpm*MechController.SHOOTER_READY_TOLERANCE);
        telemetry.addData("Mark number","%s %s %d/%d %s | %d box hits",side,ball,box+1,marks,
                data.saved(side,ball,box)?"saved":"open",data.count(side,ball));
        telemetry.addData("Mark","%.2f, %.2f @ 90 | click left stick to anchor",mx,my);
        telemetry.addData("Pose","%.2f %.2f @ %.1f | %s",x,y,h,!ready?"Pinpoint unavailable":
                !anchored?"Anchor first":!nearby && !driving()?"Outside box":allowed?(nearby?"READY":"READY log only"):"Check aim / wait");
        telemetry.addData("Initial","%.0f rpm | hood %.1f | pivot %+.1f",raw.rpm,raw.hoodDeg,raw.turretDeg);
        telemetry.addData("Command","%.0f rpm | hood %.1f | pivot %+.1f",display.rpm,display.hoodDeg,display.turretDeg);
        telemetry.addData("Measured","%.0f rpm | turret %+.1f",measured,turret.getMeasuredDeg());
        telemetry.addData("Adjust","%s | RPM %+.0f hood %+.1f pivot %+.1f",FIELDS[field],dr,dh,dt);
        if(!error.isEmpty()) telemetry.addLine(error);
        if(driving()){
            telemetry.addData("Target", "%s | %s",target,live?(mech.isSetupFeeding()?"FEEDING":"AIM / SPIN"):pending?"MARK RESULT":busy?"INDEXING":intake?"INTAKE":"IDLE");
            telemetry.addData("Inventory","P%d N%d | gate %s",mech.countPollen,mech.countNectar,
                    mech.isPollenGateOpen()?"OPEN":"closed");
            telemetry.addData("Motor commands","intake %.0f%% belt %.0f%% | beds P %.3f N %.3f",
                    robot.intakeMot.getPower()*100,robot.conveyorMot.getPower()*100,
                    robot.conveyorPollen.getPosition(),robot.conveyorNectar.getPosition());
            telemetry.addLine(vision.intakeRaw());
            telemetry.addLine("G1 right fix XY, Y aim only, LT slow, LB P / RB N index | G2 X intake, Y ball, A shoot | B stop");
        } else telemetry.addLine("A shot | B cancel | hold Y intake | X ball");
        telemetry.addLine("L/R box | U/D setting | bumpers coarse | triggers fine");
    }

    @Override public void stop(){
        zeroDrive();
        if(!started) {
            if(vision!=null) vision.stop();
            return;
        }
        MechController.FIRE_DURING_FIELD_INTAKE=savedFire;
        MechController.PRE_SPIN_ENABLED=savedSpin;
        MechController.GATE_FORCE=savedGate;
        mech.stopAll();
        if(driving()) mech.closeRunLog();
        vision.stopDashboardStream();
        vision.stop();
    }
}

