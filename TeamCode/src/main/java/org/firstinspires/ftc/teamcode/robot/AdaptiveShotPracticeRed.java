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
import org.firstinspires.ftc.teamcode.calibration.ShotFrames;

/** Two-person data collection. No target macros and no automatic ball seeking. */
@TeleOp(name="Adaptive Shot Practice RED",group="calibration")
public final class AdaptiveShotPracticeRed extends DriveOpMode {
    private static final int A=1,X=2,Y=4,LB=8,RB=16,UP=32,DOWN=64,LEFT=128,RIGHT=256;
    private final DriveController driveControl=new DriveController(0);
    private final RedStations.Selector station=new RedStations.Selector(0);
    private final PracticePose.Tracker tracker=new PracticePose.Tracker();
    private PracticePose savedPose;
    private boolean resume,initY,initLB,initG2LB,stationTrial,dualArmed,armedMovingTrial,dualVolleyTrial;
    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private MechController mech;
    private VoltageSensor sensor;
    private com.qualcomm.robotcore.hardware.DcMotorEx pollenWheel,nectarWheel;
    private boolean nectarPidfSelected,nectarBenchGains;
    private boolean pollenPidfSelected,benchGains;
    private boolean pollenPidfChanged,nectarPidfChanged;
    private long practiceDeadline;
    private static final int FAILED=512,UNKNOWN=1024,UNDO=2048,SAVE=4096;
    private static final String[] MODES={"ADAPTIVE","BASELINE","PREVIOUS"};
    private final File root=new File(AppUtil.FIRST_FOLDER,"AdaptivePractice");
    private AdaptivePracticeLog files;
    private ShotFrames frames;
    private AdaptiveShotModel model;
    private ShotFeedback feedback;
    private int selection,mode,atEndP,atEndN;
    private boolean initX,checkCounts;
    private int aimTrims,feedRecoveriesLogged;
    private int dualTrialExitBaseline;
    private long dualTrialFirstExitAt=-1;
    private boolean approachLogged;
    private long lastColorFrame,lastExitEvidence;
    private String timeoutDetail="";
    private long sessionStart,lastRow,lastAmps;
    private String modelStatus,lastInventory="",suggestP,suggestN,lastChange="";
    private final int[] unknown=new int[2],missed=new int[2];
    private PracticeVolley volley;
    private int previous1,previous2,sequence;
    private boolean moving,collecting,waitRB,stopping;
    private int anchorTicks;
    private long beltSince;
    private final int[] launched=new int[2], made=new int[2];
    private String note="G1 hold RB to collect. G2 tap A at rest.";
    private static long now() { return System.nanoTime()/1000000L; }
    private boolean active() { return volley!=null && volley.reason==null; }
    private boolean grading() { return volley!=null && !active(); }

    @Override protected Pose initialPose() {
        if (resume) return new Pose(savedPose.x,savedPose.y,Math.toRadians(savedPose.heading));
        return station.number()==0 ? Red.START : RedStations.pose(station.number());
    }
    @Override protected boolean brakeHeld() { return gamepad1.b || gamepad2.b; }
    @Override protected double powerLimit() { return gamepad1.left_trigger>.5?.35:1; }

    @Override public void init() {
        savedPose=PracticePose.read(root);
        super.init();
        RobotHardware robot=new RobotHardware(hardwareMap,telemetry);
        pollenWheel=robot.pollenShootingMot;
        nectarWheel=robot.nectarShootingMot;
        planner=ShotPlanner.forPractice();
        planner.lockSequential();
        turret=new TurretController(robot);
        vision=new VisionController(robot,planner);
        mech=new MechController(robot,vision,planner,turret);
        mech.enableAdaptiveIntake();
        mech.enablePracticePollenControl();
        initLB=gamepad1.left_bumper;
        initG2LB=gamepad2.left_bumper;
        mech.requireHiveSide(ShotPlanner.Target.AUDIENCE_SIDE);
        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.initPositions(true);
        turret.zeroForPreparedPractice();
        mech.setState(MechState.IDLE);
        Iterator<VoltageSensor> sources=hardwareMap.voltageSensor.iterator();
        if (sources.hasNext()) sensor=sources.next();
        selectModel();
        belt=robot.conveyorMot;
    }

    private void selectModel() {
        mode=selection;
        model=new AdaptiveShotModel();
        modelStatus="Factory RED map";
        if (mode!=1) {
            try {
                String data=new AdaptiveModelStore(root).load(mode==2);
                if (data!=null) {
                    model=AdaptiveShotModel.fromJson(data);
                    modelStatus="Revision "+model.revision;
                } else if (mode==2) {
                    mode=1;
                    modelStatus="No previous model. Baseline only.";
                }
            } catch (java.io.IOException | IllegalArgumentException error) {
                mode=1;
                modelStatus="Checkpoint invalid. Baseline only.";
            }
        }
    }
    private void suggestions() {
        suggestP=PracticeCoverage.suggest(model,0);
        suggestN=PracticeCoverage.suggest(model,1);
    }
    private com.qualcomm.robotcore.hardware.DcMotor belt;
    @Override public void init_loop() {
        if (station.update(gamepad1.dpad_left,gamepad1.dpad_right)) {
            resume=false;
            stationTrial=false;
            resetInitialPose();
        } else if (gamepad1.y && !initY && savedPose!=null) {
            resume=!resume;
            stationTrial=false;
            resetInitialPose();
        }
        initY=gamepad1.y;
        if (gamepad1.left_bumper && !initLB) mech.togglePracticePollenTicks();
        initLB=gamepad1.left_bumper;
        super.init_loop();
        vision.serviceDashboardStream();
        turret.update();
        Pose p=initialPose();
        telemetry.addData("G1 left/right", "%s (%.1f, %.1f) heading %.1f",
                resume?"RESUME":station.number()==0?"Red start":"Station "+station.number(),
                p.x(),p.y(),Math.toDegrees(p.heading()));
        if (savedPose==null) telemetry.addLine("No valid saved pose. Match the station to robot center.");
        else telemetry.addData("G1 Y toggle resume","%.1f, %.1f @ %.1f | only if unmoved",
                savedPose.x,savedPose.y,savedPose.heading);
        telemetry.addLine("G1 drive + RB intake | G2 A shoots | either B brakes");
        telemetry.addData("G1 LB Pollen storage","%d ticks | tap to switch",mech.practicePollenTicks());
        telemetry.addData("Nectar storage","%d ticks | reverse %d ms | third skips index",mech.practiceNectarTicks(),mech.practiceNectarReverseMs());
        if (gamepad2.x && !initX) { selection=(selection+1)%MODES.length; selectModel(); }
        initX=gamepad2.x;
        stationTrial=mode==0 && station.number()>0 && !resume;
        boolean canArmDual=mode==0 && station.number()>0 && !resume;
        if (!canArmDual) dualArmed=false;
        else if (gamepad2.left_bumper && !initG2LB) dualArmed=!dualArmed;
        initG2LB=gamepad2.left_bumper;
        if (dualArmed) planner.unlockSequential();
        else planner.lockSequential();
        planner.stationAverageTrial(stationTrial,p.x(),p.y());
        telemetry.addData("G2 X mode",MODES[mode]+" | "+modelStatus);
        telemetry.addData("G2 LB shot trial",canArmDual?(dualArmed?"ARMED | P only, N only, or mixed | drive up to 35%":"OFF | tap to arm"):
                "Unavailable | select a station in ADAPTIVE");
        telemetry.addData("Station trial",stationTrial
                ? (dualArmed?"SINGLE LANE OR MIXED SHARED/SEQUENTIAL":"SEQUENTIAL")+" | P +75 RPM; St2 P H68 N H73; St3 N aim +2.2 | no learning" : "OFF");
    }
    private static int buttons(Gamepad g) {
        return (g.a?A:0)|(g.x?X:0)|(g.y?Y:0)|(g.left_bumper?LB:0)|(g.right_bumper?RB:0)
                |(g.dpad_up?UP:0)|(g.dpad_down?DOWN:0)|(g.dpad_left?LEFT:0)|(g.dpad_right?RIGHT:0)
                |(g.left_stick_button?FAILED:0)|(g.right_stick_button?UNKNOWN:0)
                |(g.left_trigger>.5?UNDO:0)|(g.right_trigger>.5?SAVE:0);
    }
    private void resetButtons() {
        previous1=buttons(gamepad1); previous2=buttons(gamepad2);
        waitRB=gamepad1.right_bumper;
    }
    @Override public void start() {
        resetButtons();
        sessionStart=now();
        files=new AdaptivePracticeLog(root,model.toJson(),MODES[mode]);
        Pose p=initialPose();
        stationTrial=mode==0 && station.number()>0 && !resume;
        dualArmed=dualArmed && mode==0 && station.number()>0 && !resume;
        if (dualArmed) planner.unlockSequential();
        else planner.lockSequential();
        planner.stationAverageTrial(stationTrial,p.x(),p.y());
        event("START",(resume?"RESUME":"station "+station.number())+" "+MODES[mode]+" "+modelStatus
                +" x="+p.x()+" y="+p.y()+" heading="+Math.toDegrees(p.heading())
                +" stationTrial="+stationTrial+" dualArmed="+dualArmed);
        event("POLLEN_STORAGE","index_ticks="+mech.practicePollenTicks()+" reverse_ms="+IntakeController.REVERSE_MS);
        event("NECTAR_STORAGE","index_ticks="+mech.practiceNectarTicks()+" reverse_ms="+mech.practiceNectarReverseMs()+" third_index=SKIP");
        suggestions();
    }
    private double volts() {
        try {
            double v=sensor==null?Double.NaN:sensor.getVoltage();
            return v>0 && Double.isFinite(v)?v:Double.NaN;
        } catch (RuntimeException e) { return Double.NaN; }
    }
    private static String clean(String s) {
        return s.replace(',',' ').replace('\n',' ').replace('\r',' ').replace('"',' ');
    }
    private void event(String what,String detail) {
        if (files!=null) files.row("events",(now()-sessionStart)+","+(volley==null?0:sequence)+","+what+","+clean(detail));
    }
    private void inventory(String source) {
        String row=mech.countPollen+","+mech.countNectar+","+mech.getState()+","
                +clean(mech.intakeStatus()+" pass="+mech.isPassOpen()+" "+mech.lastIntakeEvent());
        if (!row.equals(lastInventory)) {
            files.row("inventory",(now()-sessionStart)+","+row+" "+source);
            lastInventory=row;
        }
    }
    // The reverse preload uses the original motor configuration. Select
    // gains once on the first forward spin loop, never during intake.
    private void selectPollenPidf() {
        if (pollenPidfSelected || volley.lanes[0].initial==0 || mech.isShotLoading()) return;
        pollenPidfSelected=true;
        benchGains=AdaptivePollenSpeed.useBenchGains(volley.startV);
        boolean combined=AdaptivePollenSpeed.combinedProfile(volley.startV);
        boolean low=AdaptivePollenSpeed.lowLoadProfile(volley.startV);
        pollenPidfChanged=low || combined || benchGains;
        if (low) {
            pollenWheel.setVelocityPIDFCoefficients(AdaptivePollenSpeed.LOW_KP,AdaptivePollenSpeed.LOW_KI,0,AdaptivePollenSpeed.LOW_P_KF);
        } else if (combined) {
            pollenWheel.setVelocityPIDFCoefficients(3.20,.125,0,13.35);
        } else if (benchGains) {
            pollenWheel.setVelocityPIDFCoefficients(AdaptivePollenSpeed.KP,AdaptivePollenSpeed.KI,
                    AdaptivePollenSpeed.KD,AdaptivePollenSpeed.KF);
        }
        mech.setPracticeBenchGains(benchGains);
        event("POLLEN_PIDF","startV="+volley.startV+" profile="+(low?"LOADED_LOW":combined?"COMBINED":benchGains?"BENCH":"DEFAULT")
                +" "+pollenWheel.getPIDFCoefficients(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER));
    }

    private void selectNectarPidf() {
        if (nectarPidfSelected || volley.lanes[1].initial==0 || mech.isShotLoading()) return;
        nectarPidfSelected=true;
        // 1798074188255 trial 2 and dual run 1798074341439. Keep this
        // profile local to the practice supply range and forward shots.
        nectarBenchGains=AdaptivePollenSpeed.combinedProfile(volley.startV);
        boolean low=AdaptivePollenSpeed.lowLoadProfile(volley.startV);
        nectarPidfChanged=low || nectarBenchGains;
        if(low)nectarWheel.setVelocityPIDFCoefficients(AdaptivePollenSpeed.LOW_KP,AdaptivePollenSpeed.LOW_KI,0,AdaptivePollenSpeed.LOW_N_KF);
        else if (nectarBenchGains) nectarWheel.setVelocityPIDFCoefficients(3.20,.135,0,13.95);
        event("NECTAR_PIDF","startV="+volley.startV+" profile="+(low?"LOADED_LOW":nectarBenchGains?"COMBINED":"DEFAULT")
                +" "+nectarWheel.getPIDFCoefficients(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER));
    }

    private void restoreWheelPidf() {
        mech.setCombinedGains(false);
        mech.setPracticeBenchGains(false);
        if (pollenPidfChanged) {
            pollenWheel.setVelocityPIDFCoefficients(RobotHardware.SHOOTER_KP,RobotHardware.SHOOTER_KI,
                    RobotHardware.SHOOTER_KD,RobotHardware.SHOOTER_KF);
            pollenPidfChanged=false;
        }
        benchGains=false;
        pollenPidfSelected=false;
        if (nectarPidfChanged) {
            nectarWheel.setVelocityPIDFCoefficients(RobotHardware.SHOOTER_KP,RobotHardware.SHOOTER_KI,
                    RobotHardware.SHOOTER_KD,RobotHardware.SHOOTER_KF);
            nectarPidfChanged=false;
        }
        nectarBenchGains=false;
        nectarPidfSelected=false;
    }

    private void end(String why) {
        if (!active()) return;
        volley.end(now(),why);
        atEndP=mech.countPollen; atEndN=mech.countNectar;
        if ("TIMEOUT".equals(why)) {
            timeoutDetail=String.format(java.util.Locale.US,"%s | aim error %+.2f deg | trims %d",
                    mech.getShotNote(),turret.getSlipDeg(),aimTrims);
            event("TIMEOUT_DETAIL",timeoutDetail);
        }
        mech.cancelPractice();
        mech.setMovingDualTrial(false);
        restoreWheelPidf();
        mech.setPracticePollenOnly(false);
        planner.releasePractice();
        for (int i=0;i<2;i++) if (volley.lanes[i].initial>0)
            files.row("volleys",feedback.volleyRow(i,false));
        event("END",why);
        note=why+" | Grade in launch order per lane.";
        if (armedMovingTrial) note+=" Mark retained balls FAILED after a physical check.";
        beltSince=0;
        waitRB=gamepad1.right_bumper;
        previous2=buttons(gamepad2);
    }

    private void grade(int tap) {
        String outcome=null;
        switch (tap) {
            case LB: feedback.select(0); break;
            case RB: feedback.select(1); break;
            case UNDO: feedback.undo(); break;
            case X: outcome="HIT"; break;
            case Y: outcome="BOUNCE"; break;
            case UP: outcome="LONG"; break;
            case DOWN: outcome="SHORT"; break;
            case LEFT: outcome="LEFT"; break;
            case RIGHT: outcome="RIGHT"; break;
            case FAILED: outcome="FAILED"; break;
            case UNKNOWN: outcome="UNKNOWN"; break;
            case SAVE: confirm(); return;
            case A: note="Finish grading before shooting"; return;
            default: return;
        }
        if (outcome!=null && !feedback.add(outcome)) {
            note="Count limit. LT undo or adjust lane count.";
            event("GRADE_LIMIT",note);
            return;
        }
        note="Hold LB P / RB N + up/down to edit count";
        event("GRADE",feedback.summary(0)+" "+feedback.summary(1));
    }

    private void editCount(int lane,int step,boolean review) {
        if (review) {
            boolean changed=feedback.resize(lane,step);
            note=changed?"Review count corrected":"Check capacity or LT undo first";
            event(changed?"REVIEW_COUNT":"COUNT_LIMIT",feedback.summary(0)+" "+feedback.summary(1));
            return;
        }
        int p=mech.countPollen+(lane==0?step:0),n=mech.countNectar+(lane==1?step:0);
        if (!ShotFeedback.validLoad(p,n)) { note="Count limit. Remove wrong lane first."; return; }
        mech.countPollen=p;
        mech.countNectar=n;
        event("G2_COUNT","P "+p+" N "+n);
        inventory("G2");
        note="Check beds | P "+p+" N "+n;
    }

    private void confirm() {
        if (!feedback.complete()) { note="Label every ball first"; return; }
        if (files.error!=null || !files.ready) { note="Log unavailable"; return; }
        AdaptiveShotModel next=model.copy();
        lastChange="";
        for (int i=0;i<2;i++) if (volley.lanes[i].initial>0 || feedback.filled[i]>0) {
            files.row("volleys",feedback.volleyRow(i,true));
            for (int j=0;j<feedback.filled[i];j++) files.row("balls",feedback.ballRow(i,j));
            int oldRevision=next.revision;
            files.row("learning",feedback.update(i,next,mode!=1 && !stationTrial));
            AdaptiveShotModel.Correction c=next.predict(i,volley.x,volley.y,volley.yaw,volley.startV);
            lastChange+=(i==0?"P ":"N ")+(next.revision==oldRevision?"unchanged ":
                    String.format(java.util.Locale.US,"%+.1f RPM H%+.2f T%+.2f +%dms ",
                            c.rpm,c.hood,c.turret,c.recoveryMs));
            launched[i]+=feedback.launched(i);
            made[i]+=feedback.count(i,"HIT");
            unknown[i]+=feedback.count(i,"UNKNOWN");
            missed[i]=launched[i]-made[i]-unknown[i];
        }
        int p=feedback.remaining(0,mech.countPollen,atEndP);
        int n=feedback.remaining(1,mech.countNectar,atEndN);
        boolean valid=ShotFeedback.validLoad(p,n);
        checkCounts|=!valid;
        if (valid) {
            mech.countPollen=p; mech.countNectar=n;
            inventory("RECONCILED");
        } else {
            collecting=false;
            mech.setState(MechState.IDLE);
            event("CHECK_COUNTS","P "+p+" N "+n);
        }
        event("CONFIRM","revision "+model.revision+" -> "+next.revision);
        files.commitModel(sequence,next);
        model=next;
        suggestions();
        note="Reviewed #"+sequence+" | revision "+model.revision;
        feedback=null;
        volley=null;
    }

    private void shoot(Pose p) {
        if (checkCounts) { note="Verify beds and counts, then tap G1 A before G2 A"; return; }
        if (files.error!=null || !files.ready) { note="Check CSV storage"; return; }
        if (files.savedAttempt<sequence) { note="Waiting for save. Tap A again."; return; }
        if ((!dualArmed && (moving || !mech.isSteadyEnoughToFire()))
                || (dualArmed && (mech.getSpeedInPerSec()>12 || mech.getTurnDegPerSec()>30))
                || collecting || mech.practiceIndexBusy()
                || mech.getState()!=MechState.IDLE || turret.isZeroing() || !turret.isHomed()) {
            note="Release intake and wait for storage; armed drive must stay below 12 in/s and 30 deg/s."; return;
        }
        int pc=mech.countPollen,nc=mech.countNectar;
        if (!ShotFeedback.validLoad(pc,nc) || pc+nc==0) { note="Check bed counts."; return; }
        if (stationTrial && (station.number()==0 || resume)) {
            note="Station trial needs a selected station"; return;
        }
        double yaw=Math.toDegrees(p.heading());
        ShotPlanner.Target side=ShotPlanner.Target.AUDIENCE_SIDE;
        planner.resetPracticePair();
        PracticeVolley attempt=new PracticeVolley(sequence+1,now(),p.x(),p.y(),yaw,volts(),pc,nc);
        ShotFeedback candidate=new ShotFeedback(attempt,planner,model);
        planner.freezePractice(candidate.target,candidate.delay);
        if (dualArmed) planner.trackPracticeMotion(p.x(),p.y(),yaw,attempt.startV,model);
        ShotPlanner.FirePlan plan=planner.planForLoad(side,p.x(),p.y(),yaw,pc,nc);
        if (dualArmed && !HiveGuard.armedPracticePlan(plan,pc,nc)) {
            planner.releasePractice();
            note="Armed trial needs a supported aim for loaded lane(s). Reposition."; return;
        }
        if (!dualArmed && plan.mode!=ShotPlanner.FireMode.SEQUENTIAL) {
            planner.releasePractice();
            note="Sequential shot plan required"; return;
        }
        if (!planner.inHiveZone(side,p.x(),p.y())) {
            planner.releasePractice();
            note="Outside supported Red audience shot zone. Reposition."; return;
        }
        if (!HiveGuard.reachable(plan,Math.min(105,TurretController.TURRET_LIMIT_DEG))
                || (vision.getRaisedTarget()!=null && vision.getRaisedTarget()!=side)) {
            planner.releasePractice();
            note="No reachable Red audience shot. Reposition."; return;
        }
        if(dualArmed) candidate.recordArmedStartPlan(plan);
        sequence++;
        if (frames!=null) frames.close();
        frames=new ShotFrames(files.frameFolder(sequence));
        frames.start();
        volley=attempt;
        aimTrims=feedRecoveriesLogged=0;
        approachLogged=false;
        timeoutDetail="";
        feedback=candidate;
        armedMovingTrial=dualArmed;
        dualVolleyTrial=plan.stationAverageTrial;
        dualTrialExitBaseline=mech.getPollenExits()+mech.getNectarExits();
        dualTrialFirstExitAt=-1;
        event("FIRE","Attempt "+sequence+" initial "+pc+"/"+nc+" "+plan.mode);
        event("POSE_TARGET",String.format(java.util.Locale.US,
                "Pedro %.2f,%.2f heading %.2f | P %.1f RPM H%.2f T%+.2f | N %.1f RPM H%.2f T%+.2f | %s",
                p.x(),p.y(),yaw,
                plan.pollen.valid?plan.pollen.rpm:0,plan.pollen.valid?plan.pollen.hoodDeg:0,
                plan.pollen.valid?plan.pollen.turretDeg:0,
                plan.nectar.valid?plan.nectar.rpm:0,plan.nectar.valid?plan.nectar.hoodDeg:0,
                plan.nectar.valid?plan.nectar.turretDeg:0,
                plan.mode==ShotPlanner.FireMode.SIMULTANEOUS
                        ?String.format(java.util.Locale.US,"shared T%+.2f",plan.sharedTurretDeg)
                         :pc>0 && nc>0?"sequential lanes":"single lane"));
        if (plan.stationAverageTrial)
            event("STATION_DUAL_TRIAL","station="+station.number()+" shared="+plan.sharedTurretDeg
                    +" pollen="+plan.pollen.turretDeg+" nectar="+plan.nectar.turretDeg
                    +" pollenRpm="+plan.pollen.rpm);
        else if(armedMovingTrial)
            event(pc>0 && nc>0?"ARMED_SEQUENTIAL_TRIAL":"ARMED_SINGLE_TRIAL",
                    pc>0 && nc>0?"POLLEN then NECTAR":pc>0?"POLLEN":"NECTAR");
        mech.setPracticePollenOnly(pc>0 && nc==0);
        mech.setCombinedGains(AdaptivePollenSpeed.combinedProfile(volley.startV));
        mech.setAdaptiveStartVoltage(volley.startV);
        mech.setMovingDualTrial(dualArmed);
        event("SPIN_BUDGET","aimSpin=PARALLEL startV="+volley.startV+" dualDelayMs="+AdaptivePollenSpeed.dualStartDelay(volley.startV));
        mech.setState(MechState.SHOOTING_HIVE);
        // Begin the already verified, frozen aim during the existing reverse
        // load. Keep the full settle, trim and wheel checks at release.
        if (pc>0 && nc==0 && mech.isShotLoading()) {
            turret.setTunedHive(true,false);
            turret.setPreparedPracticeDeg(plan.pollen.turretDeg,false);
        }
        practiceDeadline=volley.start+12000L
                +(stationTrial ? Math.max(0,pc+nc-2)*3000L : 0);
        note=dualArmed?"Armed firing | drive gently | G2 Y end | B brake":
                "Firing | right stick click confirms feeding lane empty | Y end | B brake";
    }

    @Override protected DrivePowers request(Pose p) {
        double yaw=Math.toDegrees(p.heading());
        mech.updatePose(p.x(),p.y(),yaw);
        vision.setPose(p.x(),p.y(),yaw);
        DrivePowers input=driveControl.command(gamepad1.left_stick_x,gamepad1.left_stick_y,
                gamepad1.right_stick_x,p.heading());
        moving=input.forward()!=0 || input.strafe()!=0 || input.turn()!=0;
        files.checkpoint(tracker.observe(now(),p.x(),p.y(),yaw,!moving && mech.stationaryForCheckpoint()));
        int b1=buttons(gamepad1),b2=buttons(gamepad2);
        int one=previous1==0?b1:0, two=previous2==0?b2:0;
        int modifier=b2&(LB|RB),direction=b2&~(LB|RB);
        boolean edit=(modifier==LB || modifier==RB) && (direction==UP || direction==DOWN)
                && (previous2==modifier || previous2==0);
        if (previous1!=b1 || previous2!=b2) event("BUTTONS","G1 "+b1+" G2 "+b2);
        previous1=b1; previous2=b2;

        if (!gamepad1.right_bumper) waitRB=false;
        if (checkCounts && (b1&RB)!=0 && one==RB) event("RB_BLOCKED","G1 verify beds and tap A");
        if (active()) {
            boolean drift=Math.hypot(p.x()-volley.x,p.y()-volley.y)>1
                    || Math.abs(Math.IEEEremainder(yaw-volley.yaw,360))>2;
            if (armedMovingTrial) {
                boolean loaded=mech.countPollen+mech.countNectar>0;
                ShotPlanner.FirePlan live=loaded?planner.planForLoad(ShotPlanner.Target.AUDIENCE_SIDE,
                        p.x(),p.y(),yaw,mech.countPollen,mech.countNectar):null;
                boolean limit=Math.hypot(p.x()-volley.x,p.y()-volley.y)>8
                        || Math.abs(Math.IEEEremainder(yaw-volley.yaw,360))>12
                        || mech.getSpeedInPerSec()>12 || mech.getTurnDegPerSec()>30
                        || !planner.inHiveZone(ShotPlanner.Target.AUDIENCE_SIDE,p.x(),p.y())
                        || (loaded && (!HiveGuard.reachable(live,Math.min(105,TurretController.TURRET_LIMIT_DEG))
                            || !HiveGuard.armedPracticePlan(live,mech.countPollen,mech.countNectar)));
                if (limit || two==Y || now()>=practiceDeadline || files.error!=null) {
                    end(limit?"MOTION_LIMIT":two==Y?"MANUAL":files.error!=null?"LOG_ERROR":"TIMEOUT");
                    return DrivePowers.zero();
                }
                if (!moving && two==UNKNOWN) {
                    int lane=mech.confirmPracticeLaneEmpty();
                    event("MANUAL_LANE_EMPTY",lane==0?"Rejected: stop feed and physically verify selected lane empty":
                            lane==1?"POLLEN operator confirmed empty":"NECTAR operator confirmed empty");
                    if (lane!=0) practiceDeadline=Math.min(volley.start+24000,
                            Math.max(practiceDeadline,now()+12000));
                }
                double s=Math.min(powerLimit(),.35);
                return new DrivePowers(input.forward()*s,input.strafe()*s,input.turn()*s);
            }
            if(!drift && !moving && two==UNKNOWN) {
                int lane=mech.confirmPracticeLaneEmpty();
                event("MANUAL_LANE_EMPTY",lane==0?"Rejected: no single active feeding lane":lane==1?"POLLEN operator confirmed empty":"NECTAR operator confirmed empty");
                if(lane!=0) practiceDeadline=Math.min(volley.start+24000,now()+12000);
            }
            if (drift || moving || two==Y || now()>=practiceDeadline || files.error!=null)
                end(drift?"DRIFT":moving?"MOVE":two==Y?"MANUAL":files.error!=null?"LOG_ERROR":"TIMEOUT");
            return DrivePowers.zero();
        }
        boolean review=grading();
        if (review && !edit) grade(two);
        boolean intake=gamepad1.right_bumper && !waitRB && !checkCounts;
        if (intake && !collecting && !mech.practiceIndexBusy()) {
            collecting=true;
            mech.setState(MechState.INTAKE_FIELD);
        } else if (!intake && collecting) {
            collecting=false;
            mech.setState(MechState.IDLE);
        }
        boolean idle=!intake && !moving && !mech.practiceIndexBusy() && mech.getState()==MechState.IDLE;
        if (edit) {
            if (review || (idle && b1==0)) editCount(modifier==LB?0:1,direction==UP?1:-1,review);
            else note="Stop and release intake to edit inventory";
        }
        if (!edit && !review && idle) {
            int count=mech.countPollen+mech.countNectar;
            if (one==UP && count<4) mech.countPollen++;
            if (one==DOWN && count<4 && mech.countNectar<3) mech.countNectar++;
            if (one==RIGHT && mech.countPollen>0) mech.countPollen--;
            if (one==LEFT && mech.countNectar>0) mech.countNectar--;
            if (checkCounts && one==A) { checkCounts=false; event("COUNTS","Verified"); }
            if (one!=0) inventory("G1");
            if (!checkCounts && one==X) mech.indexPollen();
            if (!checkCounts && one==Y) mech.indexNectar();
        }
        if (!review && two==A && (b1&~UNDO)==0) {
            shoot(p);
            if (!active()) event("REJECT",note);
        }
        if (review && two==A) note="Confirm results before the next shot";
        double s=powerLimit();
        return new DrivePowers(input.forward()*s,input.strafe()*s,input.turn()*s);
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech==null) return;
        if (!enabled) {
            if (!stopping && files!=null) files.checkpoint(tracker.invalidate());
            boolean storage=mech.practiceStorageTransaction();
            boolean transientDrive=!stopping && !brakeHeld()
                    && ("POSE_INVALID".equals(mechanismDisableReason()) || "LOOP_DELAY".equals(mechanismDisableReason()));
            if(!active() && transientDrive && mech.pausePracticeStorage()) {
                event("STORAGE_PAUSED",mechanismDisableReason()+" "+mech.intakeStatus());
                inventory("PAUSE_STORAGE");
                return; // Stop all motor outputs, retain transaction/timers/count.
            }
            if((storage || collecting) && !stopping) {
                checkCounts=waitRB=true;
                event("STORAGE_ABORTED",mechanismDisableReason()+" verify physical inventory");
            }
            if (active()) end(stopping?"STOP":brakeHeld()?"BRAKE":"POSE_OR_LOOP");
            else mech.cancelPractice();
            if (!stopping && files!=null && (brakeHeld() || collecting))
                inventory(brakeHeld()?"BRAKE":"PAUSE");
            collecting=false; resetButtons();
            return;
        }
        mech.setHiveDriveState(true,moving);
        if (active()) {
            selectPollenPidf();
            selectNectarPidf();
        }
        mech.update();
        if (active() && !approachLogged && Double.isFinite(turret.getPracticeOffsetDeg())) {
            approachLogged=true;
            event("TURRET_APPROACH",turret.diagnostic(System.currentTimeMillis(),turret.getMeasuredDeg()));
        }
        // The controller bounds corrections per aim target. A queued second
        // lane must neither disable recovery nor inherit an exhausted budget.
        if (active()) {
            long wall=System.currentTimeMillis();
            if (mech.correctPracticeAim(wall)) {
                aimTrims++;
                // Give an actual accepted correction time to reacquire and feed,
                // bounded by the existing24s overall practice ceiling.
                practiceDeadline=Math.min(volley.start+24000,Math.max(practiceDeadline,now()+6000));
                event("TURRET_TRIM","step="+aimTrims+" deadline_ms="+(practiceDeadline-volley.start)
                        +turret.diagnostic(wall,turret.getMeasuredDeg()));
            }
        }
        if(active() && mech.practiceFeedRecoverySequence()>feedRecoveriesLogged) {
            feedRecoveriesLogged=mech.practiceFeedRecoverySequence();
            practiceDeadline=Math.min(volley.start+24000,Math.max(practiceDeadline,now()+8000));
            event("FEED_RELOAD","sequence="+feedRecoveriesLogged+" deadline_ms="+(practiceDeadline-volley.start)
                    +" counts="+mech.countPollen+"/"+mech.countNectar);
        }
        long ms=now();
        if (active() && frames!=null) {
            if (mech.isFlowing()) frames.feeding(ms);
            frames.extendVolley(ms);
        }
        // Motor writes can delay the log sample. Replay deadlines with the
        // exact monotonic time passed to IntakeController.update instead.
        if (mech.intakeSample()!=null) files.row("intake",(ms-sessionStart)+","+mech.intakeSample()
                +","+(mech.intakeDecisionMs()-sessionStart));
        if (mech.intakeFault()) {
            event("INTAKE_STOP",mech.lastIntakeEvent());
            event("INTAKE_COLOR_FRAME",mech.practiceIntakeColorFrame());
            collecting=false;
            waitRB=true;
            checkCounts=true;
            mech.cancelPractice();
        }
        if(collecting && ms-lastColorFrame>=100 && mech.intakeSample()!=null) {
            event("INTAKE_COLOR_FRAME",mech.practiceIntakeColorFrame());
            lastColorFrame=ms;
        }
        inventory(active()?"VOLLEY":"LIVE");
        if (active() && !mech.practiceDipEvent().isEmpty())
            event("POLLEN_DIP","count="+mech.getPollenExits()+" "+mech.practiceDipEvent());
        if(active() && !mech.practiceDipDiagnostic().isEmpty())
            event("POLLEN_DIP_CHECK",mech.practiceDipDiagnostic());
        if(active() && !mech.practiceNectarDipDiagnostic.isEmpty())
            event("NECTAR_DIP_CHECK",mech.practiceNectarDipDiagnostic);
        if (active() || ms-lastRow>=((moving || collecting || mech.practiceIndexBusy())?200:2000)) {
            boolean amps=ms-lastAmps>=250;
            files.row("telemetry",mech.practiceRow(active()?volley:null,active()?feedback:null,ms,volts())
                    +","+(ms-sessionStart)+","+(amps?mech.practiceCurrents():",,")
                    +","+(mech.practicePollenCommand()>0?Double.toString(mech.practicePollenCommand()):"")
                    +","+(mech.practiceNectarCommand()>0?Double.toString(mech.practiceNectarCommand()):""));
            if (amps) lastAmps=ms;
            lastRow=ms;
        }
        if(active() && ms-lastExitEvidence>=120) {
            files.row("exit_evidence",mech.practiceExitEvidence(ms-sessionStart,volley,volts()));
            lastExitEvidence=ms;
        }
        if (active()) {
            if (mech.isFlowing()) {
                int ticks=belt.getCurrentPosition();
                if (beltSince==0 || Math.abs(ticks-anchorTicks)>=5) { beltSince=ms; anchorTicks=ticks; }
                else if (ms-beltSince>=750) end("BELT_STALL");
            } else beltSince=0;
            // In the one-pair trial a missed wheel dip must not retarget a
            // physically launched Nectar for an automatic second feed.
            boolean onePairTrial=dualVolleyTrial && volley.lanes[0].initial==1
                    && volley.lanes[1].initial==1;
            if (onePairTrial && dualTrialFirstExitAt<0
                    && mech.getPollenExits()+mech.getNectarExits()>dualTrialExitBaseline)
                dualTrialFirstExitAt=ms;
            if (onePairTrial && dualTrialFirstExitAt>=0
                    && ms-dualTrialFirstExitAt>=1000) end("DUAL_TRIAL_REVIEW");
            else if (mech.countPollen+mech.countNectar==0) end("EMPTY");
            else if (mech.isOperationComplete()) {
                if (mech.getOperationStatus()==MechController.OperationStatus.FAILED
                        && !mech.getShotNote().isEmpty())
                    event("FAIL_DETAIL",mech.getShotNote());
                end(mech.getOperationStatus().name());
            }
        }
        telemetry.addData("Inventory","P %d N %d | %s",mech.countPollen,mech.countNectar,mech.intakeStatus());
        telemetry.addData("Last intake",mech.lastIntakeEvent());
        if (active()) {
            if (armedMovingTrial) telemetry.addLine("If selected lane is physically empty but auto count missed, stop and tap G2 RS to hand off");
            telemetry.addData("Aim",mech.hiveAimStatus());
            telemetry.addData("Turret","cmd %+.2f measured %+.2f | trims %d",turret.getCommandedDeg(),
                    turret.getMeasuredDeg(),aimTrims);
            telemetry.addData("Shot",mech.hiveShotStatus());
            if (mech.practicePollenCommand()>0)
                telemetry.addData("Pollen motor request","%.0f RPM | %s",mech.practicePollenCommand(),
                        AdaptivePollenSpeed.combinedProfile(volley.startV)?"COMBINED":benchGains?"BENCH":"DEFAULT");
            if (mech.practiceNectarCommand()>0)
                telemetry.addData("Nectar motor request","%.0f RPM | COMBINED",mech.practiceNectarCommand());
            telemetry.addData("Estimated launches","P %d  N %d",mech.getPollenExits(),mech.getNectarExits());
            if (frames!=null) telemetry.addData("Flight frames",frames.status());
        } else if (grading()) {
            if (!timeoutDetail.isEmpty()) telemetry.addData("Timeout",timeoutDetail);
            telemetry.addData("Review","#%d %s | detected P %d N %d",sequence,
                    ShotFeedback.NAMES[volley.selected]+(feedback.complete()?" | RT confirm":""),
                    volley.lanes[0].estimated,volley.lanes[1].estimated);
            telemetry.addLine(feedback.summary(0)+" "+feedback.summary(1));
            telemetry.addLine("Extra ball: G2 hold LB(P)/RB(N) + D-pad Up before RT save");
            if (armedMovingTrial) telemetry.addLine("Retained ball: LS FAILED after physical check");
            telemetry.addLine("X hit | Y bounce | D-pad long/short/left/right");
            telemetry.addLine("LS failed | RS unknown | LB P / RB N | LT undo | RT save");
        } else {
            telemetry.addLine("G2 hold LB P / RB N + up/down to edit inventory");
            if (!lastChange.isEmpty()) telemetry.addData("Offsets at last shot",lastChange);
            telemetry.addData("Suggest P",suggestP);
            telemetry.addData("Suggest N",suggestN);
        }
        telemetry.addData("Hit/launch miss ?","P %d/%d %d ?%d | N %d/%d %d ?%d",
                made[0],launched[0],missed[0],unknown[0],made[1],launched[1],missed[1],unknown[1]);
        if (checkCounts) telemetry.addLine(grading()?"RB locked. Finish review then verify beds":
                "RB + shot locked. Release RB. Verify beds/counts. Tap G1 A, then G2 A to shoot.");
        else telemetry.addLine(note);
        telemetry.addData("Resume",files.poseSaved?"Pose saved":"Wait still in field");
        telemetry.addData(MODES[mode]+" r"+model.revision,files.status());
    }

    @Override public void stop() {
        stopping=true;
        try { super.stop(); }
        finally {
            if (frames!=null) frames.close();
            if (files!=null) {
                event("STOP",grading()?"UNCONFIRMED":"END");
                files.close();
            }
            if (vision!=null) { vision.stopDashboardStream(); vision.stop(); }
        }
    }
}
