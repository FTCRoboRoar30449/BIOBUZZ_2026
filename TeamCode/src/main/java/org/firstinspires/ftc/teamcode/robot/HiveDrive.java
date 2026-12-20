package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.IOException;
import java.util.EnumMap;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.ShooterBlue;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.HiveVolley.Preset;
import org.firstinspires.ftc.teamcode.robot.HiveVolley.Settings;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter.Alliance;

/** Manual G2 shots and one driver-requested trip to the shared close shot. */
public abstract class HiveDrive extends OpMode {
    abstract Alliance alliance();

    private RobotHardware robot;
    private MechController mech;
    private TurretController turret;
    private Follower follower;
    private boolean blue, scoopInhibit;
    private double heading;
    // Translation reaches full command at 80% stick travel.
    private static final double FULL_DRIVE_STICK=.80;
    private double driveCommand;
    private final EnumMap<Preset,Settings> shots=new EnumMap<>(Preset.class);
    private Preset selected=Preset.POLLEN_CLOSE;
    private String status="Ready";
    private String shotError="";
    private static final String SHOT_CONTROLS="G2 Y pollen close | Up then Y far | A + Down/Up nectar close/far";
    private String padHint="";

    private static final int A=1, B=2, X=4, LB=8, RB=16, LS=32, START=64,
            LEFT=128, UP=256, RIGHT=512, DOWN=1024, Y=2048,
            HOOD_UP=4096, HOOD_DOWN=8192;
    private static final int PAD=LEFT|UP|RIGHT|DOWN;
    private int old1, old2;
    private boolean shotLatched;
    private enum AutoStep { OFF, APPROACH, SETTLE, POLLEN, NECTAR }
    private AutoStep auto=AutoStep.OFF;
    private Pose goal;
    private long driveStarted, quietSince;
    private static final long DRIVE_TIMEOUT_MS=6500, SETTLE_MS=250;
    private static final double POSITION_TOL_IN=1.25, HEADING_TOL_DEG=3;

    private static int buttons(Gamepad g) {
        return (g.a?A:0)|(g.b?B:0)|(g.x?X:0)|(g.y?Y:0)|(g.left_bumper?LB:0)|(g.right_bumper?RB:0)
                |(g.left_stick_button?LS:0)|(g.start?START:0)
                |(g.dpad_left?LEFT:0)|(g.dpad_up?UP:0)|(g.dpad_right?RIGHT:0)|(g.dpad_down?DOWN:0)
                |(g.left_stick_y<-.7?HOOD_UP:0)|(g.left_stick_y>.7?HOOD_DOWN:0);
    }

    // Y fires on its rising edge. For far pollen hold Up before tapping Y.
    // Nectar still accepts either order. Never defer a shot past a stop.
    private Preset readShot(int g, int pressed, boolean inhibit) {
        int pad=g&PAD, lane=g&(A|Y);
        if (pad==0) {
            shotLatched=false;
            padHint="";
            return lane==Y && (pressed&Y)!=0 && !inhibit && !shots.isEmpty()
                    ? Preset.POLLEN_CLOSE : null;
        }
        if (shotLatched) return null;
        if (inhibit || shots.isEmpty() || (pad!=UP && pad!=DOWN) || lane==(A|Y)
                || (lane==Y && (pressed&Y)==0)) {
            shotLatched=true;
            padHint="Release D-pad. Use straight Up or Down and one button.";
            return null;
        }
        if (lane==0) {
            padHint=(pad==UP?"FAR":"CLOSE")+" ready to select: Y pollen / A nectar";
            return null;
        }
        shotLatched=true;
        padHint="";
        if (pad==DOWN) return lane==Y?Preset.POLLEN_CLOSE:Preset.NECTAR_CLOSE;
        return lane==Y?Preset.POLLEN_FAR:Preset.NECTAR_FAR;
    }

    private MatchState.Alliance team() { return blue?Blue.ALLIANCE:Red.ALLIANCE; }

    @Override public void init() {
        blue=alliance()==Alliance.BLUE;
        shots.clear();
        shotError="";
        try {
            shots.putAll(HiveVolley.readSettings(hardwareMap.appContext.getAssets().open(HiveVolley.CSV)));
        } catch (IOException e) {
            shotError="Shots disabled - "+HiveVolley.CSV+" "+e.getMessage();
        }
        robot=new RobotHardware(hardwareMap,telemetry,false);
        ShooterAdapter shooter=new ShooterAdapter(alliance());
        turret=new TurretController(robot);
        mech=new MechController(robot,new VisionController(robot,shooter),shooter,turret);
        mech.enableHiveDrive();
        mech.startRunLog("HiveDrive");
        if (shots.isEmpty()) mech.practiceEvent(shotError);
        mech.initPositions(MatchState.isFresh(team()) && MatchState.deployed);
        mech.armDeploy();
        follower=Constants.create(hardwareMap);
        old2=buttons(gamepad2);
        shotLatched=(old2&PAD)!=0;
    }

    @Override public void init_loop() {
        int g=buttons(gamepad2), pressed=g&~old2;
        old2=g;
        boolean inhibited=gamepad1.b || (g&(START|B))!=0;
        Preset choice=readShot(g,pressed,inhibited);
        if (choice!=null) selected=choice;
        if (!inhibited && !shots.isEmpty()) {
            int rpm=((pressed&RB)!=0?1:0)-((pressed&LB)!=0?1:0);
            int hood=((pressed&HOOD_UP)!=0?1:0)-((pressed&HOOD_DOWN)!=0?1:0);
            shots.get(selected).adjust(rpm,hood);
        }
        telemetry.addData("Hive Drive",alliance()+" | G1 A drives and fires BOTH");
        telemetry.addData("Start pose",MatchState.isFresh(team())?MatchState.summary(team()):(blue?Blue.START:Red.START).toString());
        telemetry.addLine(SHOT_CONTROLS);
        if (!padHint.isEmpty()) telemetry.addLine(padHint);
        telemetry.addLine("INIT only: LB/RB -/+50 RPM | left stick up/down +/-0.5 deg");
        telemetry.addData("Editing",shots.isEmpty()?shotError:shots.get(selected).toString());
        telemetry.addLine("Changes last this run. Clear arm for START.");
        telemetry.addLine("G1 RB or G2 X intake | B stops | G1 X scoop");
        telemetry.update();
    }

    @Override public void start() {
        Pose seed=blue?Blue.START:Red.START;
        if (MatchState.isFresh(team())) {
            mech.countPollen=MatchState.countPollen;
            mech.countNectar=MatchState.countNectar;
            mech.cellPollenIn=MatchState.cellPollenIn;
            mech.cellNectarIn=MatchState.cellNectarIn;
            seed=new Pose(MatchState.poseX,MatchState.poseY,Math.toRadians(MatchState.headingDeg));
        }
        follower.setPose(seed);
        auto=AutoStep.OFF;
        goal=closeGoal();
        heading=Double.isFinite(seed.heading()) ? seed.heading() : Math.PI/2;
        mech.setState(MechState.IDLE);
        old1=buttons(gamepad1);
        old2=buttons(gamepad2);
        shotLatched=(old2&PAD)!=0;
        padHint=shotLatched?"Release D-pad before shooting":"";
        scoopInhibit=gamepad1.x;
        for (Settings s:shots.values()) mech.practiceEvent("Preset "+s+" autoPivot="+s.autoPivot);
    }

    @Override public void loop() {
        int g1=buttons(gamepad1), g2=buttons(gamepad2);
        int one=g1&~old1, two=g2&~old2;
        old1=g1;
        old2=g2;
        boolean stop=((g1|g2)&B)!=0;
        boolean jam=(g2&LS)!=0;
        boolean request=(one&A)!=0 && (g1&START)==0 && !mech.hasMatchVolley();
        Preset choice=readShot(g2,two,stop || jam || request || auto!=AutoStep.OFF
                || (g2&START)!=0 || mech.hasMatchVolley());
        mech.logControls(gamepad1,gamepad2);
        if (stop) {
            scoopInhibit=true;
            cancelAll("Stopped");
            show();
            return;
        }
        if (auto!=AutoStep.OFF) {
            if (jam || steering()) {
                cancelAll(jam?"Beds dropped":"Driver override");
                if (jam) mech.dropBedsMomentarily();
                else drive();
            } else serviceAuto();
            show();
            return;
        }

        drive();
        if (!gamepad1.x) scoopInhibit=false;
        mech.setManualScoop(gamepad1.x && !scoopInhibit && !jam && !mech.bedsDropped());
        if ((two&LS)!=0) {
            mech.cancelPractice();
            mech.dropBedsMomentarily();
            status="Beds dropped";
        } else if (request && !jam) {
            beginAuto();
        } else if (choice!=null) {
            selected=choice;
            String blocked=mech.startMatchVolley(shots.get(choice));
            status=blocked==null?"G2 shot accepted":blocked;
            if (blocked!=null) mech.practiceEvent("G2 "+choice+" blocked "+blocked);
        } else if (!jam && !mech.hasMatchVolley() && !mech.bedsDropped()) {
            boolean intake=((one&RB)!=0 && (g1&START)==0) || ((two&X)!=0 && (g2&START)==0);
            if (intake) {
                boolean on=mech.getState()!=MechState.INTAKE_FIELD;
                mech.setState(on?MechState.INTAKE_FIELD:MechState.IDLE);
                status=on?"Intake on":"Intake off";
            } else if (mech.isDeployed() && (g2&START)==0) {
                if ((two&LB)!=0 && (g2&RB)==0) mech.indexPollen();
                if ((two&RB)!=0 && (g2&LB)==0) mech.indexNectar();
            }
        }

        mech.update();
        if (mech.hasMatchVolley() && mech.isOperationComplete()) {
            status=mech.getShotNote();
            mech.practiceEvent(selected+" "+status);
            mech.setState(MechState.IDLE);
        } else if ("Beds dropped".equals(status) && !mech.bedsDropped()) {
            status="Beds restored";
        }
        show();
    }

    // Blue has the same physical barrel offset. Translate by the separation
    // of the two hives instead of mirroring the robot and swapping barrels.
    private Pose closeGoal() {
        Settings p=shots.get(Preset.POLLEN_CLOSE), n=shots.get(Preset.NECTAR_CLOSE);
        if (p==null || n==null || p.redX!=n.redX || p.y!=n.y || p.headingDeg!=n.headingDeg
                || p.inches!=n.inches || Math.abs(p.autoPivot)>TurretController.TURRET_LIMIT_DEG
                || Math.abs(n.autoPivot)>TurretController.TURRET_LIMIT_DEG) return null;
        double shift=blue ? ShooterBlue.goalX(ShooterBlue.Target.AUDIENCE_SIDE)
                - ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE) : 0;
        return new Pose(p.redX+shift,p.y,Math.toRadians(p.headingDeg));
    }

    private boolean steering() {
        return Math.hypot(gamepad1.left_stick_x,gamepad1.left_stick_y)>.15
                || Math.abs(gamepad1.right_stick_x)>.15;
    }

    private boolean pinpointReady() {
        return "READY".equals(robot.pinpoint.getDeviceStatus().toString());
    }

    // The direct line is for the two audience rows only. Never cut across the hive.
    private boolean approachArea(Pose p) {
        return p!=null && p.x()>0 && p.x()<144 && p.y()>0 && p.y()<=48
                && Double.isFinite(p.heading());
    }

    private double gap(Pose p) { return Math.hypot(p.x()-goal.x(),p.y()-goal.y()); }

    private boolean onMark(Pose p) {
        return gap(p)<=POSITION_TOL_IN
                && Math.abs(Math.IEEEremainder(Math.toDegrees(p.heading()-goal.heading()),360))<=HEADING_TOL_DEG;
    }

    private void beginAuto() {
        Pose here=follower.pose();
        if (steering()) { status="Release sticks and tap A again"; return; }
        if (!mech.isDeployed() || mech.bedsDropped()) { status="Wait for arm and beds"; return; }
        if (!approachArea(goal)) { status="Check close CSV rows"; return; }
        if (!pinpointReady() || !approachArea(here)) { status="Check Pinpoint and audience-side pose"; return; }
        mech.setManualScoop(false);
        mech.cancelPractice();
        scoopInhibit=gamepad1.x;
        driveStarted=System.nanoTime()/1000000L;
        quietSince=-1;
        auto=AutoStep.APPROACH;
        status="Driving to close shot";
        mech.practiceEvent("G1 A from "+here+" to "+goal);
        if (onMark(here)) follower.manual(0,0,0);
        else if (gap(here)<POSITION_TOL_IN) follower.hold(goal);
        else follower.follow(Paths.line(here,goal).linear(here,goal)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(20.0)));
    }

    private void cancelAll(String reason) {
        if (auto!=AutoStep.OFF) mech.practiceEvent("G1 A "+auto+" "+reason);
        else if (mech.hasMatchVolley()) mech.practiceEvent("G2 "+selected+" cancelled "+reason+" "+mech.getShotNote());
        auto=AutoStep.OFF;
        driveCommand=0;
        mech.setManualScoop(false);
        mech.cancelPractice();
        if (turret.getCommandedDeg()!=0) turret.setTurretDeg(0);
        follower.manual(0,0,0);
        follower.update();
        status=reason;
    }

    private void fireAuto(Preset lane) {
        Settings settings=shots.get(lane);
        selected=lane;
        turret.setTurretDeg(settings.autoPivot);
        String blocked=mech.startMatchVolley(settings);
        if (blocked!=null) { cancelAll(blocked); return; }
        auto=lane.nectar?AutoStep.NECTAR:AutoStep.POLLEN;
        status="Auto "+auto;
    }

    private void serviceAuto() {
        long now=System.nanoTime()/1000000L;
        boolean approaching=auto==AutoStep.APPROACH || auto==AutoStep.SETTLE;
        if (approaching && now-driveStarted>=DRIVE_TIMEOUT_MS) {
            cancelAll("Drive timeout - no shot"); return;
        }
        if (auto!=AutoStep.APPROACH) follower.manual(0,0,0);
        updateDrivePose();
        Pose p=follower.pose();
        if (!pinpointReady() || !approachArea(p)) { cancelAll("Lost position"); return; }
        if (auto==AutoStep.APPROACH && !follower.following() && onMark(p)) {
            follower.manual(0,0,0);
            auto=AutoStep.SETTLE;
            status="Settling at close shot";
        }
        if (auto!=AutoStep.APPROACH && !onMark(p)) { cancelAll("Left shooting mark"); return; }
        if (auto==AutoStep.SETTLE) {
            if (!mech.isSteadyEnoughToFire()) quietSince=-1;
            else if (quietSince<0) quietSince=now;
            else if (now-quietSince>=SETTLE_MS) {
                fireAuto(Preset.POLLEN_CLOSE);
                if (auto==AutoStep.OFF) return;
            }
        } else if (!approaching && !mech.isSteadyEnoughToFire()) {
            cancelAll("Robot moving - shot stopped"); return;
        }
        mech.update();
        if (auto!=AutoStep.POLLEN && auto!=AutoStep.NECTAR) return;
        if (!mech.hasMatchVolley()) { cancelAll("Feed interrupted"); return; }
        if (!mech.isOperationComplete()) return;
        if (!mech.matchFeedCompleted()) { cancelAll(mech.getShotNote()); return; }
        mech.practiceEvent("G1 A "+selected+" feed complete");
        mech.setState(MechState.IDLE);
        if (auto==AutoStep.POLLEN) fireAuto(Preset.NECTAR_CLOSE);
        else cancelAll("Both timed feeds complete");
    }

    private void drive() {
        // Blue drivers face the opposite way. Rotate only the manual translation by 180 degrees.
        double stickSign=blue?1:-1;
        double ly=stickSign*gamepad1.left_stick_y, lx=stickSign*gamepad1.left_stick_x;
        double turn=gamepad1.right_stick_x;
        double h=follower.pose().heading();
        if (Double.isFinite(h)) heading=h;
        double c=Math.cos(heading), s=Math.sin(heading);
        double forward=ly*c+lx*s, lateral=-ly*s+lx*c;
        double travel=Math.hypot(forward,lateral);
        double scale=1/Math.max(FULL_DRIVE_STICK,travel);
        driveCommand=0;
        if (Math.abs(forward)>.15 || Math.abs(lateral)>.15 || Math.abs(turn)>.15) {
            driveCommand=travel*scale;
            follower.manual(forward*scale,lateral*scale,turn);
        } else follower.manual(0,0,0);
        updateDrivePose();
    }

    private void updateDrivePose() {
        follower.update();
        Pose p=follower.pose();
        if (Double.isFinite(p.heading())) heading=p.heading();
        if (Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading()))
            mech.updatePose(p.x(),p.y(),Math.toDegrees(p.heading()));
    }

    private void show() {
        telemetry.addData("Hive Drive "+alliance(),status);
        Pose p=follower.pose();
        telemetry.addData("Drive","%.2f, %.2f @ %.1f deg | %s",p.x(),p.y(),Math.toDegrees(heading),
                auto!=AutoStep.OFF?auto.name():"Manual");
        if (auto==AutoStep.OFF) telemetry.addData("Translation","%.0f%% stick | %.0f%% cmd | %.1f in/s",
                100*Math.hypot(gamepad1.left_stick_x,gamepad1.left_stick_y),
                100*driveCommand,mech.getSpeedInPerSec());
        if (goal!=null) telemetry.addData("G1 A","%.2f, %.2f @ %.0f | pivot cmd %.1f",
                goal.x(),goal.y(),Math.toDegrees(goal.heading()),turret.getCommandedDeg());
        telemetry.addData("Selected",shots.isEmpty()?shotError:shots.get(selected).toString());
        telemetry.addData("Shooter",mech.hiveShotStatus());
        telemetry.addData("Intake","%s | %.0f%% | gate %s",mech.getState(),
                100*robot.intakeMot.getPower(),mech.isPollenGateOpen()?"open":"closed");
        telemetry.addData("Inventory","P %d N %d",mech.countPollen,mech.countNectar);
        telemetry.addData("Belt","%.0f%% | beds P %.3f N %.3f | scoop %.3f",
                100*robot.conveyorMot.getPower(),robot.conveyorPollen.getPosition(),
                robot.conveyorNectar.getPosition(),robot.flowerIntake.getPosition());
        telemetry.addLine(SHOT_CONTROLS);
        if (!padHint.isEmpty()) telemetry.addLine(padHint);
        telemetry.addLine("G1 A drive + both | G1 RB / G2 X intake | B stop");
        telemetry.update();
    }

    @Override public void stop() {
        if (mech!=null) try { mech.stopAll(); } finally { mech.closeRunLog(); }
        if (turret!=null && turret.getCommandedDeg()!=0) turret.setTurretDeg(0);
        if (follower!=null) { follower.manual(0,0,0); follower.update(); }
    }
}
