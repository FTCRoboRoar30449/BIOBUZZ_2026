package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.RedStations;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.robot.BallSeek;
import org.firstinspires.ftc.teamcode.robot.BallDetector;
import org.firstinspires.ftc.teamcode.robot.DriveController;
import org.firstinspires.ftc.teamcode.robot.DriveOpMode;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.MechState;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;

/** The 2590c9c two-gamepad layout, shared by both alliances. */
public abstract class TeleopBase extends DriveOpMode {
    private boolean xHeldIntake;
    protected abstract boolean blueAlliance();
    protected boolean encoderlessTurret() {return false;}

    /** Use the intake and indexer tuning from Adaptive Shot Practice RED. See initialize(). */
    public static boolean ADAPTIVE_INTAKE_TUNING = true;
    private String adaptiveTuningError = "";

    private DriveController controller;
    private MechController mech;
    private VisionController vision;
    private ShotPlanner shooter;
    private TurretController turret;
    private Pose startPose, matchStart;
    private RedStations.Selector redStart;
    private boolean p1rb, seeking, driving;
    private String autoTarget;
    private long autoTargetMs, macroStartMs, lastSeekMs;
    private static final long MACRO_SETTLE_MS = 400;
    private final BallSeek seeker = new BallSeek();

    private boolean p1a, p1b, p1y, p1du, p1dd, p1dl;
    private boolean p2a, p2x, p2y, p2du, p2dd, p2dl, p2dr;
    private boolean p2lb, p2rb, p2bk, p2st, p2lt, p2rt, p2lsb;
    private boolean p2rsb;
    private boolean p1lsb, p1rsb;
    /** Degrees per click of the live Pollen hood trim. */
    public static double HOOD_TRIM_STEP_DEG = 0.5;

    @Override protected Pose initialPose() { return startPose; }

    @Override public void init() {
        super.init();
        boolean blue = blueAlliance();
        controller = new DriveController(blue ? Math.PI : 0);
        startPose = blue ? Blue.START : Red.START;
        RobotHardware robot = new RobotHardware(hardwareMap, telemetry);
        shooter = ShotPlanner.forTeleop(blue
                ? ShotPlanner.Alliance.BLUE : ShotPlanner.Alliance.RED);
        vision = new VisionController(robot, shooter);
        turret = new TurretController(robot);
        if(encoderlessTurret())turret.useEncoderlessCompetition();
        mech = new MechController(robot, vision, shooter, turret);
        // Competition teleop runs the intake and indexer tuning that Adaptive Shot Practice RED was
        // developed with: 200/175 tick storage travel instead of 250, a 500 ms Nectar reverse, and
        // closed-loop position indexing with bed verification. Set ADAPTIVE_INTAKE_TUNING false to
        // fall back to the shared open-loop settings.
        if (ADAPTIVE_INTAKE_TUNING) {
            // enablePractice refuses unless the intake is idle and throws if it is not. Never let
            // that take down the OpMode at init: fall back to the shared settings and say so.
            try {
                mech.useAdaptivePracticeTuning();
            } catch (IllegalArgumentException | IllegalStateException e) {
                ADAPTIVE_INTAKE_TUNING = false;
                adaptiveTuningError = e.getClass().getSimpleName();
            }
        }
        if (!blue) {
            mech.startRunLog("TeleopTuned");
            java.util.Iterator<com.qualcomm.robotcore.hardware.VoltageSensor> sensors =
                    hardwareMap.voltageSensor.iterator();
            mech.logHiveTests(sensors.hasNext() ? sensors.next() : null);
        }
        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.initPositions(true);
        if (blue) turret.zeroAtServoZero();
        else turret.zeroForRedMap();
        if (MatchState.isFresh(blue ? Blue.ALLIANCE : Red.ALLIANCE)) {
            startPose = new Pose(MatchState.poseX, MatchState.poseY, Math.toRadians(MatchState.headingDeg));
            mech.countPollen = MatchState.countPollen;
            mech.countNectar = MatchState.countNectar;
            mech.cellPollenIn = MatchState.cellPollenIn;
            mech.cellNectarIn = MatchState.cellNectarIn;
            MatchState.clear();
        }
        mech.setState(MechState.IDLE);
    }

    @Override public void init_loop() {
        if (!blueAlliance()) {
            if (redStart == null) {
                matchStart = startPose;
                redStart = new RedStations.Selector(0);
            }
            if (redStart.update(gamepad1.dpad_left,gamepad1.dpad_right)) {
                startPose = redStart.number()==0 ? matchStart : RedStations.pose(redStart.number());
                resetInitialPose();
            }
            telemetry.addData("Red INIT", "G1 D-pad left/right | %s (%.1f,%.1f) %.1f deg",
                    redStart.number()==0 ? "Match" : "Station " + redStart.number(),
                    startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        }
        super.init_loop();
        vision.serviceDashboardStream();
        telemetry.addData("Dashboard camera", vision.dashboardStatus());
        turret.update();
        telemetry.addData("Alliance", blueAlliance() ? "Blue" : "Red");
        telemetry.addData("Pollen RPM", "%s  (G2 right-stick-click to cycle)",
                ShooterRed.POLLEN_RPM_SOURCE);
        telemetry.addData("Shooter kF", "%.2f at %.2f V  (base %.2f)",
                mech.shooterKf(), mech.shooterVolts(), RobotHardware.SHOOTER_KF);
        telemetry.addData("Hood trim", "%+.1f deg  (G1 stick-click: L -, R +)",
                ShooterRed.HOOD_TRIM_POLLEN);
        if (mech.launchSamples() > 0) {
            telemetry.addData("Launch speed", "last %.0f/%.0f = %.1f%%  | worst %.1f%%  mean %.1f%%  n=%d",
                    mech.lastLaunchRpm(), mech.lastLaunchTargetRpm(), 100 * mech.lastLaunchRatio(),
                    100 * mech.worstLaunchRatio(), 100 * mech.meanLaunchRatio(), mech.launchSamples());
        } else {
            telemetry.addData("Launch speed", "no shots yet");
        }
        if (ADAPTIVE_INTAKE_TUNING) {
            telemetry.addData("Intake tuning", "adaptive P%d/N%d ticks, %d ms reverse",
                    mech.practicePollenTicks(), mech.practiceNectarTicks(),
                    mech.practiceNectarReverseMs());
        } else {
            telemetry.addData("Intake tuning", "SHARED 250 ticks%s",
                    adaptiveTuningError.isEmpty() ? "" : " - adaptive refused: " + adaptiveTuningError);
        }
        telemetry.addData("Turret", turret.getHomeMessage());
        telemetry.addLine("Arm deployed | G1 B drives to Garden | G2 B cancels");
    }

    @Override public void start() { captureButtons(); }

    private void captureButtons() {
        // Buttons held at START must be released before commanding motion or shots.
        p1a = gamepad1.a; p1b = gamepad1.b; p1y = gamepad1.y;
        p1rb = gamepad1.right_bumper;
        p1du = gamepad1.dpad_up; p1dd = gamepad1.dpad_down; p1dl = gamepad1.dpad_left;
        p2du = gamepad2.dpad_up; p2dd = gamepad2.dpad_down;
        p2dr = gamepad2.dpad_right; p2dl = gamepad2.dpad_left;
        p2lb = gamepad2.left_bumper; p2rb = gamepad2.right_bumper;
        p2bk = gamepad2.back; p2st = gamepad2.start; p2lsb = gamepad2.left_stick_button;
        p2rsb = gamepad2.right_stick_button;
        p2a = gamepad2.a; p2x = gamepad2.x; p2y = gamepad2.y;
        p2lt = gamepad2.left_trigger > .5; p2rt = gamepad2.right_trigger > .5;
    }

    @Override protected double powerLimit() {
        return gamepad1.left_trigger > .5 ? .35 : (seeking ? BallSeek.MAX_POWER : 1);
    }

    @Override protected boolean brakeHeld() { return gamepad2.b; }

    @Override protected DrivePowers request(Pose pose) {
        if (!blueAlliance()) mech.logControls(gamepad1, gamepad2);
        mech.updatePose(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        vision.setPose(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Alliance", blueAlliance() ? "Blue" : "Red");
        telemetry.addData("Pollen RPM", "%s  (G2 right-stick-click to cycle)",
                ShooterRed.POLLEN_RPM_SOURCE);
        telemetry.addData("Shooter kF", "%.2f at %.2f V  (base %.2f)",
                mech.shooterKf(), mech.shooterVolts(), RobotHardware.SHOOTER_KF);
        telemetry.addData("Hood trim", "%+.1f deg  (G1 stick-click: L -, R +)",
                ShooterRed.HOOD_TRIM_POLLEN);
        if (mech.launchSamples() > 0) {
            telemetry.addData("Launch speed", "last %.0f/%.0f = %.1f%%  | worst %.1f%%  mean %.1f%%  n=%d",
                    mech.lastLaunchRpm(), mech.lastLaunchTargetRpm(), 100 * mech.lastLaunchRatio(),
                    100 * mech.worstLaunchRatio(), 100 * mech.meanLaunchRatio(), mech.launchSamples());
        } else {
            telemetry.addData("Launch speed", "no shots yet");
        }
        if (ADAPTIVE_INTAKE_TUNING) {
            telemetry.addData("Intake tuning", "adaptive P%d/N%d ticks, %d ms reverse",
                    mech.practicePollenTicks(), mech.practiceNectarTicks(),
                    mech.practiceNectarReverseMs());
        } else {
            telemetry.addData("Intake tuning", "SHARED 250 ticks%s",
                    adaptiveTuningError.isEmpty() ? "" : " - adaptive refused: " + adaptiveTuningError);
        }
        boolean a1 = gamepad1.a && !p1a;
        boolean b1 = gamepad1.b && !p1b;
        boolean y1 = gamepad1.y && !p1y;
        if (a1) { driveToNearestShoot(); mech.setState(MechState.SHOOTING_HIVE); }
        if (y1) driveToPose(blueAlliance() ? Blue.PARK : Red.PARK, "PARK");
        if (b1) { driveToPose(blueAlliance() ? Blue.GARDEN : Red.GARDEN, "GARDEN"); mech.setState(MechState.INTAKE_FIELD); }
        p1a = gamepad1.a; p1b = gamepad1.b; p1y = gamepad1.y;

        // Live Pollen hood trim, for walking the hood in on the field. The 20 graded HITs all used
        // about 3 degrees flatter than POLLEN_HOOD says, so this is the axis worth exploring.
        boolean lsb1 = gamepad1.left_stick_button && !p1lsb;
        boolean rsb1 = gamepad1.right_stick_button && !p1rsb;
        if (lsb1) ShooterRed.HOOD_TRIM_POLLEN -= HOOD_TRIM_STEP_DEG;
        if (rsb1) ShooterRed.HOOD_TRIM_POLLEN += HOOD_TRIM_STEP_DEG;
        if (lsb1 || rsb1) {
            ShooterRed.HOOD_TRIM_POLLEN =
                    Math.max(-8, Math.min(8, ShooterRed.HOOD_TRIM_POLLEN));
            mech.logSeek(String.format(java.util.Locale.US,
                    "HOOD_TRIM_POLLEN=%.1f", ShooterRed.HOOD_TRIM_POLLEN));
        }
        p1lsb = gamepad1.left_stick_button; p1rsb = gamepad1.right_stick_button;

        boolean du1 = gamepad1.dpad_up && !p1du;
        boolean dd1 = gamepad1.dpad_down && !p1dd;
        boolean dl1 = gamepad1.dpad_left && !p1dl;
        if (du1) mech.addPartnerPollen();
        if (dd1) mech.addPartnerNectar();
        if (dl1) mech.resetCellCount();
        p1du = gamepad1.dpad_up; p1dd = gamepad1.dpad_down; p1dl = gamepad1.dpad_left;

        boolean a2 = gamepad2.a && !p2a;
        boolean x2 = gamepad2.x && !p2x, y2 = gamepad2.y && !p2y;
        if (a2) {
            xHeldIntake = false;
            mech.setState(MechState.SHOOTING_HIVE);
        } else if (y2) {
            xHeldIntake = false;
            driveToNearestFlower();
            mech.setState(MechState.INTAKE_FLOWER);
        } else if (!mech.shotPending() && (x2 || (gamepad2.x &&
                mech.getOperationStatus() == MechController.OperationStatus.COMPLETED
                && mech.countPollen + mech.countNectar < 4))) {
            xHeldIntake = true;
            mech.setState(MechState.INTAKE_FIELD);
        } else if (!gamepad2.x && xHeldIntake) {
            xHeldIntake = false;
            if (mech.getState() == MechState.INTAKE_FIELD) mech.setState(MechState.IDLE);
        }
        p2a = gamepad2.a; p2x = gamepad2.x; p2y = gamepad2.y;

        boolean lt2 = gamepad2.left_trigger > 0.5;
        boolean rt2 = gamepad2.right_trigger > 0.5;
        if ((lt2 && !p2lt) || (rt2 && !p2rt)) xHeldIntake = false;
        if (lt2 && !p2lt) mech.setState(MechState.SHOOTING_FLOWER_POLLEN);
        if (rt2 && !p2rt) mech.setState(MechState.SHOOTING_FLOWER_NECTAR);
        p2lt = lt2; p2rt = rt2;

        // Manual indexing is locked out while the automatic cycle owns the belt.
        boolean lb2 = gamepad2.left_bumper && !p2lb;
        boolean rb2 = gamepad2.right_bumper && !p2rb;
        if (lb2) mech.indexPollen();
        if (rb2) mech.indexNectar();
        p2lb = gamepad2.left_bumper; p2rb = gamepad2.right_bumper;

        // ---- bed drop: jam clearing -------------------------------------
        boolean lsb2 = gamepad2.left_stick_button && !p2lsb;
        if (lsb2) mech.dropBedsMomentarily();
        p2lsb = gamepad2.left_stick_button;

        // ---- count corrections ------------------------------------------
        boolean du2 = gamepad2.dpad_up && !p2du, dr2 = gamepad2.dpad_right && !p2dr;
        boolean dd2 = gamepad2.dpad_down && !p2dd, dl2 = gamepad2.dpad_left && !p2dl;
        if (du2 && mech.countNectar + mech.countPollen < 4) mech.countPollen++;
        if (dr2) mech.countPollen = clampCount(mech.countPollen - 1);
        if (dd2 && mech.countNectar < 3 && mech.countNectar + mech.countPollen < 4) mech.countNectar++;
        if (dl2) mech.countNectar = clampCount(mech.countNectar - 1);
        p2du = gamepad2.dpad_up; p2dr = gamepad2.dpad_right;
        p2dd = gamepad2.dpad_down; p2dl = gamepad2.dpad_left;

        // Pollen flywheel speed source A/B, so the three can be compared by shooting.
        boolean rsb2 = gamepad2.right_stick_button && !p2rsb;
        if (rsb2) {
            ShooterRed.PollenRpmSource[] all = ShooterRed.PollenRpmSource.values();
            ShooterRed.POLLEN_RPM_SOURCE =
                    all[(ShooterRed.POLLEN_RPM_SOURCE.ordinal() + 1) % all.length];
        }
        p2rsb = gamepad2.right_stick_button;

        boolean bk2 = gamepad2.back && !p2bk, st2 = gamepad2.start && !p2st;
        if (bk2) { mech.countPollen = 0; mech.countNectar = 0; mech.resetDipEvidence();
                   vision.resetIntakeMin(); }
        if (st2) turret.zeroAtServoZero();
        p2bk = gamepad2.back; p2st = gamepad2.start;

        double trim = gamepad2.right_stick_x;
        if (Math.abs(trim) > 0.2) {
            turret.setTurretDeg(turret.getCommandedDeg() + trim * 2.0);
        }

        long now = System.currentTimeMillis();
        DrivePowers input = controller.command(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, pose.heading());
        driving = Math.hypot(input.forward(), input.strafe()) > .15 || Math.abs(input.turn()) > .15;
        boolean rb = gamepad1.right_bumper;
        if (autoTarget != null && (driving || now - macroStartMs > MACRO_MAX_S * 1000)) {
            if (mech.getState() == MechState.SHOOTING_HIVE)
                mech.setState(MechState.IDLE);
            autoTarget = null;
            macroFinal = null;
            seeking = false;
            follower.stop();
            follower.drivetrain.stop();
        }
        serviceMacroStage();
        if (autoTarget != null && macroFinal == null && !follower.following()
                && now - autoTargetMs > MACRO_SETTLE_MS) autoTarget = null;

        if (rb && !p1rb && autoTarget == null) {
            mech.setState(MechState.INTAKE_FIELD);
            lastSeekMs = 0;
        }
        if (!rb && p1rb) mech.logSeek("released");
        p1rb = rb;
        mech.setSeekHeld(rb);
        seeking = false;
        long ms = System.nanoTime() / 1000000L;
        String blocked = !rb ? "released" : driving ? "center sticks"
                : autoTarget != null || follower.following() ? "path active"
                : !mech.canSeek() ? mech.getState() + " " + mech.intakeStatus()
                : !mech.seekEntranceReady() ? "check entrance sensors" : null;
        if (blocked == null) {
            BallDetector detector = vision.getBallDetector();
            java.util.List<BallDetector.Detection> seen = detector.getDetections();
            Pose to = seeker.target(pose, seen, mech.allianceTeamNectar(), mech.countNectar < 3, ms);
            seeking = to != null;
            DrivePowers command = seeking ? BallSeek.command(pose, to, powerLimit()) : DrivePowers.zero();
            long age = detector.frameAgeMs(ms);
            String status = seeking ? seeker.status(ms) : age < 0 ? "waiting for camera"
                    : age > 250 ? "stale frame" : seen.isEmpty() ? "no balls visible" : seeker.status(ms);
            telemetry.addData("Seek", status);
            if (ms - lastSeekMs >= 200) {
                lastSeekMs = ms;
                mech.logSeek("detections=" + seen.size() + " " + status + " frameAgeMs=" + age
                        + " maskPx=" + detector.pollenMaskPixels() + " camera=" + vision.getVisionPortal().getCameraState()
                        + " drive=" + command.forward() + "/" + command.strafe()
                        + (to == null ? "" : " endpoint=" + to.x() + "/" + to.y()
                        + " gap=" + Math.hypot(to.x() - pose.x(), to.y() - pose.y())));
            }
            return command;
        }
        if (rb) {
            telemetry.addData("Seek", blocked);
            if (ms - lastSeekMs >= 200) {
                lastSeekMs = ms;
                mech.logSeek("blocked=" + blocked + " " + mech.intakeSensors());
            }
        }
        seeker.reset("searching");
        if (autoTarget != null) return DrivePowers.zero();
        double scale = powerLimit();
        return new DrivePowers(input.forward()*scale, input.strafe()*scale, input.turn()*scale);
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech == null) return;
        if (!enabled) {
            mech.setSeekHeld(false);
            telemetry.addData("Inventory", "Pollen %d | Nectar %d", mech.countPollen, mech.countNectar);
            telemetry.addData("Last intake", mech.lastIntakeEvent());
            autoTarget = null;
            macroFinal = null;
            seeking = false;
            seeker.reset("cancelled");
            captureButtons();
            xHeldIntake = false;
            mech.cancelPractice();
            return;
        }
        mech.setHiveDriveState(true, driving || follower.following() || autoTarget != null || seeking);
        mech.update();
        if (seeking && (!mech.canSeek() || !mech.seekEntranceReady())) {
            stopSeekMotion();
            seeking = false;
            seeker.reset("intake");
            mech.logSeek("stop " + mech.intakeStatus() + " " + mech.intakeSensors());
        }
        telemetry.addData("Inventory", "Pollen %d | Nectar %d", mech.countPollen, mech.countNectar);
        telemetry.addData("Last intake", mech.lastIntakeEvent());
        if (mech.getState() == MechState.INTAKE_FIELD || mech.getState() == MechState.INTAKE_FLOWER)
            telemetry.addData("Entrance", mech.intakeSensors());
        telemetry.addData("Mode", "%s | %s", mech.getState(), autoTarget == null
                ? (seeking ? "Seeking" : "Manual") : autoTarget);
        telemetry.addData("Intake", "%s | gate %s", mech.intakeStatus(), mech.isPollenGateOpen() ? "open" : "closed");
        telemetry.addData("Shot", mech.hiveShotStatus());
        if (!blueAlliance()) telemetry.addData("Shot log", mech.runLogStatus());
        if (!blueAlliance() && mech.getState() == MechState.SHOOTING_HIVE)
            telemetry.addData("Hive aim", mech.hiveAimStatus());
    }

    @Override public void stop() {
        super.stop();
        if (mech != null) mech.closeRunLog();
        if (vision != null) {
            vision.stopDashboardStream();
            vision.stop();
        }
    }

    public static double TURN_COST_IN_PER_DEG = 0.35;
    public static double CLOSE_BONUS_IN = 20.0;
    public static double MACRO_MAX_S = 5.0;
    public static double MACRO_TURN_FIRST_DEG = 45.0;
    public static double MACRO_TURN_LEG_IN = 8.0;

    private Pose macroFinal = null;

    static double wrapRad(double r) {
        while (r > Math.PI) r -= 2 * Math.PI;
        while (r <= -Math.PI) r += 2 * Math.PI;
        return r;
    }

    private void driveToPose(Pose to, String name) {
        if (follower == null) return;
        Pose here = follower.pose();
        seeking = false;
        autoTarget = name;
        autoTargetMs = System.currentTimeMillis();
        macroStartMs = autoTargetMs;

        double dh = Math.abs(Math.toDegrees(wrapRad(to.heading() - here.heading())));
        double gap = Math.hypot(to.x() - here.x(), to.y() - here.y());
        if (gap < .25) {
            macroFinal = null;
            follower.hold(to);
            return;
        }
        if (dh > MACRO_TURN_FIRST_DEG && gap > MACRO_TURN_LEG_IN * 2) {
            double f = MACRO_TURN_LEG_IN / gap;
            Pose mid = new Pose(here.x() + (to.x() - here.x()) * f,
                                here.y() + (to.y() - here.y()) * f,
                                to.heading());
            macroFinal = to;
            follower.follow(Paths.line(here, mid).linear(to, to));
            return;
        }
        macroFinal = null;
        follower.follow(Paths.line(here, to).linear(to, to));
    }

    private void serviceMacroStage() {
        if (macroFinal == null || follower == null || follower.isBusy()) return;
        if (System.currentTimeMillis() - autoTargetMs <= MACRO_SETTLE_MS) return;
        Pose to = macroFinal;
        macroFinal = null;
        follower.follow(Paths.line(follower.pose(), to).linear(to, to));
        autoTargetMs = System.currentTimeMillis();
    }

    private void driveToNearestShoot() {
        if (follower == null) return;
        Pose here = follower.pose();
        ShotPlanner.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(here.x(), here.y());
        Pose[] opts;
        String[] names;
        if (tgt == ShotPlanner.Target.AUDIENCE_SIDE) {
            opts = new Pose[] { (blueAlliance() ? Blue.SHOOT_CLOSE_AUD : Red.SHOOT_CLOSE_AUD), (blueAlliance() ? Blue.SHOOT_AUD_MID : Red.SHOOT_AUD_MID),
                                (blueAlliance() ? Blue.SHOOT_AUD_WEST : Red.SHOOT_AUD_WEST), (blueAlliance() ? Blue.SHOOT_AUD_EAST : Red.SHOOT_AUD_EAST) };
            names = new String[] { "AUD_CLOSE", "AUD_MID", "AUD_W", "AUD_E" };
        } else if (tgt == ShotPlanner.Target.SCORING_SIDE) {
            opts = new Pose[] { (blueAlliance() ? Blue.SHOOT_CLOSE_SCO : Red.SHOOT_CLOSE_SCO), (blueAlliance() ? Blue.SHOOT_SCO_MID : Red.SHOOT_SCO_MID),
                                (blueAlliance() ? Blue.SHOOT_SCO_WEST : Red.SHOOT_SCO_WEST), (blueAlliance() ? Blue.SHOOT_SCO_EAST : Red.SHOOT_SCO_EAST) };
            names = new String[] { "SCO_CLOSE", "SCO_MID", "SCO_W", "SCO_E" };
        } else {
            opts = new Pose[] { (blueAlliance() ? Blue.SHOOT_CLOSE_AUD : Red.SHOOT_CLOSE_AUD), (blueAlliance() ? Blue.SHOOT_CLOSE_SCO : Red.SHOOT_CLOSE_SCO) };
            names = new String[] { "AUD_CLOSE", "SCO_CLOSE" };
        }
        int best = 0;
        double bestC = Double.MAX_VALUE;
        for (int i = 0; i < opts.length; i++) {
            double d = Math.hypot(opts[i].x() - here.x(), opts[i].y() - here.y());
            double dh = Math.abs(Math.toDegrees(wrapRad(
                    opts[i].heading() - here.heading())));
            double c = d + dh * TURN_COST_IN_PER_DEG + (i == 0 ? -CLOSE_BONUS_IN : 0);
            if (c < bestC) { bestC = c; best = i; }
        }
        driveToPose(opts[best], names[best]);
    }

    private void driveToNearestFlower() {
        if (follower == null) return;
        Pose here = follower.pose();
        Pose[] opts = { (blueAlliance() ? Blue.FLOWER_RED_AUD : Red.FLOWER_RED_AUD), (blueAlliance() ? Blue.FLOWER_RED_SCO : Red.FLOWER_RED_SCO),
                        (blueAlliance() ? Blue.FLOWER_BLU_AUD : Red.FLOWER_BLU_AUD), (blueAlliance() ? Blue.FLOWER_BLU_SCO : Red.FLOWER_BLU_SCO) };
        String[] names = { "FLW_R_AUD", "FLW_R_SCO", "FLW_B_AUD", "FLW_B_SCO" };
        int best = 0;
        double bestC = Double.MAX_VALUE;
        for (int i = 0; i < opts.length; i++) {
            double d = Math.hypot(opts[i].x() - here.x(), opts[i].y() - here.y());
            double dh = Math.abs(Math.toDegrees(wrapRad(
                    opts[i].heading() - here.heading())));
            double c = d + dh * TURN_COST_IN_PER_DEG;
            if (c < bestC) { bestC = c; best = i; }
        }
        driveToPose(opts[best], names[best]);
    }

    private static int clampCount(int v) { return v < 0 ? 0 : (v > 4 ? 4 : v); }
}
