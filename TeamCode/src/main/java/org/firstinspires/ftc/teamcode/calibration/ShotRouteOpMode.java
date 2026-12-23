package org.firstinspires.ftc.teamcode.calibration;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.calibration.ShotRoute.Result;
import org.firstinspires.ftc.teamcode.calibration.ShotRoute.Phase;
import org.firstinspires.ftc.teamcode.robot.DriveOpMode;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Ball;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;

/** Driver-authorized Pedro legs, single trials and fixed-station Pollen volleys. */
@Config
@TeleOp(name = "Shot Route", group = "calibration")
public class ShotRouteOpMode extends DriveOpMode {
    // Sampled once at INIT. Fixed station overrides the moving layouts.
    public static boolean FIXED_STATION = true;
    public static boolean TEN_MATS = true;
    public static boolean SAVE_LIMELIGHT_FRAMES = true;
    public static double INTAKE_LEFT_IN = ShotRoute.INTAKE_LEFT_IN;
    public static double WALL_TO_CENTER_IN = ShotRoute.WALL_TO_CENTER_IN;
    public static boolean BLUE = false, SCORING = false;
    public static double START_X = 48, START_Y = 16;

    private static final int FIRE = 128, PREV = 256, NEXT = 512, POLLEN = 1024, NECTAR = 2048;
    private static final int ADJUST = 4096, RESET_AIM = 8192, SCORE = 16384;
    private final ShotAdjust pollenAim = new ShotAdjust(Ball.POLLEN);
    private final ShotAdjust nectarAim = new ShotAdjust(Ball.NECTAR);
    private final PreloadTrial preload = new PreloadTrial();
    private final VolleyIndexGain indexGain = new VolleyIndexGain();
    private final PreloadTrial.PostShotReverse reverse = new PreloadTrial.PostShotReverse();
    private boolean explicitLane, preview;

    // STOPPED servo checks must not overwrite the settings saved at the brake.
    private final ShotAdjust checkPollen = new ShotAdjust(Ball.POLLEN);
    private final ShotAdjust checkNectar = new ShotAdjust(Ball.NECTAR);
    private Ball pausedLane;

    private ShotAdjust aim() {
        if (phase == Phase.STOPPED) return lane == Ball.POLLEN ? checkPollen : checkNectar;
        return lane == Ball.POLLEN ? pollenAim : nectarAim;
    }

    private void clearAim() {
        pausedLane = null;
        preload.resetLoad();
        if (log != null) log.closeScore();
        pollenAim.clear();
        nectarAim.clear();
        preview = explicitLane = false;
    }
    private Phase phase = Phase.STOPPED;
    private ShotRoute route;
    private ShotLog log;
    private ShotFrames frames;
    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private RobotHardware robot;
    private MechController mech;
    private int station = -1, previous;
    private int travelFrom = -1;
    private long nextDriveSample;
    private boolean initialStation;
    private boolean waitRelease = true;
    private boolean indexSettingsActive, savedPreSpin, savedContinuous;
    private int savedGateForce;
    private boolean collecting, finishing;
    private String lastRunState = "";
    private long deadline;
    private long checkStart;
    private int checkStep, checkIndex;
    private static final int[] CHECK_MS = {0, 250, 750, 1500};
    private Pose here, aimedFrom;
    private Ball lane = Ball.POLLEN;
    private String note = "Check path and raised side. RB to first stop.";

    @Override protected Pose initialPose() { return route.start; }
    @Override protected boolean useDrive() { return route.driveEnabled(phase); }
    @Override protected String startInstructions() {
        return "Face shooter toward " + (route.start.heading() > 0 ? "+Y" : "-Y") + ". Keep still.";
    }
    @Override protected boolean brakeHeld() {
        if (gamepad1.b) return true;
        if ((route.practice && !route.inside(follower.pose()))
                || (route.guided && phase == Phase.TRAVEL && !route.onLeg(follower.pose(), travelFrom, station))) {
            telemetry.addLine("Outside practice bounds. Stop and check placement and odometry.");
            return true;
        }
        return false;
    }

    ShotRoute createRoute() {
        return FIXED_STATION ? new ShotRoute(BLUE) : TEN_MATS
                ? new ShotRoute(BLUE, INTAKE_LEFT_IN, WALL_TO_CENTER_IN)
                : new ShotRoute(BLUE, SCORING, START_X, START_Y);
    }

    @Override public void init() {
        route = createRoute();
        planner = new ShotPlanner(route.alliance);
        if (route.guided) {
            station = 0;
            initialStation = true;
            note = "Start empty at (48,24), face +Y. Wait for READY. RB drives to (60,24).";
        }
        if (route.fixed) note = "Stationary. Empty D-pad check, then RB to enable trials. Drive off.";
        if (!route.inside(route.start) || (route.practice && !route.manualShots() && (INTAKE_LEFT_IN <= 0 || INTAKE_LEFT_IN > 10
                || WALL_TO_CENTER_IN < 10 || WALL_TO_CENTER_IN > 15)) || (!route.practice &&
                (!planner.inHiveZone(route.side, START_X, START_Y) || START_Y < 12 || START_Y > 132)))
            throw new IllegalArgumentException("Check start center and selected layout");
        for (Pose stop : route.stops) {
            if (!route.inside(stop) || !planner.inHiveZone(route.side, stop.x(), stop.y()))
                throw new IllegalArgumentException("Check route bounds");
        }
        super.init();
        log = new ShotLog();
        robot = new RobotHardware(hardwareMap, telemetry);
        vision = new VisionController(robot, planner);
        turret = new TurretController(robot);
        if (route.manualShots()) turret.useFixedStationMap();
        else turret.requireCalibrationFeedback();
        mech = new MechController(robot, vision, planner, turret);
        if (route.manualShots()) mech.useFixedStationSpinUp();
        vision.initPreviewCamera();
        vision.beginHivePreview();
        mech.initPositions(true);
        turret.zeroAtServoZero();
        savedGateForce = MechController.GATE_FORCE;
        savedPreSpin = MechController.PRE_SPIN_ENABLED;
        savedContinuous = MechController.HIVE_CONTINUOUS;
        indexSettingsActive = true;
        MechController.HIVE_CONTINUOUS = false;
        mech.useSharedIntakeThresholds();
        mech.setIndexIntake(false);
        mech.startShotRouteLog(log.file);
        mech.logTrialEvent("First feed at-speed hold ms=" + mech.firstFeedReadyMs());
        showStart();
    }

    private void showStart() {
        if (route.guided) telemetry.addLine("RB/LB DRIVE | empty, chute off | start (48,24) facing +Y");
        else if (route.fixed) telemetry.addData("Station", "%d | drive OFF | center (%.0f, %.0f) facing +Y",
                route.fixedNumber, route.start.x(), route.start.y());
        else if (route.practice) telemetry.addLine("Intake left end at X=48, back against Y=0, face +Y");
        telemetry.addData("Layout", "%s | verify opening (%.2f, %.2f)",
                route.guided ? "Red drive" : route.fixed ? "Fixed" : route.practice ? "10 mats" : "Full", route.targetX, route.targetY);
        telemetry.addData("Shot Route", "%s %s | must be raised", route.alliance, route.side);
        telemetry.addData("START CENTER", "%.2f, %.2f | %.0f deg | arm deployed",
                route.start.x(), route.start.y(), Math.toDegrees(route.start.heading()));
    }

    final void selectFixedRedStation(int number) {
        if (!route.fixed || route.alliance != ShotPlanner.Alliance.RED)
            throw new IllegalStateException("Requires a stationary Red route");
        ShotRoute selected = new ShotRoute(false, number);
        if (!planner.inHiveZone(selected.side, selected.start.x(), selected.start.y()))
            throw new IllegalArgumentException("Station outside hive zone");
        route = selected;
        resetInitialPose();
    }

    boolean mainPresets() { return false; }

    @Override public void init_loop() {
        super.init_loop();
        turret.update();
        showStart();
        telemetry.addData("Limelight", vision.hiveCameraStatus());
        vision.serviceDashboardStream();
        telemetry.addData("Dashboard camera", vision.dashboardStatus());
    }

    @Override public void start() {
        super.start();
        vision.endHivePreview();
    }

    private void logCamera() {
        LLResult r = robot.limeLight.getLatestResult();
        if (r == null || r.getPipelineIndex() != VisionController.HIVE_PIPELINE) return;
        long age = r.getStaleness();
        StringBuilder tags = new StringBuilder();
        if (age >= 0 && age <= 150 && r.isValid() && r.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                if (tags.length() != 0) tags.append(' ');
                tags.append(String.format(Locale.US, "%d/%.3f/%.3f", f.getFiducialId(),
                        f.getTargetXDegrees(), f.getTargetYDegrees()));
            }
        }
        log.camera(age, r.getCaptureLatency() + r.getTargetingLatency(), tags.toString());
    }

    private int buttons() {
        return (gamepad1.x ? ShotRoute.X : 0) | (gamepad1.y ? ShotRoute.Y : 0)
                | (gamepad1.dpad_up ? ShotRoute.UP : 0) | (gamepad1.dpad_down ? ShotRoute.DOWN : 0)
                | (gamepad1.dpad_left ? ShotRoute.LEFT : 0) | (gamepad1.dpad_right ? ShotRoute.RIGHT : 0)
                | (gamepad1.back ? ShotRoute.BACK : 0) | (gamepad1.a ? FIRE : 0)
                | (gamepad1.left_bumper ? PREV : 0) | (gamepad1.right_bumper ? NEXT : 0)
                | (gamepad1.left_trigger > .5 ? POLLEN : 0) | (gamepad1.right_trigger > .5 ? NECTAR : 0)
                | (ShotAdjust.moving(gamepad1.right_stick_x, gamepad1.left_stick_y) ? ADJUST : 0)
                | (gamepad1.right_stick_button ? RESET_AIM : 0)
                | (route.manualShots() && gamepad1.left_stick_button ? SCORE : 0);
    }

    private static long ms() { return System.nanoTime() / 1000000L; }

    final double voltage() {
        double min = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double value = sensor.getVoltage();
            if (Double.isFinite(value) && value > 0 && (Double.isNaN(min) || value < min)) min = value;
        }
        return min;
    }

    private boolean steady() {
        Velocity v = follower.velocity();
        return !follower.following() && Math.hypot(v.vx, v.vy) <= 1.5
                && Math.abs(Math.toDegrees(v.omega)) <= 6 && mech.isSteadyEnoughToFire();
    }

    private void readyStation() {
        checkPollen.clear();
        checkNectar.clear();
        if (pausedLane != null) {
            lane = pausedLane;
            pausedLane = null;
            phase = Phase.READY;
            waitRelease = true;
            preload.resetGuard();
            note = lane + " restored. Check load and aim. Release RB, wait for Manual READY.";
            return;
        }
        clearAim();
        lane = Ball.POLLEN;
        if (route.manualShots() && route.alliance == ShotPlanner.Alliance.RED) {
            pollenAim.stationTrial(solve(), route.stationNumber(station), mainPresets());
            if (route.stationNumber(station) <= 2 || mainPresets())
                nectarAim.stationTrial(planner.solve(Ball.NECTAR, route.side, here.x(), here.y(),
                        Math.toDegrees(here.heading())), route.stationNumber(station), mainPresets());
        }
        travelFrom = -1;
        initialStation = false;
        if (!route.guided) route.reset();
        phase = Phase.READY;
        waitRelease = true;
        note = route.guided ? "Drive off. Check aim and raised cell. Load only at LOAD."
                : pollenAim.active() ? "Red Pollen trial. Verify Aim. RS resets to model."
                : "Drive OFF. Check raised cell. RS click previews model.";
        if (route.guided) logMotion("arrived station " + (station + 1));
    }

    final void logDrive(String message) { mech.logTrialEvent("Drive " + message); }

    final double travelLimit() {
        return phase == Phase.TRAVEL && route.guided && here != null
                ? route.travelLimit(here, ms()) : ShotRoute.CRUISE_LIMIT;
    }

    void sampleDrive(boolean starting, double remaining) {}

    private void guidedStep(boolean next, boolean settled, long now) {
        robot.clearBulkCache();
        if (!steady() || !turret.isHomed() || turret.isZeroing() || !mech.fixedStationIdle()
                || preload.count() != 0 || reverse.running() || indexGain.active()
                || robot.pollenShootingMot.getVelocity() != 0 || robot.nectarShootingMot.getVelocity() != 0
                || robot.conveyorMot.getPower() != 0 || robot.intakeMot.getPower() != 0) {
            note = "Wait for stationary robot and stopped mechanisms. Release controls and retry.";
            return;
        }
        if (phase == Phase.STOPPED && travelFrom < 0) {
            if (next && settled && !initialStation) readyStation();
            else note = "Wait for READY at the station. RB re-arms after braking.";
            return;
        }
        int destination = route.destination(phase, station, travelFrom, next);
        if (destination < 0) {
            note = "End of route. Choose the other direction.";
            return;
        }
        int origin = destination == station ? travelFrom : station;
        if ((phase == Phase.READY && !settled) || !route.onLeg(here, origin, destination)) {
            note = "Check position before travelling. STOP if displaced.";
            return;
        }
        mech.cancelPractice();
        preload.clear();
        travelFrom = origin;
        waitRelease = true;
        logMotion("travel " + (origin + 1) + " to " + (destination + 1));
        driveTo(destination, now);
    }

    private void driveTo(int index, long now) {
        if (route.fixed) {
            if (phase == Phase.STOPPED && index == 0 && steady()) {
                station = 0;
                readyStation();
            } else note = "No travel in fixed mode. RB from STOPPED when still.";
            return;
        }
        if (index < 0 || index >= route.stops.length) {
            note = "End of route. Repeat here or reverse direction.";
            return;
        }
        clearAim();
        station = index;
        Pose to = route.stops[station];
        route.reset();
        phase = Phase.TRAVEL;
        deadline = now + 8000;
        if (route.guided) {
            route.startLeg(here, station, now);
            sampleDrive(true, route.rangeTo(here, station));
            nextDriveSample = now + 60;
        }
        if (Math.hypot(here.x() - to.x(), here.y() - to.y()) <= 1.25) follower.hold(to);
        else follower.follow(Paths.line(here, to).linear(here, to));
        note = "Driving to stop " + (station + 1) + " | B brakes";
    }

    @Override protected DrivePowers request(Pose pose) {
        here = pose;
        double yaw = Math.toDegrees(pose.heading());
        mech.updatePose(pose.x(), pose.y(), yaw);
        vision.setPose(pose.x(), pose.y(), yaw);
        long now = ms();
        int held = buttons();
        boolean pressedA = (held & FIRE) != 0 && (previous & FIRE) == 0;
        preview = false;
        if (held != ADJUST) aim().release();
        if (held == 0) waitRelease = false;
        int tap = !waitRelease && previous == 0 ? held : 0;
        previous = held;
        boolean settled = route.settled(station, pose, steady(), now);
        if (initialStation && phase == Phase.STOPPED && settled && held == 0
                && turret.isHomed() && !turret.isZeroing() && mech.fixedStationIdle()) {
            readyStation();
            return new DrivePowers(0, 0, 0);
        }
        boolean manualReady = route.manualShots() && phase == Phase.READY;
        if (phase == Phase.READY && (!manualReady || waitRelease || log.error != null
                || (held != 0 && held != FIRE))) preload.resetGuard();
        if (route.canReverse(phase) && (reverse.running() || (held & ShotRoute.Y) != 0)) {
            boolean wasRunning = reverse.running();
            if (collecting) {
                collecting = false;
                mech.setIndexIntake(false);
            }
            robot.clearBulkCache();
            boolean idle = settled && !turret.isZeroing() && mech.fixedStationIdle()
                    && reverse.wheelsSafe(lane, robot.pollenShootingMot.getVelocity(),
                            robot.nectarShootingMot.getVelocity());
            boolean run = reverse.update(tap == ShotRoute.Y, held == ShotRoute.Y, idle);
            mech.setPreloadReverse(run ? lane : null);
            if (run != wasRunning) {
                mech.logTrialEvent("Y preload " + lane + (run ? " start -25%" : " stop") + " phase=" + phase
                        + " ticks=" + robot.conveyorMot.getCurrentPosition());
            }
            note = run ? lane + " bed released | wheel + belt -25% | release Y to stop"
                    : !idle ? "Wait for steady pose, storage idle and stopped wheels. Release Y and retry."
                    : "Preload off | beds engaged. Release controls.";
            if (!run) waitRelease = true;
            return new DrivePowers(0, 0, 0);
        }
        boolean driving = phase == Phase.TRAVEL && route.guided;
        boolean stalled = driving && route.stalled(here, station, now);
        if (driving && (stalled || now >= deadline || log.error != null || settled)) {
            follower.stop();
            follower.drivetrain.stop();
            if (stalled) {
                logMotion("no drive progress to station " + (station + 1));
                pause("No drive progress. STOP and check wheels, path and Pinpoint.");
            } else if (now >= deadline || log.error != null) pause("Travel stopped. Check pose. RB retry / LB return.");
            else readyStation();
        } else if (driving) {
            double remaining = route.rangeTo(here, station);
            telemetry.addData("Drive", "%s | %.2f in left | B brakes", follower.mode(), remaining);
            if (now >= nextDriveSample) {
                sampleDrive(false, remaining);
                nextDriveSample = now + 150;
            }
        } else if (log.error != null) {
            if (tap == FIRE) log.save();
        } else if (phase == Phase.CHUTE) {
            if (preload.count() == 0) {
                if (tap == NEXT && settled) {
                    phase = Phase.READY;
                    waitRelease = true;
                    note = "Chute cancelled. Recheck load and select count again.";
                }
            } else {
                robot.clearBulkCache();
                boolean stable = settled && turret.isHomed() && turret.isSettled()
                        && !mech.practiceIndexBusy() && !mech.isShotLoading();
                if (preload.request(now, stable, robot.pollenShootingMot.getVelocity(),
                        robot.nectarShootingMot.getVelocity(), robot.conveyorMot.getCurrentPosition(),
                        held == 0, held == FIRE)) {
                    // One deliberate hold declares the chute removed. Recheck all
                    // normal firing gates. A refused request needs a new hold.
                    operate(FIRE, FIRE, settled, now);
                }
            }
        } else if (phase == Phase.GRADE) {
            Result result = route.manualShots() && !preload.volley() && tap == PREV
                    ? Result.MISS : preload.grade(tap);
            if (result != null) {
                log.grade(result, preload.hits());
                note = "#" + log.count() + " " + result
                        + (result == Result.VOLLEY ? " " + preload.hits() + "/4" : "");
                preload.clear();
                phase = Phase.READY;
                waitRelease = true;
            }
        } else if (phase == Phase.TRAVEL) {
            if (settled) {
                phase = Phase.READY;
                note = "At stop. Check raised cell before A.";
                waitRelease = true;
            } else if (now >= deadline) {
                follower.stop();
                follower.drivetrain.stop();
                pause("Travel timeout. RB retries stop.");
            }
        } else if (phase == Phase.FIRING) {
            boolean wasPaused = preload.paused();
            boolean near = ShotRoute.near(here, aimedFrom, .75, 2);
            boolean wrongSide = preload.volley() && vision.getRaisedTarget() != null
                    && vision.getRaisedTarget() != route.side;
            boolean within = preload.allowResettle(now, settled,
                    route.manualShots() && ShotRoute.near(here, aimedFrom, .25, .5));
            if (!near || wrongSide || !within) {
                logMotion(wrongSide ? "target changed" : !near ? "pose changed" : "unsteady");
                endShot(Result.ABORTED);
            } else if (wasPaused != preload.paused()) {
                logMotion(preload.paused() ? "belt paused" : "settled, checking RPM");
            }
        } else if (manualReady && (tap == SCORE || tap == ShotRoute.BACK) && log.canScore(lane)) {
            log.recordHits(lane, tap == ShotRoute.BACK);
            note = "#" + log.count() + " " + lane + (log.lastHits() < 0
                    ? " incomplete" : " hits " + log.lastHits() + "/" + log.scoreLimit());
            waitRelease = true;
        } else if (manualReady && !waitRelease && (held == 0 || held == FIRE)) {
            robot.clearBulkCache();
            boolean stable = settled && turret.isHomed() && turret.isSettled()
                    && mech.fixedStationIdle()
                    && (frames == null || !frames.recording());
            if (preload.requestReadyShot(lane, now, stable, robot.pollenShootingMot.getVelocity(),
                    robot.nectarShootingMot.getVelocity(), robot.conveyorMot.getCurrentPosition(),
                    held == 0, held == FIRE)) {
                mech.logTrialEvent("READY A hold | manual " + lane + " x" + preload.count() + " | ignored counts P="
                        + mech.countPollen + " N=" + mech.countNectar);
                phase = Phase.CHUTE;
                operate(FIRE, FIRE, settled, now);
            } else {
                // Keep aim preview and intake release working. A tap never
                // falls through to the sensor-counted single-shot path.
                operate(0, held, settled, now);
                if (held == FIRE && !preload.holding())
                    note = !turret.isSettled() ? "A blocked: turret not aligned. Release A and check error."
                            : "Release A. Wait for manual READY, then hold A alone for 1 s.";
            }
        } else {
            operate(tap, waitRelease ? 0 : held, settled, now);
        }
        if (pressedA) {
            if (tap != FIRE && phase != Phase.FIRING && phase != Phase.GRADE && phase != Phase.CHUTE)
                note = manualReady ? "Release controls. Wait for Manual READY, then hold A alone for 1 s."
                        : "A blocked. Release all controls, wait for storage, then tap A alone.";
            mech.logTrialEvent("A phase=" + phase + " lane=" + lane + " held=" + held
                    + " settled=" + settled + " storage=" + mech.intakeStatus()
                    + " turretError=" + turret.getSlipDeg() + " limit=" + turret.arrivalToleranceDeg()
                    + " aligned=" + turret.isSettled()
                    + " P=" + mech.countPollen + " N=" + mech.countNectar + " " + note);
        }
        return new DrivePowers(0, 0, 0);
    }

    private boolean loaded(Ball ball) {
        return (ball == Ball.POLLEN ? mech.countPollen : mech.countNectar) > 0;
    }

    private ShotPlanner.Shot solve() {
        return planner.solve(lane, route.side, here.x(), here.y(), Math.toDegrees(here.heading()));
    }

    private void operate(int tap, int held, boolean settled, long now) {
        if (!route.manualShots() && !explicitLane && !loaded(lane)) {
            if (loaded(Ball.POLLEN)) lane = Ball.POLLEN;
            else if (loaded(Ball.NECTAR)) lane = Ball.NECTAR;
        }
        // INDEX is level-triggered. A trigger, stick noise or a velocity transient
        // during pickup must not clear the entrance arms or interrupt the color vote.
        boolean pickup = route.intakeHeld(held);
        boolean intake = pickup && (route.fixed || steady()) && !turret.isZeroing();
        if (collecting && !intake && mech.waitingForColor())
            mech.logTrialEvent("Intake ended before color confirmation");
        if (intake && !collecting) note = "Hold " + (route.manualShots() ? "X" : "Y") + " through bed confirmation, then release.";
        collecting = intake;
        mech.setIndexIntake(intake);
        if (intake || mech.storageBusy() || turret.isZeroing() || pickup) {
            finishing = true;
            if (tap == FIRE) note = "A blocked. Wait for storage IDLE and tap A again.";
            else if (pickup && !intake) note = "Intake waiting for turret zero and stationary robot.";
            return;
        }
        if (finishing) {
            finishing = false;
            note = route.manualShots() ? "Verify load. Check Manual READY before holding A."
                    : loaded(lane) ? "Storage complete. Verify aim before A."
                    : "No confirmed " + lane + ". Check inventory and entrance.";
        }
        if (route.manualShots() && phase == Phase.READY && (tap == ShotRoute.UP || tap == ShotRoute.DOWN)) {
            if (lane == Ball.NECTAR && tap == ShotRoute.UP) {
                note = "NECTAR single only. Down to load or hold A at Manual READY for one already loaded.";
                return;
            }
            ShotPlanner.Shot target = aim().apply(solve());
            if (!ShotRoute.reachable(target, TurretController.TURRET_LIMIT_DEG)) {
                note = "No valid " + lane + " aim. Keep chute off.";
                return;
            }
            if (!turret.isSettled() || Math.abs(turret.getCommandedDeg() - target.turretDeg) > .5) {
                note = "Wait for " + lane + " alignment. Keep chute off, then tap again.";
                return;
            }
        }
        if (route.manualShots() && phase == Phase.READY && settled && turret.isHomed() && !mech.practiceIndexBusy()
                && (frames == null || !frames.recording()) && preload.select(tap)) {
            reverse.cancel();
            explicitLane = true;
            mech.cancelPractice();
            phase = Phase.CHUTE;
            note = lane + " x" + preload.count() + " | External chute only | B cancels";
            waitRelease = true;
            return;
        } else if (phase == Phase.STOPPED && steady() && (tap == ShotRoute.LEFT
                || tap == ShotRoute.RIGHT || tap == ShotRoute.UP)) {
            checkPollen.clear();
            checkNectar.clear();
            turret.setTurretDeg(tap == ShotRoute.LEFT ? -15 : tap == ShotRoute.RIGHT ? 15 : 0);
            checkStart = now;
            checkStep++;
            checkIndex = 0;
            note = "Check physical direction and encoder. Up returns to forward.";
        } else if (tap == POLLEN || tap == NECTAR) {
            lane = tap == NECTAR ? Ball.NECTAR : Ball.POLLEN;
            explicitLane = true;
            if (route.manualShots() && phase == Phase.READY) {
                if (!aim().active()) aim().update(now, 0, 0, true, solve(),
                        turret.getCommandedDeg(), TurretController.TURRET_LIMIT_DEG);
                note = lane + " selected. Check aim before loading.";
            }
        } else if (tap == NEXT || tap == PREV) {
            if (frames != null && frames.recording()) {
                note = "Finishing shot capture. Tap again when done.";
                return;
            }
            if (route.guided) {
                guidedStep(tap == NEXT, settled, now);
                return;
            }
            int next = phase == Phase.STOPPED ? Math.max(0, station) : station + 1;
            driveTo(tap == PREV ? station - 1 : next, now);
        } else if (tap == FIRE) {
            ShotPlanner.Shot base = solve();
            ShotPlanner.Shot shot = aim().apply(base);
            boolean chute = phase == Phase.CHUTE;
            if ((!chute && phase != Phase.READY) || !settled) note = "Wait for steady READY. RB from STOPPED.";
            else if (frames != null && frames.recording()) note = "Finishing shot capture. Tap A again.";
            else if (!route.hasShotLoad(phase, lane, preload.count(), !chute && loaded(lane)))
                note = "A blocked. No confirmed load for " + lane + ".";
            else if (!ShotRoute.reachable(shot, TurretController.TURRET_LIMIT_DEG)
                    || !planner.inHiveZone(route.side, here.x(), here.y()))
                note = "Outside shot limits";
            else if (vision.getRaisedTarget() != null && vision.getRaisedTarget() != route.side)
                note = "Wrong cell raised";
            else {
                if (chute) {
                    preload.confirm();
                    mech.logTrialEvent("Chute removal confirmed by A hold | " + lane + " x" + preload.count());
                }
                aimedFrom = here;
                if (frames != null) frames.close();
                boolean capture = SAVE_LIMELIGHT_FRAMES;
                log.begin(route, station, lane, here, shot, now, voltage(), turret.getCommandedDeg(),
                        capture, base, aim().active(), preload.count());
                frames = capture ? new ShotFrames(log.frameFolder()) : null;
                if (frames != null) frames.start();
                planner.setupTrial(route.side, lane, shot);
                if (route.manualShots() && preload.confirmed() && preload.volley())
                    mech.logTrialEvent(indexGain.begin(robot.conveyorMot));
                if (!preload.confirmed()) mech.startSetupSingle(lane == Ball.NECTAR);
                else if (!mech.startPreloadedShot(lane, preload.count())) {
                    endShot(Result.FAILED);
                    return;
                }
                if (route.manualShots()) {
                    preload.rememberLoad(lane);
                    aim().remember(shot);
                }
                deadline = preload.shotDeadline(now);
                phase = Phase.FIRING;
                note = lane + " | " + (preload.volley() ? "Four feeds" : "One feed") + " | B cancels";
            }
        }
        if (phase != Phase.STOPPED && phase != Phase.READY) return;
        if (!(phase == Phase.READY ? settled : steady())) {
            if ((held & ADJUST) != 0) waitRelease = true;
            return;
        }
        if (phase == Phase.READY && (tap == ShotRoute.LEFT || tap == ShotRoute.RIGHT)) {
            boolean changed = aim().updateRPM(solve(), tap == ShotRoute.RIGHT ? 1 : -1);
            note = changed ? "RPM adjusted. RS click resets all trims." : "RPM limit or invalid model.";
        } else if (held == ADJUST || tap == RESET_AIM) {
            checkStart = 0;
            ShotPlanner.Shot base = phase == Phase.READY ? solve() : null;
            aim().update(now, gamepad1.right_stick_x, gamepad1.left_stick_y, tap == RESET_AIM,
                    base, turret.getCommandedDeg(), TurretController.TURRET_LIMIT_DEG);
            note = phase == Phase.READY ? "Release sticks before A. Click RS to reload aim."
                    : "Stationary servo check only. Travel clears edits.";
        }
        if (aim().active()) {
            preview = true;
            mech.previewCalibrationAim(lane == Ball.NECTAR, aim().turret(), aim().hood());
        }
    }

    private void logMotion(String reason) {
        Velocity v = follower.velocity();
        mech.logTrialEvent("Shot " + reason + " pose=" + here.x() + "/" + here.y() + "/"
                + Math.toDegrees(here.heading()) + " speedIps=" + Math.hypot(v.vx, v.vy)
                + " turnDps=" + Math.toDegrees(v.omega) + " tag=" + vision.getRaisedTarget());
    }

    private void endShot(Result result) {
        boolean noFeed = preload.confirmed() && log.awaitingFeed() && result != Result.PENDING;
        String blocked = noFeed ? mech.getShotNote() : "";
        if (noFeed) mech.logTrialEvent("No forward feed " + result + " reason=" + blocked
                + " cmd=" + turret.getCommandedDeg() + " encoder=" + turret.getMeasuredDeg()
                + " error=" + turret.getSlipDeg() + " beltTicks=" + robot.conveyorMot.getCurrentPosition());
        reverse.cancel();
        if (preload.volley()) mech.logTrialEvent("Volley end " + result + " wheelDips=" + mech.getPollenExits()
                + " beltMs=" + preload.poweredMs());
        mech.cancelPractice();
        if (indexGain.active()) mech.logTrialEvent(indexGain.restore());
        if (result != Result.PENDING && frames != null) frames.close();
        planner.setupTrial(null, null, null);
        log.finish(ms(), result);
        phase = result == Result.PENDING && !route.manualShots() ? Phase.GRADE : Phase.READY;
        if (phase != Phase.GRADE) preload.clear();
        note = noFeed ? "NO FEED | Assume loaded. Do not add balls. " + blocked
                + " | Verify remaining balls."
                : "#" + log.count() + " " + (route.manualShots() && result == Result.PENDING
                        ? "finished | optional hits" : result);
        waitRelease = true;
    }

    private void pause(String why) {
        reverse.cancel();
        mech.setPreloadReverse(null);
        if (phase == Phase.CHUTE) {
            preload.clear();
            route.reset();
            waitRelease = true;
            note = "Cancelled. Remove chute, clear area, release controls, tap RB.";
            return;
        }
        collecting = finishing = false;
        if (route.manualShots() && (phase == Phase.READY || phase == Phase.FIRING)) {
            pausedLane = lane;
            pollenAim.release();
            nectarAim.release();
        }
        if (pausedLane == null) clearAim();
        preview = false;
        checkPollen.clear();
        checkNectar.clear();
        checkStart = 0;
        if (frames != null) frames.close();
        if (phase == Phase.FIRING) endShot(Result.ABORTED);
        else mech.cancelPractice();
        if (phase != Phase.GRADE) {
            preload.clear();
            phase = Phase.STOPPED;
        }
        route.reset();
        waitRelease = true;
        note = why;
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech == null) return;
        mech.logControls(gamepad1, null);
        if (!enabled) {
            if (!lastRunState.equals("PAUSED")) mech.logTrialEvent("PAUSED B=" + gamepad1.b);
            lastRunState = "PAUSED";
            pause(route.manualShots() ? "Paused. Verify position, release controls, then RB." :
                    "Paused. Release controls. RB retries interrupted travel.");
            return;
        }
        // Check before another motor update, even if a log error blocked input.
        long checkMs = ms();
        if (phase == Phase.FIRING && checkMs >= deadline) {
            Result result = preload.deadlineResult(log.awaitingFeed());
            preload.trackFeed(checkMs, false);
            logMotion("deadline");
            endShot(result);
            if (result == Result.PENDING)
                note = "8 s complete. Check remaining balls. BACK if incomplete.";
        }
        turret.setNectarTrial(route.manualShots() && lane == Ball.NECTAR
                && (phase == Phase.READY || phase == Phase.CHUTE || phase == Phase.FIRING));
        mech.setHiveDriveState(true, phase == Phase.TRAVEL || (phase == Phase.FIRING && preload.paused()));
        if (phase == Phase.CHUTE) {
            // No servo updates, aim preview, intake, auto-index or standby spin.
            // Keep the beds engaged at their parked positions throughout loading.
            robot.intakeMot.setPower(0);
            robot.conveyorMot.setPower(0);
            robot.pollenShootingMot.setPower(0);
            robot.nectarShootingMot.setPower(0);
            vision.updateRaisedTarget();
            vision.serviceDashboardStream();
        } else {
            mech.update();
            if (route.manualShots() && phase == Phase.READY && preview
                    && turret.correctStationDrift(System.currentTimeMillis(),
                            steady() && !mech.practiceIndexBusy() && !mech.isShotLoading()
                                    && Math.abs(turret.getCommandedDeg() - aim().turret()) < .01)) {
                mech.logTrialEvent("Turret trim in READY lane=" + lane + " cmd=" + turret.getCommandedDeg()
                        + " encoder=" + turret.getMeasuredDeg() + " servo=" + robot.turretRot.getPosition());
            }
        }
        mech.logTrialIntake();
        String state = phase + " " + lane + " " + mech.intakeStatus() + " P=" + mech.countPollen
                + " N=" + mech.countNectar + " " + note;
        if (!state.equals(lastRunState)) {
            mech.logTrialEvent(state);
            lastRunState = state;
        }
        if (phase != Phase.STOPPED) checkStart = 0;
        if (checkStart != 0) {
            long elapsed = ms() - checkStart;
            if (elapsed >= CHECK_MS[checkIndex]) {
                logCamera();
                log.direction(checkStep, elapsed, turret.getCommandedDeg(), turret.getMeasuredDeg(),
                        turret.getRawEncoderTicks(), robot.turretRot.getPosition(), turret.isSettled());
                if (++checkIndex == CHECK_MS.length) {
                    checkStart = 0;
                    log.saveChecks();
                }
            }
        }
        if (log.checkError != null) telemetry.addLine(log.checkError);
        if (phase == Phase.FIRING) {
            double rpm = RobotHardware.ticksPerSecToRpm(lane == Ball.NECTAR
                    ? mech.getNectarTps() : mech.getPollenTps());
            long now = ms();
            boolean feeding = preload.volley() ? mech.isFlowing() : mech.isSetupFeeding();
            if (feeding && log.awaitingFeed()) {
                if (frames != null) frames.feeding(now);
                logCamera();
            }
            log.sample(now, here, feeding, rpm, turret.getMeasuredDeg(), voltage(),
                    turret.getLashDir());
            if (frames != null && (preload.volley() || (lane == Ball.NECTAR && preload.confirmed())))
                frames.extendVolley(now);
            telemetry.addData("Flywheel", "%.0f RPM | %s", rpm,
                    mech.isShotLoading() ? "Beds released, reversing" : mech.getShotNote());
            if (route.manualShots() && log.awaitingFeed() && !mech.isShotLoading())
                telemetry.addData("First feed", "Hold RPM and alignment for %d ms", mech.firstFeedReadyMs());
            if (preload.volley()) telemetry.addData("Wheel dips", "%d | %s | belt %.2f s | %.1f s left",
                    mech.getPollenExits(), feeding ? "feeding" : "holding",
                    preload.poweredMs() / 1000.0, Math.max(0, deadline - now) / 1000.0);
            switch (mech.getOperationStatus()) {
                case COMPLETED: endShot(Result.PENDING); break;
                case TIMED_OUT: endShot(Result.TIMEOUT); break;
                case RUNNING:
                    preload.trackFeed(now, feeding);
                    if (preload.volley() && preload.beltStalled(robot.conveyorMot.getCurrentPosition())) {
                        mech.logTrialEvent("Volley stopped for low belt travel ticks="
                                + robot.conveyorMot.getCurrentPosition());
                        endShot(Result.PENDING);
                        note = "Belt stalled. STOP and disconnect power before inspection. BACK if incomplete.";
                    } else if (route.manualShots() && preload.volley() && preload.alignmentTimeout(now, turret.isSettled())) {
                        mech.logTrialEvent("Volley lost alignment cmd=" + turret.getCommandedDeg()
                                + " encoder=" + turret.getMeasuredDeg());
                        endShot(Result.PENDING);
                        note = "Turret lost alignment. Check remaining balls. BACK if incomplete.";
                    }
                    break;
                default: endShot(Result.FAILED);
            }
        }
        if (route.manualShots() && phase == Phase.STOPPED && travelFrom < 0 && !initialStation)
            telemetry.addData("A LOCKED", "STOPPED | chute off, release controls, tap RB to %s",
                    pausedLane == null ? "enable trials" : "restore " + pausedLane);
        if (route.fixed) telemetry.addData("Station", "%d | %s (%.0f, %.0f) | %s",
                route.fixedNumber, route.alliance, route.start.x(), route.start.y(), phase);
        else telemetry.addData("Route", "%s %s | %d/%d | %s", route.alliance, route.side,
                station + 1, route.stops.length, phase);
        telemetry.addData("Turret", "cmd %+.2f | encoder %+.2f | error %+.3f | limit %.2f | %s",
                turret.getCommandedDeg(), turret.getMeasuredDeg(), turret.getSlipDeg(),
                turret.arrivalToleranceDeg(), turret.isSettled() ? "aligned" : "waiting");
        if (Double.isFinite(turret.getVolleyReferenceDeg()))
            telemetry.addData("First feed", "encoder %+.2f | drift %+.2f deg", turret.getVolleyReferenceDeg(),
                    turret.getMeasuredDeg() - turret.getVolleyReferenceDeg());
        int next = phase == Phase.READY ? station + 1 : Math.max(0, station);
        if (route.guided) {
            Pose target = route.stops[station];
            telemetry.addData(phase == Phase.TRAVEL ? "DRIVING | B brakes" : "Drive OFF | station",
                    "(%.0f, %.0f) heading 90", target.x(), target.y());
            if (phase == Phase.STOPPED && travelFrom >= 0)
                telemetry.addLine("Travel paused | clear path | RB retry / LB return");
            if (phase == Phase.READY) {
                telemetry.addLine("DRIVE only when empty, chute off and path clear");
                if (station > 0) telemetry.addData("LB drives to", "(%.0f, %.0f)",
                        route.stops[station-1].x(), route.stops[station-1].y());
                if (next < route.stops.length) telemetry.addData("RB drives to", "(%.0f, %.0f)",
                        route.stops[next].x(), route.stops[next].y());
            }
        } else if (route.fixed) telemetry.addLine("STATIONARY | Drive OFF | RB enables trials from STOPPED");
        else if (phase != Phase.FIRING && phase != Phase.GRADE && next < route.stops.length) {
            telemetry.addData(phase == Phase.TRAVEL ? "Driving to" : "RB destination",
                    "#%d (%.1f, %.1f) %.1f deg", next + 1, route.stops[next].x(), route.stops[next].y(),
                    Math.toDegrees(route.stops[next].heading()));
        }
        if (phase == Phase.CHUTE) {
            if (preload.count() == 0) telemetry.addLine("CHUTE CANCELLED | controls locked");
            else {
                telemetry.addData("Chute", "%s | %d %s | %s",
                        preload.ready() ? "LOAD" : "WAIT for stop and alignment",
                        preload.count(), lane, preload.volley() ? "CONTINUOUS" : "SINGLE");
                telemetry.addLine("Remove chute and clear area BEFORE holding A alone for 1 s");
                if (preload.holding()) telemetry.addLine("Firing soon | release A to cancel hold");
            }
        }
        else telemetry.addData("Inventory", "P %d N %d | %s", mech.countPollen, mech.countNectar, mech.intakeStatus());
        if (collecting || mech.storageBusy()) telemetry.addData("Entrance", mech.intakeSensors());
        if (preload.count() == 0) telemetry.addData("Last intake", mech.lastIntakeEvent());
        telemetry.addData("Cell seen", vision.getRaisedTarget() == null ? "Unknown - verify visually"
                : vision.getRaisedTarget().toString());
        if (preview) {
            telemetry.addData("Live angles", "%s | hood %.1f | turret %+.1f", lane, aim().hood(), aim().turret());
        }
        if (phase == Phase.READY || phase == Phase.CHUTE) {
            ShotPlanner.Shot base = solve();
            ShotPlanner.Shot s = aim().apply(base);
            if (s.valid) telemetry.addData("Aim", "%s %.1f in | hood %.1f turret %+.1f | %.0f RPM",
                    lane, s.rangeIn, s.hoodDeg, s.turretDeg, s.rpm);
            else telemetry.addLine("Outside calibrated range");
            if (s.valid && aim().active()) telemetry.addData("Model", "hood %.1f | turret %+.1f | %.0f RPM (%+d)",
                    base.hoodDeg, base.turretDeg, base.rpm, aim().rpmDelta());
        }
        telemetry.addLine(note);
        if (phase != Phase.FIRING && indexGain.active())
            telemetry.addLine("Index gain restore failed. STOP before another trial.");
        if (route.canReverse(phase))
            telemetry.addLine("Chute off | Hold Y: selected bed down, wheel + belt -25% until release | B cancel");
        if (route.manualShots()) {
            telemetry.addData("Hits this session", "Pollen %d | Nectar %d", log.hits(Ball.POLLEN), log.hits(Ball.NECTAR));
            if (phase == Phase.READY && log.canScore(lane))
                telemetry.addData("Last hits", "#%d %s %s/%d | LS click +1 | BACK incomplete | optional",
                        log.count(), lane, log.lastHits() < 0 ? "-" : Integer.toString(log.lastHits()), log.scoreLimit());
        }
        if (log.error != null) telemetry.addLine(log.error);
        else if (phase == Phase.GRADE && preload.volley()) {
            telemetry.addData("Hits", "%d/4 | Up/down change | X save | BACK incomplete", preload.hits());
        } else if (phase == Phase.GRADE) {
            telemetry.addLine(route.manualShots() ? "TAP X hit / LB miss / BACK no feed"
                    : "TAP X hit / Y miss / BACK no feed");
            telemetry.addLine("D-pad: high / low / left / right from robot");
        } else if (phase == Phase.READY || phase == Phase.STOPPED) {
            if (phase == Phase.STOPPED) telemetry.addLine("Turret test: left -15 CCW / right +15 CW / up 0");
            else telemetry.addData("D-pad", "left -%d / right +%d RPM", ShotAdjust.RPM_STEP, ShotAdjust.RPM_STEP);
            telemetry.addLine("RS left/right turret | LS up/down hood | RS click reset");
            if (route.manualShots() && phase == Phase.READY) {
                telemetry.addLine((lane == Ball.POLLEN ? "POLLEN Down 1 / Up 4" : "NECTAR Down 1")
                        + " | wait for LOAD before inserting chute");
                String load = lane == Ball.NECTAR ? "NECTAR timed feed" : preload.repeatCount(lane) + " POLLEN";
                telemetry.addLine(preload.holding() ? load + " | release A to cancel hold"
                        : preload.ready() ? "Manual READY | chute OFF, area clear | hold A alone 1 s for " + load
                        : load + " | release controls and wait for stop and alignment");
            }
            telemetry.addLine(route.manualShots() ? "Hold X intake | LT P / RT N | B brake"
                    : "Hold Y intake | LT P / RT N | A fire | B brake");
            if (!route.manualShots()) telemetry.addLine("LB previous / RB next or retry");
        }
        telemetry.addData("CSV", "%d rows | %s", log.count(), log.file.getName());
        telemetry.addData("Lane CSV", "%s", log.laneFile(lane).getName());
        if (frames != null) telemetry.addData("Limelight", frames.status());
    }

    @Override public void stop() {
        try {
            super.stop();
        } finally {
            if (indexGain.active()) {
                if (phase == Phase.FIRING) mech.cancelPractice();
                mech.logTrialEvent(indexGain.restore());
            }
            if (indexSettingsActive) {
                MechController.GATE_FORCE = savedGateForce;
                MechController.PRE_SPIN_ENABLED = savedPreSpin;
                MechController.HIVE_CONTINUOUS = savedContinuous;
                indexSettingsActive = false;
            }
            if (mech != null) mech.closeRunLog();
        }
        if (log != null) {
            log.saveChecks();
            log.save();
        }
        if (vision != null) {
            vision.stopDashboardStream();
            vision.stop();
        }
    }
}
