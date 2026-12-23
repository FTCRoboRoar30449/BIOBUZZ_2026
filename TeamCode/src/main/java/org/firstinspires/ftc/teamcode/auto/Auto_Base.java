package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.BallSeek;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.MechState;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;

@Config
public abstract class Auto_Base extends OpMode {

    protected interface PathSource { Path build(); }

    protected static final class Step {
        final PathSource source;
        final MechState onStart, onArrive;
        final boolean repeat;
        final boolean waitForMech;
        String label;

        Step named(String l) { this.label = l; return this; }

        public Step(Path path, MechState onArrive) { this(path, null, onArrive); }

        public Step(Path path, MechState onStart, MechState onArrive) {
            this(() -> path, onStart, onArrive, false, false);
        }

        public Step(PathSource source, MechState onStart, MechState onArrive, boolean repeat) {
            this(source, onStart, onArrive, repeat, false);
        }

        public Step(PathSource source, MechState onStart, MechState onArrive,
                    boolean repeat, boolean waitForMech) {
            this.source = source;
            this.onStart = onStart;
            this.onArrive = onArrive;
            this.repeat = repeat;
            this.waitForMech = waitForMech;
        }
    }

    // Every path starts from where the robot actually is, not from the
    // nominal pose the route names. With interpolated heading a nominal
    // start commands a heading jump at the path start; the nominal pose
    // stays as the route's documentation and the no-follower fallback.
    protected Pose here(Pose nominal) {
        return follower != null ? follower.pose() : nominal;
    }

    protected static String at(Pose p) {
        return String.format(java.util.Locale.US, "%.0f,%.0f@%.0f",
                p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    protected Step shootLeg(Pose a, Pose b) {
        return new Step(() -> leg(here(a), b), MechState.SHOOTING_HIVE, null, false, true)
                .named("shootLeg -> " + at(b));
    }

    protected Step shootCurve(Pose a, Pose control, Pose b) {
        return new Step(() -> curve(here(a), control, b),
                MechState.SHOOTING_HIVE, null, false, true)
                .named("shootCurve -> " + at(b));
    }

    protected Step travelTo(Pose to, MechState onStart, MechState onArrive) {
        return new Step(() -> leg(follower.pose(), to), onStart, onArrive, false)
                .named("travelTo " + at(to));
    }

    protected Step curveTo(Pose control, Pose to, MechState onStart, MechState onArrive) {
        return new Step(() -> curve(follower.pose(), control, to), onStart, onArrive, false)
                .named("curveTo " + at(to));
    }

    protected Step curveTangentTo(Pose control, Pose to, MechState onStart, MechState onArrive) {
        return new Step(() -> curveTangent(follower.pose(), control, to),
                onStart, onArrive, false)
                .named("curveTangentTo " + at(to));
    }

    protected Step shootTo(Pose to) {
        return new Step(() -> legConst(follower.pose(), to),
                MechState.SHOOTING_HIVE, null, false, true)
                .named("shootTo " + at(to));
    }

    protected Step driveTo(Pose to, MechState onStart, MechState onArrive) {
        return new Step(() -> legConst(follower.pose(), to), onStart, onArrive, false)
                .named("driveTo " + at(to));
    }

    protected static Path legConst(Pose a, Pose b) {
        return Paths.line(a, b).linear(b, b);
    }

    public static int PRELOAD_POLLEN = 4;
    public static int PRELOAD_NECTAR = 0;

    protected int preloadPollen() { return PRELOAD_POLLEN; }
    protected int preloadNectar() { return PRELOAD_NECTAR; }

    // ---- turn splitting ----------------------------------------------------
    public static double TURN_LEG_IN = 10.0;
    public static double TURN_SPLIT_DEG = 90.0;

    protected static double wrapRad(double r) {
        while (r > Math.PI) r -= 2 * Math.PI;
        while (r <= -Math.PI) r += 2 * Math.PI;
        return r;
    }

    protected static boolean needsTurnLeg(Pose a, Pose b) {
        double dh = Math.abs(Math.toDegrees(wrapRad(b.heading() - a.heading())));
        return dh > TURN_SPLIT_DEG
                && Math.hypot(b.x() - a.x(), b.y() - a.y()) > TURN_LEG_IN * 2.5;
    }

    protected static Pose turnPoint(Pose a, Pose b) {
        double len = Math.hypot(b.x() - a.x(), b.y() - a.y());
        double f = len > 1e-6 ? Math.min(TURN_LEG_IN / len, 0.5) : 0.0;
        return new Pose(a.x() + (b.x() - a.x()) * f,
                        a.y() + (b.y() - a.y()) * f, b.heading());
    }

    protected Step turnLeg(Pose a, Pose b) {
        return new Step(() -> leg(here(a), turnPoint(here(a), b)), null, null, false)
                .named("turnLeg -> " + at(b));
    }

    protected Step turnTowards(Pose to) {
        return new Step(() -> legConst(follower.pose(), turnPoint(follower.pose(), to)),
                null, null, false)
                .named("turnTowards " + at(to));
    }

    public static double MECH_WAIT_MAX_S = 5.0;
    private long mechWaitStart = 0;

    private boolean mechDone() {
        if (mech.storageBusy() || mech.isShotLoading()) { mechWaitStart = 0; return false; }
        long now = System.currentTimeMillis();
        if (mechWaitStart == 0) mechWaitStart = now;
        if (mech.isOperationComplete() || (now - mechWaitStart) / 1000.0 > MECH_WAIT_MAX_S) {
            mechWaitStart = 0;
            return true;
        }
        return false;
    }

    protected RobotHardware robot;
    protected MechController mech;
    protected VisionController vision;
    protected ShotPlanner shooter;
    protected TurretController turret;
    protected Follower follower;

    protected ElapsedTime pathTimer = new ElapsedTime();
    protected ElapsedTime opModeTimer = new ElapsedTime();

    private Step[] steps = new Step[0];
    private int index = 0;
    private boolean launched = false;
    private boolean routeReleased = false;
    private boolean entered = false;
    private long emptySince = 0;

    // Interpolated heading on the travel legs now that the localiser is
    // tuned. Shots and parks go through legConst and stay snapped.
    public static boolean CONSTANT_HEADING = false;

    protected static Path leg(Pose a, Pose b) {
        if (CONSTANT_HEADING) return Paths.line(a, b).linear(b, b);
        return Paths.line(a, b).linear(a, b);
    }

    protected static Path curve(Pose a, Pose control, Pose b) {
        if (CONSTANT_HEADING) return Paths.curve(a, control, b).linear(b, b);
        return Paths.curve(a, control, b).linear(a, b);
    }

    protected static Path curveTangent(Pose a, Pose control, Pose b) {
        if (CONSTANT_HEADING) return Paths.curve(a, control, b).linear(b, b);
        return Paths.curve(a, control, b).tangent();
    }

    protected abstract ShotPlanner.Alliance alliance();
    protected abstract Pose startPose();
    protected abstract Step[] buildSteps();

    // Odometry Push keeps MatchState's pose live, so SEED_FROM_PUSH lets a
    // slice start from wherever the robot was pushed to.
    private Pose seedPose() {
        if (!SEED_FROM_PUSH || MatchState.savedAtMs == 0) return startPose();
        return new Pose(MatchState.poseX, MatchState.poseY,
                Math.toRadians(MatchState.headingDeg));
    }

    private void saveMatchState(Pose e) {
        MatchState.save(
                alliance() == ShotPlanner.Alliance.RED ? Red.ALLIANCE : Blue.ALLIANCE,
                e.x(), e.y(), Math.toDegrees(e.heading()),
                mech.countPollen, mech.countNectar, mech.isDeployed(),
                mech.cellPollenIn, mech.cellNectarIn);
    }

    @Override
    public void init() {

        robot   = new RobotHardware(hardwareMap, telemetry);
        shooter = new ShotPlanner(alliance());
        vision  = new VisionController(robot, shooter);
        turret  = new TurretController(robot);
        mech    = new MechController(robot, vision, shooter, turret);

        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.setState(MechState.START);
        mech.initPositions(true);
        mech.countPollen = preloadPollen();
        mech.countNectar = preloadNectar();
        turret.zeroAtServoZero();

        follower = Constants.create(hardwareMap);
        if (follower != null) {
            follower.holdEnd.set(true);
            follower.setPose(seedPose());
        }

        steps = buildSteps();
        telemetry.addLine(follower == null
                ? "FOLLOWER IS NULL -- no drivetrain, mech only"
                : "ready, " + steps.length + " steps");
        if (STEP_MODE) telemetry.addLine("STEP_MODE: A releases each step");
        if (FIRST_STEP != 0 || LAST_STEP >= 0)
            telemetry.addData("Slice", FIRST_STEP + " .. "
                    + (LAST_STEP < 0 ? "end" : String.valueOf(LAST_STEP)));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        turret.update();
        telemetry.addLine("Start with arm deployed. Check preload inventory.");
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        vision.serviceDashboardStream();
        telemetry.addData("Dashboard camera", vision.dashboardStatus());
        if (follower != null) mech.updatePose(follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        mech.dashboardField();
        telemetry.addData("Turret", turret.getHomeMessage());
        telemetry.update();
    }

    @Override
    public void start() {
        started = true;
        opModeTimer.reset();
        if (follower != null) follower.hold(follower.pose());
        pathTimer.reset();
        stepHeld = STEP_MODE;
        pStepA = gamepad1.a;
    }

    @Override
    public void loop() {
        if (follower == null || !started) return;
        follower.update();
        Pose current = follower.pose();
        if (robot.pinpoint.getDeviceStatus() != com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.READY
                || !Double.isFinite(current.x()) || !Double.isFinite(current.y()) || !Double.isFinite(current.heading())) {
            started = false;
            follower.stop();
            follower.drivetrain.stop();
            mech.cancelPractice();
            telemetry.addLine("Route stopped. Check Pinpoint before restarting.");
            telemetry.update();
            return;
        }
        feedPose();
        serviceStepGate();
        advance();
        mech.setHiveDriveState(true, follower.following());
        mech.update();
        if (launched && index < steps.length && steps[index].repeat && !mech.canSeek()) {
            follower.hold(follower.pose());
            launched = false;
            emptySince = 0;
        }

        if (index >= steps.length && !routeReleased) {
            if (!follower.holding()) follower.hold(follower.pose());
            mech.setState(MechState.IDLE);
            if (mech.storageBusy()) return;
            mech.stopAll();
            routeReleased = true;
        }

        telemetry.addData("Step", index + " / " + steps.length + "  " + stepLabel());
        if (STEP_MODE) telemetry.addData("Gate", stepHeld ? "HELD -- press A" : "running");
        telemetry.addData("Path s", "%.1f", pathTimer.seconds());
        telemetry.addData("Match s", "%.1f", opModeTimer.seconds());
        mech.allTelemetry();
    }

    private void feedPose() {
        Pose p = follower.pose();
        double headingDeg = Math.toDegrees(p.heading());
        mech.updatePose(p.x(), p.y(), headingDeg);
        vision.setPose(p.x(), p.y(), headingDeg);
    }

    // ---- step testing ------------------------------------------------------
    // FIRST_STEP/LAST_STEP run a slice of the route; STEP_MODE holds before
    // each one until A. Paths build from the live pose, so a slice started
    // anywhere on the field runs the same shape it would mid-route.
    public static int FIRST_STEP = 0;
    public static int LAST_STEP = -1;
    private boolean started;
    public static boolean STEP_MODE = false;
    public static boolean SEED_FROM_PUSH = false;
    private boolean stepHeld = false;
    private boolean pStepA = false;

    protected String stepLabel() {
        if (index >= steps.length) return "done";
        String l = steps[index].label;
        return l == null ? "step " + index : l;
    }

    // Polled every loop so a press during a running path is not mistaken for
    // a stale level when the next step asks for the gate.
    private void serviceStepGate() {
        boolean a = gamepad1.a;
        if (a && !pStepA) stepHeld = false;
        pStepA = a;
    }

    private boolean stepGateOpen() {
        return !STEP_MODE || !stepHeld;
    }

    private void advance() {
        if (index < FIRST_STEP) {
            index = FIRST_STEP;
            entered = false; launched = false;
        }
        if (index >= steps.length) return;
        if (LAST_STEP >= 0 && index > LAST_STEP) { index = steps.length; return; }
        if (!launched && !stepGateOpen()) return;
        Step s = steps[index];

        if (!launched) {
            if (!entered && s.onStart != null) mech.setState(s.onStart);
            entered = true;

            Path p = s.source.build();
            if (p == null) {
                if (s.repeat) {
                    long now = System.currentTimeMillis();
                    if (emptySince == 0) emptySince = now;
                    if ((now - emptySince) / 1000.0 < SWEEP_ACQUIRE_S) return;
                }
                if (s.onArrive != null) mech.setState(s.onArrive);
                index++; entered = false;
                emptySince = 0; mechWaitStart = 0;
                return;
            }
            emptySince = 0;
            follower.follow(p);
            launched = true;
            pathTimer.reset();
            return;
        }

        if (follower.isBusy()) return;
        if (s.waitForMech && !mechDone()) return;
        launched = false;
        if (s.repeat) return;
        if (s.onArrive != null) mech.setState(s.onArrive);
        index++;
        entered = false;
        mechWaitStart = 0;
        stepHeld = STEP_MODE;
    }

    // ---- ball sweep --------------------------------------------------------

    public static double SWEEP_ACQUIRE_S = 1.0;
    public static int SWEEP_MAX_BALLS = 4;
    public static double SWEEP_BUDGET_S = 8.0;

    protected Step sweep() {
        final BallSeek seeker = new BallSeek();
        final ElapsedTime budget = new ElapsedTime();
        final boolean[] fresh = { true };
        return new Step(() -> {
            if (fresh[0]) { budget.reset(); fresh[0] = false; }
            if (mech.countPollen + mech.countNectar >= SWEEP_MAX_BALLS) return null;
            if (budget.seconds() > SWEEP_BUDGET_S) return null;
            if (!mech.canSeek()) {
                seeker.reset("intake");
                return null;
            }
            Pose here = follower.pose();
            long now = System.nanoTime() / 1000000L;
            Pose to = seeker.target(here, vision.getBallDetector().getDetections(),
                    mech.allianceTeamNectar(), mech.countNectar < 3, now);
            telemetry.addData("Seek", seeker.status(now));
            if (to == null) return null;
            return leg(here, to);
        }, MechState.INTAKE_FIELD, null, true).named("sweep");
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
            if (mech != null && started) saveMatchState(follower.pose());
        }
        if (vision != null) vision.stopDashboardStream();
        if (mech != null) mech.stopAll();
        if (vision != null) vision.stop();
    }
}
