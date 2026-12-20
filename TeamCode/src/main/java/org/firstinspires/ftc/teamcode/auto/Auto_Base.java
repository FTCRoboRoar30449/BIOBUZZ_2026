package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.IOException;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.ShooterBlue;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.HiveVolley;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.MechState;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;
import org.firstinspires.ftc.teamcode.robot.BallSeek;

@Config
public abstract class Auto_Base extends OpMode {

    protected interface PathSource { Path build(); }

    protected static final class Step {
        final PathSource source;
        final MechState onStart, onArrive;
        final boolean repeat;
        final Pose shotGoal;
        String label;

        Step named(String l) { this.label = l; return this; }

        public Step(Path path, MechState onArrive) { this(path, null, onArrive); }

        public Step(Path path, MechState onStart, MechState onArrive) {
            this(() -> path, onStart, onArrive, false, null);
        }

        public Step(PathSource source, MechState onStart, MechState onArrive, boolean repeat) {
            this(source, onStart, onArrive, repeat, null);
        }

        public Step(PathSource source, MechState onStart, MechState onArrive,
                    boolean repeat, Pose shotGoal) {
            this.source = source;
            this.onStart = onStart;
            this.onArrive = onArrive;
            this.repeat = repeat;
            this.shotGoal = shotGoal;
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

    protected HiveVolley.Settings close;
    protected String shotError;

    // Shift by the hive spacing, then rotate the opposite audience mark for
    // scoring. A simple X mirror would also mirror the pollen barrel offset.
    protected Pose closePoint(boolean scoring) {
        double separation = ShooterBlue.goalX(ShooterBlue.Target.AUDIENCE_SIDE)
                - ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE);
        boolean blue = alliance() == ShooterAdapter.Alliance.BLUE;
        double x = close.redX + (blue != scoring ? separation : 0);
        return scoring ? new Pose(144-x, 144-close.y, -Math.PI/2)
                       : new Pose(x, close.y, Math.PI/2);
    }

    protected boolean onShotMark(Pose p, Pose goal) {
        return Math.hypot(p.x()-goal.x(), p.y()-goal.y()) <= 1.25
                && Math.abs(Math.IEEEremainder(Math.toDegrees(p.heading()-goal.heading()),360)) <= 3;
    }

    protected boolean shotInterrupted(boolean steady) {
        return !steady || !turret.isHomed() || !mech.hasMatchVolley()
                || (mech.isOperationComplete() && !mech.matchFeedCompleted());
    }

    protected Step shootLeg(Pose a, Pose b) {
        Pose goal = closePoint(b.y() > 72);
        return new Step(() -> leg(here(a), goal), MechState.IDLE, null, false, goal)
                .named("shootLeg -> " + at(goal));
    }

    protected Step shootCurve(Pose a, Pose control, Pose b) {
        Pose goal = closePoint(b.y() > 72);
        return new Step(() -> curve(here(a), control, goal), MechState.IDLE, null, false, goal)
                .named("shootCurve -> " + at(goal));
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
        Pose goal = closePoint(to.y() > 72);
        return new Step(() -> legConst(follower.pose(), goal), MechState.IDLE, null, false, goal)
                .named("shootTo " + at(goal));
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

    private MatchRoute shotRoute;

    protected RobotHardware robot;
    protected MechController mech;
    protected VisionController vision;
    protected ShooterAdapter shooter;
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

    protected abstract ShooterAdapter.Alliance alliance();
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
                alliance() == ShooterAdapter.Alliance.RED ? Red.ALLIANCE : Blue.ALLIANCE,
                e.x(), e.y(), Math.toDegrees(e.heading()),
                mech.countPollen, mech.countNectar, mech.isDeployed(),
                mech.cellPollenIn, mech.cellNectarIn);
    }

    @Override
    public void init() {

        robot   = new RobotHardware(hardwareMap, telemetry);
        shooter = new ShooterAdapter(alliance());
        vision  = new VisionController(robot, shooter);
        turret  = new TurretController(robot);
        mech    = new MechController(robot, vision, shooter, turret);
        mech.enableAutoShots();
        try {
            close = HiveVolley.readAutoShot(hardwareMap.appContext.getAssets().open(HiveVolley.CSV));
        } catch (IOException e) {
            shotError = "Check " + HiveVolley.CSV + " - " + e.getMessage();
        }

        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();
        mech.setState(MechState.START);
        mech.initPositions();
        mech.countPollen = preloadPollen();
        mech.countNectar = preloadNectar();
        turret.zeroAtServoZero();

        follower = Constants.create(hardwareMap);
        if (follower != null) follower.setPose(seedPose());

        steps = shotError == null ? buildSteps() : new Step[0];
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
        vision.serviceDashboardStream();
        if (follower != null) mech.updatePose(follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        mech.dashboardField();
        telemetry.addLine("Auto intake 0% | arm stowed");
        telemetry.addData("Pollen shot", shotError == null ? close+" | 0 deg pivot" : shotError);
        telemetry.addData("Turret", turret.getHomeMessage());
        telemetry.update();
    }

    @Override
    public void start() {
        opModeTimer.reset();
        pathTimer.reset();
        stepHeld = STEP_MODE;
        pStepA = gamepad1.a;
    }

    @Override
    public void loop() {
        if (shotError != null) {
            telemetry.addData("Stopped", shotError);
            telemetry.update();
            return;
        }
        if (follower == null) {
            telemetry.addLine("FOLLOWER IS NULL -- mech only, cannot drive");
            mech.update();
            mech.allTelemetry();
            return;
        }
        follower.update();
        feedPose();
        serviceStepGate();
        advance();
        if (shotError == null) mech.update();

        if (index >= steps.length && !routeReleased) {
            follower.manual(0, 0, 0);
            routeReleased = true;
        }

        telemetry.addData("Step", index + " / " + steps.length + "  " + stepLabel());
        if (shotRoute != null) telemetry.addData("Pollen shot", shotRoute.phase+" | "+mech.hiveShotStatus());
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
                emptySince = 0;
                return;
            }
            emptySince = 0;
            follower.follow(p);
            if (s.shotGoal != null) {
                vision.startHiveAprilTagPipeline();
                shotRoute = new MatchRoute(true, false);
            }
            launched = true;
            pathTimer.reset();
            return;
        }

        if (s.shotGoal != null) {
            if (!finishShot(s.shotGoal)) return;
            shotRoute = null;
        } else if (follower.isBusy()) return;
        launched = false;
        if (s.repeat) return;
        if (s.onArrive != null) mech.setState(s.onArrive);
        index++;
        entered = false;
        stepHeld = STEP_MODE;
    }

    // A shooting leg first reaches its mark. Never start the timed belt on the way there.
    private boolean finishShot(Pose goal) {
        boolean steady = mech.isSteadyEnoughToFire();
        ShooterAdapter.Target expected = goal.y()>72 ? ShooterAdapter.Target.SCORING_SIDE
                                                     : ShooterAdapter.Target.AUDIENCE_SIDE;
        ShooterAdapter.Target seen = vision.getRaisedTarget();
        MatchRoute.Phase before = shotRoute.phase;
        double now = pathTimer.seconds();
        if (before == MatchRoute.Phase.SHOOT && shotInterrupted(steady)) {
            shotRoute.abort(now, "Shot interrupted - "+mech.hiveShotStatus());
        } else {
            shotRoute.tick(now, follower.isBusy(), onShotMark(follower.pose(),goal), steady,
                    turret.isHomed(), mech.matchFeedCompleted(), seen!=null && seen!=expected);
        }
        if (before != shotRoute.phase) {
            if (shotRoute.phase == MatchRoute.Phase.SETTLE) {
                follower.manual(0,0,0);
            } else if (shotRoute.phase == MatchRoute.Phase.SHOOT) {
                String blocked = mech.startMatchVolley(close);
                if (blocked != null) shotRoute.abort(now, blocked);
            }
        }
        if (!shotRoute.finished()) return false;
        mech.setState(MechState.IDLE);
        if (shotRoute.phase == MatchRoute.Phase.ABORT) {
            shotError = shotRoute.note;
            follower.manual(0,0,0);
            follower.update();
            mech.stopAll();
            return false;
        }
        return true;
    }

    // ---- ball sweep --------------------------------------------------------

    public static double SWEEP_ACQUIRE_S = 1.0;
    public static int SWEEP_MAX_BALLS = 4;
    public static double SWEEP_BUDGET_S = 8.0;

    protected Step sweep() {
        final ElapsedTime budget = new ElapsedTime();
        final boolean[] fresh = { true };
        return new Step(() -> {
            if (fresh[0]) { budget.reset(); fresh[0] = false; }
            if (mech.countPollen + mech.countNectar >= SWEEP_MAX_BALLS) return null;
            if (budget.seconds() > SWEEP_BUDGET_S) return null;
            Pose here = follower.pose();
            Pose to = BallSeek.targetFor(here,
                    vision.nearestWantedBall(mech.allianceTeamNectar()));
            if (to == null) return null;
            return leg(here, to);
        }, MechState.INTAKE_FIELD, null, true).named("sweep");
    }

    @Override
    public void stop() {
        if (follower != null && mech != null) saveMatchState(follower.pose());
        if (vision != null) vision.stopDashboardStream();
        if (mech != null) mech.stopAll();
        if (vision != null) vision.stop();
    }
}

