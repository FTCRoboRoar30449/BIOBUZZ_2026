package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.auto.Auto_Base;
import org.firstinspires.ftc.teamcode.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.auto.MatchRoute.Phase;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** The two imported Pedro routes with the same fixed pollen volley as Hive Drive. */
public abstract class CloseParkAuto extends Auto_Base {
    // Extra stationary time after the normal 200 ms arrival check, before spin-up.
    private static final int SHORT_PATH_SHOT_DELAY_MS = 500;
    protected abstract boolean routeOne();
    private int shotDelayMs() { return routeOne() ? 0 : SHORT_PATH_SHOT_DELAY_MS; }
    private boolean blue() { return alliance() == ShooterAdapter.Alliance.BLUE; }
    private boolean audience() { return routeOne() != blue(); }
    private MatchRoute route;
    private Pose goal, destination, legStart;
    private boolean shoot = true;
    private String error, result = "Waiting";

    // Route 1 is red_A_Shoot_PreL_Park_field. Route 2 is auto_r1_s_g_p.
    // Both legs of route 2 deliberately use -90 on Red, including the start.
    private Pose fromRed(double x, double y) {
        return new Pose(blue() ? 144-x : x, blue() ? 144-y : y,
                Math.toRadians(audience() ? 90 : -90));
    }
    @Override protected Pose startPose() {
        return routeOne() ? fromRed(56.242295, 9.092466) : fromRed(61.330479, 131.693493);
    }
    private Pose clearPose() { return fromRed(21.268836, 34.357021); }
    private Pose parkPose() { return routeOne() ? fromRed(12, 100) : fromRed(11, 115); }
    @Override protected int preloadPollen() { return 4; }
    @Override protected int preloadNectar() { return 0; }
    @Override protected Step[] buildSteps() { return new Step[0]; }

    private ShooterAdapter.Target target() {
        return audience() ? ShooterAdapter.Target.AUDIENCE_SIDE : ShooterAdapter.Target.SCORING_SIDE;
    }

    @Override public void init() {
        super.init();
        // This loop services turret and camera itself.
        mech.enableHiveDrive();
        error = shotError;
        if (error == null) {
            goal = closePoint(!audience());
            if (shooter.hiveTargetForPosition(goal.x(), goal.y()) != target())
                error = "Close shot outside selected hive zone";
        }
        if (follower == null) error = "No drive";
    }

    private static String coords(Pose p) {
        return String.format(Locale.US,"%.2f, %.2f @ %.0f deg",p.x(),p.y(),Math.toDegrees(p.heading()));
    }

    private boolean ready() { return "READY".equals(robot.pinpoint.getDeviceStatus().toString()); }

    @Override public void init_loop() {
        turret.update();
        telemetry.addLine("Auto intake 0% | arm stowed");
        if (gamepad1.b) shoot = false;
        else if (gamepad1.x) shoot = true;
        telemetry.addData("Start", "%s %d %s | %s", alliance(), routeOne()?1:2,
                audience()?"AUDIENCE":"SCORING", coords(startPose()));
        if (error != null) telemetry.addData("BLOCKED", error);
        else {
            telemetry.addData("Close", coords(goal));
            telemetry.addData("Shot", shoot ? close+" | 0 deg pivot" : "DRY RUN - no shot");
            if (shoot && shotDelayMs()>0) telemetry.addData("Extra pause before spin-up", shotDelayMs()+" ms");
            telemetry.addData("Park", coords(parkPose()));
            telemetry.addLine("G1 B dry run | X shoot four pollen | INIT only");
            if (!ready()) telemetry.addLine("Wait for Pinpoint READY");
        }
        telemetry.update();
    }

    @Override public void start() {
        super.start();
        mech.startRunLog(routeOne() ? "ClosePark1" : "ClosePark2");
        route = new MatchRoute(shoot, true, routeOne(), shotDelayMs());
        mech.countPollen = shoot ? 4 : 0;
        mech.setState(MechState.IDLE);
        if (error != null || !ready()) {
            abort(error != null ? error : "Pinpoint not ready");
            return;
        }
        follower.setPose(startPose());
        result = shoot ? "Waiting for mark" : "Dry run";
        drive(goal);
    }

    private void drive(Pose end) {
        legStart = follower.pose();
        destination = end;
        mech.practiceEvent("Drive from " + coords(legStart) + " to " + coords(end));
        follower.follow(leg(legStart,end).with(Constants.foresightConfig.maxVelocityConstraint.at(20.0)));
    }

    private String xTravel(Pose p) {
        return String.format(Locale.US,"X moved %+.2f in | planned %+.2f in",
                p.x()-legStart.x(), destination.x()-legStart.x());
    }

    private void halt() {
        if (follower != null) { follower.manual(0,0,0); follower.update(); }
        mech.setState(MechState.IDLE);
        mech.stopAll();
        mech.practiceEvent(route.phase+" "+route.note+" | "+result);
    }

    private void abort(String why) {
        route.abort(opModeTimer.seconds(),why);
        halt();
    }

    private void advance() {
        follower.update();
        Pose p = follower.pose();
        if (!ready() || !Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading())) {
            abort("Lost odometry");
            return;
        }
        mech.updatePose(p.x(),p.y(),Math.toDegrees(p.heading()));
        vision.setPose(p.x(),p.y(),Math.toDegrees(p.heading()));
        turret.update();
        ShooterAdapter.Target seen = vision.updateRaisedTarget();
        Phase before = route.phase;
        // Catch sustained travel away from the intended side before the path timeout.
        // Use field X, independent of the direction the driver is facing.
        if (audience() && (before == Phase.LEAVE || before == Phase.CLEAR || before == Phase.PARK)) {
            double dx = destination.x()-legStart.x();
            double moved = p.x()-legStart.x();
            if (Math.abs(dx) >= 5 ? moved*Math.signum(dx) < -2
                    : moved < Math.min(0,dx)-2 || moved > Math.max(0,dx)+2) {
                abort("Check X direction - "+xTravel(p));
                return;
            }
        }
        boolean steady = mech.isSteadyEnoughToFire();
        boolean near = onShotMark(p, destination);
        if (before == Phase.SHOOT && shotInterrupted(steady)) {
            abort("Shot interrupted - "+mech.hiveShotStatus());
            return;
        }
        route.tick(opModeTimer.seconds(), follower.isBusy(), near, steady, turret.isHomed(),
                mech.matchFeedCompleted(), seen != null && seen != target());
        if (route.phase != before) {
            mech.practiceEvent(route.phase+" "+route.note+" at "+coords(p));
            if (route.finished()) { halt(); return; }
            switch (route.phase) {
                case SETTLE:
                    follower.manual(0,0,0);
                    break;
                case SHOOT:
                    String blocked = mech.startMatchVolley(close);
                    if (blocked != null) { abort(blocked); return; }
                    break;
                case CLEAR:
                case PARK:
                    if (before == Phase.SHOOT || before == Phase.SETTLE)
                        result = mech.matchFeedCompleted() ? "Timed feed complete" : route.note;
                    mech.setState(MechState.IDLE);
                    drive(route.phase == Phase.CLEAR ? clearPose() : parkPose());
                    break;
                default: break;
            }
        }
        if (!route.finished()) mech.update();
    }

    @Override public void loop() {
        if (!route.finished()) advance();
        telemetry.addData("Route", "%.1fs | %s | %s", opModeTimer.seconds(), route.phase, route.note);
        if (destination != null) {
            telemetry.addData("Pose / goal", coords(follower.pose())+" / "+coords(destination));
            telemetry.addLine(xTravel(follower.pose()));
        }
        telemetry.addData("Pollen",route.phase == Phase.SHOOT ? mech.hiveShotStatus() : result);
        telemetry.update();
    }

    @Override public void stop() {
        try {
            if (route != null && !route.finished()) abort("Driver Station STOP");
            super.stop();
        } finally { if (mech != null) mech.closeRunLog(); }
    }
}
