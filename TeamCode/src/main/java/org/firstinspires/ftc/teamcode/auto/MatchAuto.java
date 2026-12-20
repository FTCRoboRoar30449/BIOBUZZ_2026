package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.robot.MechState;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

/** Independent of the step tester. Only INIT accepts driver choices. */
public abstract class MatchAuto extends Auto_Base {
    private boolean scoring, shoot, park, lastX, lastY;
    private MatchRoute route;
    private Pose destination;
    private boolean red() { return alliance() == ShooterAdapter.Alliance.RED; }
    @Override protected int preloadPollen() { return 4; }
    @Override protected int preloadNectar() { return 0; }
    @Override protected Step[] buildSteps() { return new Step[0]; }
    @Override protected Pose startPose() {
        if (scoring) return red() ? Red.START_FAR : Blue.START_FAR;
        return red() ? Red.START : Blue.START;
    }

    @Override public void init_loop() {
        if (gamepad1.dpad_left) scoring = false;
        if (gamepad1.dpad_right) scoring = true;
        if (gamepad1.x && !lastX) shoot = !shoot;
        if (gamepad1.y && !lastY) park = !park;
        if (gamepad1.b) { shoot = false; park = false; }
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        turret.update();
        telemetry.addData("Match", "%s  %s  %s", alliance(), scoring ? "SCORING" : "AUDIENCE", at(startPose()));
        telemetry.addData("Route", "LEAVE   shoot=%s   park=%s", shoot, park);
        telemetry.addLine("Auto intake 0% | arm stowed");
        if (shoot) telemetry.addData("Pollen shot", shotError == null ? close+" | 0 deg pivot" : shotError);
        telemetry.addLine("GP1 left audience / right scoring | X shoot | Y park | B leave only");
        telemetry.addLine("Assumes four pollen loaded. Verify start and clear path.");
        if (follower == null) telemetry.addLine("NO DRIVE");
        telemetry.update();
    }

    @Override public void start() {
        super.start();
        mech.startRunLog("MatchAuto");
        mech.requireHiveSide(scoring ? ShooterAdapter.Target.SCORING_SIDE : ShooterAdapter.Target.AUDIENCE_SIDE);
        route = new MatchRoute(shoot, park);
        if (follower == null) { mech.stopAll(); return; }
        if (shoot && shotError != null) {
            route.abort(0, shotError);
            mech.stopAll();
            return;
        }
        follower.setPose(startPose());
        mech.setState(MechState.IDLE);
        Pose leave = scoring ? (red() ? Red.SHOOT_CLOSE_SCO : Blue.SHOOT_CLOSE_SCO)
                             : (red() ? Red.SHOOT_CLOSE_AUD : Blue.SHOOT_CLOSE_AUD);
        drive(shoot ? closePoint(scoring) : leave);
    }

    private void drive(Pose end) {
        destination = end;
        follower.follow(leg(follower.pose(), end));
    }

    private void stopDrive() {
        follower.manual(0, 0, 0);
        follower.update();
    }

    @Override public void loop() {
        if (follower == null) { telemetry.addLine("No drive. Stopped."); telemetry.update(); return; }
        if (route.finished()) {
            telemetry.addData("Auto", route.phase+" | "+route.note);
            telemetry.update();
            return;
        }
        follower.update();
        Pose p = follower.pose();
        double heading = Math.toDegrees(p.heading());
        mech.updatePose(p.x(), p.y(), heading);
        vision.setPose(p.x(), p.y(), heading);
        boolean near = Math.hypot(p.x()-destination.x(), p.y()-destination.y()) <= 3
                && Math.abs(Math.toDegrees(Math.IEEEremainder(p.heading()-destination.heading(), 2*Math.PI))) <= 10;
        if (shoot && (route.phase == MatchRoute.Phase.LEAVE || route.phase == MatchRoute.Phase.SETTLE
                || route.phase == MatchRoute.Phase.SHOOT)) near = onShotMark(p,destination);
        boolean busy = follower.isBusy();
        mech.setHiveDriveState(true, busy || !near);
        ShooterAdapter.Target expected = scoring ? ShooterAdapter.Target.SCORING_SIDE
                                                 : ShooterAdapter.Target.AUDIENCE_SIDE;
        ShooterAdapter.Target seen = vision.getRaisedTarget();
        MatchRoute.Phase before = route.phase;
        boolean steady = mech.isSteadyEnoughToFire();
        if (before == MatchRoute.Phase.SHOOT && shotInterrupted(steady)) {
            route.abort(opModeTimer.seconds(), "Shot interrupted - "+mech.hiveShotStatus());
        } else {
            route.tick(opModeTimer.seconds(), busy, near, steady,
                    turret.isHomed(), mech.matchFeedCompleted(), seen != null && seen != expected);
        }
        if (before != route.phase) {
            if (route.phase != MatchRoute.Phase.SHOOT) mech.setState(MechState.IDLE);
            switch (route.phase) {
                case SETTLE: follower.manual(0,0,0); break;
                case SHOOT:
                    String blocked = mech.startMatchVolley(close);
                    if (blocked != null) {
                        route.abort(opModeTimer.seconds(),blocked);
                        stopDrive();
                        mech.stopAll();
                    }
                    break;
                case CLEAR:
                    drive(scoring ? (red() ? Red.PRE_SCO_MID : Blue.PRE_SCO_MID)
                                  : (red() ? Red.PRE_AUD_PARK : Blue.PRE_AUD_PARK));
                    break;
                case PARK:
                    // Stay square to the perimeter instead of sweeping the corners into the wall.
                    Pose goal = red() ? Red.PARK : Blue.PARK;
                    drive(new Pose(goal.x(), goal.y(), destination.heading()));
                    break;
                case DONE:
                case ABORT: stopDrive(); mech.stopAll(); break;
                default: break;
            }
        }
        if (!route.finished()) mech.update();
        telemetry.addData("Auto", "%.1fs  %s  %s", opModeTimer.seconds(), route.phase, route.note);
        telemetry.addData("Pose / target", "%s / %s", at(p), at(destination));
        telemetry.addData("Pollen left", mech.countPollen);
        if (route.phase == MatchRoute.Phase.SHOOT) telemetry.addData("Hive", mech.hiveShotStatus());
        telemetry.update();
    }

    @Override public void stop() {
        try { super.stop(); }
        finally { if (mech != null) mech.closeRunLog(); }
    }
}
