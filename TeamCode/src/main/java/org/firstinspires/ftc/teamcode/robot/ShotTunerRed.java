package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.Iterator;
import java.util.Locale;

/**
 * Pose-by-pose shot calibration on one controller.
 *
 * <p>Drive to the pose on screen, load, fire, and say where the ball crossed the vertical plane just
 * in front of the HIVE. The correction is applied immediately, so the same pose can be re-shot until
 * it is right, and every shot - including the misses on the way there - goes to the run log.
 *
 * <p><b>This is not a smaller {@code CellShotPracticeRed}.</b> That one carries four trial modes, CSV
 * browsing, seed loading and dual-lane editing across 619 lines, and did not work on the field. There
 * is no mode selector here and no follower: the operator positions the robot. The arithmetic lives in
 * {@link ShotTuneModel}, which is SDK-free and therefore actually testable.
 *
 * <p>The intake and indexer behaviour is {@link MechController#useAdaptivePracticeTuning}, tuned on
 * 30 Dec and reused verbatim rather than reinvented.
 */
@TeleOp(name = "Shot Tuner RED", group = "calibration")
public final class ShotTunerRed extends DriveOpMode {

    /** The four loads at every pose, in order. Pollen last, since it is the lane under study. */
    private static final boolean[] STAGE_NECTAR = {true, true, false, false};
    private static final int[] STAGE_COUNT = {1, 3, 1, 4};

    private enum Phase { LOAD, SHOOT, GRADE }

    private final DriveController driveControl = new DriveController(0);
    private final ShotTuneModel model = new ShotTuneModel();

    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private MechController mech;
    private VoltageSensor battery;

    private int poseIndex;          // 0-based into ShotTuneModel.POSES
    private int stage;              // 0-based into STAGE_*
    private int ballIndex = 1;      // 1-based within the stage
    private Phase phase = Phase.LOAD;

    private ShotTuneModel.Vert gradeV = ShotTuneModel.Vert.NONE;
    private ShotTuneModel.Horiz gradeH = ShotTuneModel.Horiz.NONE;
    private boolean gradeScored;
    private boolean intakeTuned = true;

    private double liveX = Double.NaN, liveY, liveYaw;
    private double shotRange, shotTurret, shotHood, shotRpm, shotHit, shotVolts;
    private double laneRange, laneTurret, laneHood, laneRpm;
    private boolean laneValid;
    private String note = "Drive to the pose. X load, A shoot, d-pad grade, RB confirm.";
    private String lastBand = "";

    private int previous;
    private static final int A = 1, B = 2, X = 4, Y = 8, LB = 16, RB = 32,
            UP = 64, DOWN = 128, LEFT = 256, RIGHT = 512, START = 1024, BACK = 2048;

    private static int buttons(Gamepad g) {
        return (g.a ? A : 0) | (g.b ? B : 0) | (g.x ? X : 0) | (g.y ? Y : 0)
                | (g.left_bumper ? LB : 0) | (g.right_bumper ? RB : 0)
                | (g.dpad_up ? UP : 0) | (g.dpad_down ? DOWN : 0)
                | (g.dpad_left ? LEFT : 0) | (g.dpad_right ? RIGHT : 0)
                | (g.start ? START : 0) | (g.back ? BACK : 0);
    }

    private ShotTuneModel.Pose target() { return ShotTuneModel.POSES[poseIndex]; }

    private boolean nectarStage() { return STAGE_NECTAR[stage]; }

    private int stageCount() { return STAGE_COUNT[stage]; }

    // B is the brake everywhere else in this codebase, but here it is the "missed" grade. The
    // operator has no second pad to brake with, so the stick release plus Pedro hold does that job.
    @Override protected Pose initialPose() {
        ShotTuneModel.Pose p = target();
        return new Pose(p.x, p.y, Math.toRadians(p.headingDeg));
    }

    @Override protected double powerLimit() { return gamepad1.left_trigger > .5 ? .35 : 1; }

    @Override public void init() {
        super.init();
        RobotHardware robot = new RobotHardware(hardwareMap, telemetry);
        planner = ShotPlanner.forPractice();
        planner.cellPracticeRegion(true);
        turret = new TurretController(robot);
        vision = new VisionController(robot, planner);
        mech = new MechController(robot, vision, planner, turret);
        // The 30 Dec intake and indexer tuning. Guarded the same way TeleopBase guards it, because a
        // calibration session is worth more degraded than not starting at all.
        try {
            mech.useAdaptivePracticeTuning();
        } catch (IllegalArgumentException | IllegalStateException e) {
            intakeTuned = false;
            note = "Adaptive intake unavailable: " + e.getMessage();
        }
        mech.requireHiveSide(ShotPlanner.Target.AUDIENCE_SIDE);
        mech.initPositions(true);
        turret.zeroForPreparedPractice();
        mech.setState(MechState.IDLE);
        Iterator<VoltageSensor> sources = hardwareMap.voltageSensor.iterator();
        if (sources.hasNext()) battery = sources.next();
        mech.startRunLog("ShotTuner");
    }

    @Override public void init_loop() {
        boolean changed = false;
        int pressed = edges();
        if ((pressed & START) != 0) { nextPose(); changed = true; }
        if ((pressed & BACK) != 0) { previousPose(); changed = true; }
        if (changed) resetInitialPose();
        super.init_loop();
        turret.update();
        ShotTuneModel.Pose p = target();
        telemetry.addData("Pose", "%d of %d  (%.0f, %.0f) @ %.0f deg",
                p.index, ShotTuneModel.POSES.length, p.x, p.y, p.headingDeg);
        telemetry.addData("POLLEN ref", "range %.1f in  turret %+.1f  hood %.1f  %s",
                p.rangeIn, p.turretDeg, p.hoodDeg, p.inPocket ? "in pocket" : "outside pocket");
        telemetry.addLine("START next pose, BACK previous, then press play.");
    }

    private int edges() {
        int now = buttons(gamepad1);
        int pressed = now & ~previous;
        previous = now;
        return pressed;
    }

    private void nextPose() {
        poseIndex = (poseIndex + 1) % ShotTuneModel.POSES.length;
        resetStage();
    }

    private void previousPose() {
        poseIndex = (poseIndex + ShotTuneModel.POSES.length - 1) % ShotTuneModel.POSES.length;
        resetStage();
    }

    private void resetStage() {
        stage = 0;
        ballIndex = 1;
        phase = Phase.LOAD;
        clearGrade();
    }

    private void clearGrade() {
        gradeV = ShotTuneModel.Vert.NONE;
        gradeH = ShotTuneModel.Horiz.NONE;
        gradeScored = false;
    }

    @Override protected DrivePowers request(Pose p) {
        double yaw = Math.toDegrees(p.heading());
        liveX = p.x();
        liveY = p.y();
        liveYaw = yaw;
        mech.updatePose(p.x(), p.y(), yaw);
        vision.setPose(p.x(), p.y(), yaw);
        return driveControl.command(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, p.heading());
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech == null) return;
        if (!enabled) {
            mech.cancelPractice();
            previous = 0;
            return;
        }

        int pressed = edges();
        solveLane();
        ShotTuneModel.Offset off = model.offsetFor(laneRange, laneTurret);
        mech.practiceTurretTrimDeg = off.turretDeg;
        mech.practiceRpmTrim = off.rpm;

        if ((pressed & START) != 0) { nextPose(); note = "Pose " + target().index; }
        if ((pressed & BACK) != 0) { phase = Phase.SHOOT; clearGrade(); note = "Re-shoot"; }

        switch (phase) {
            case LOAD: load(pressed); break;
            case SHOOT: shoot(pressed); break;
            case GRADE: grade(pressed); break;
        }

        mech.setHiveDriveState(true, false);
        // mech.update() services the turret itself. Calling turret.update() again here breaks the
        // arrival latch: the first field run timed out in AIM with the turret already parked 0.016
        // deg from its commanded 19.7. CellShotPracticeRed does not call it in its run loop either.
        mech.update();
        mech.logControls(gamepad1, null);
        report(off);
    }

    /**
     * X toggles the field intake, and the adaptive intake and indexer do the rest - the same path
     * teleop uses, which is the point. The stage advances when the lane holds what it asked for,
     * counted by the colour sensors rather than declared.
     */
    private void load(int pressed) {
        if ((pressed & X) != 0) {
            boolean intaking = mech.getState() == MechState.INTAKE_FIELD;
            mech.setState(intaking ? MechState.IDLE : MechState.INTAKE_FIELD);
            note = intaking ? "Intake off" : "Intaking";
        }
        if (loaded() >= stageCount()) {
            if (mech.getState() == MechState.INTAKE_FIELD) mech.setState(MechState.IDLE);
            ballIndex = 1;
            phase = Phase.SHOOT;
            note = "Loaded. A to shoot ball 1 of " + stageCount();
        }
    }

    private int loaded() { return nectarStage() ? mech.countNectar : mech.countPollen; }

    /**
     * The live shot for the lane being fired now, at the pose the robot is actually in.
     *
     * <p>This is what corrections key on, not {@code target()}. The pose table's range and turret are
     * POLLEN's, and the NECTAR barrel is a different shot from the same spot - at pose 1, 32.5 in
     * against 29.6. Keying off the table would have banked every NECTAR grade into POLLEN's bucket.
     */
    private void solveLane() {
        if (Double.isNaN(liveX)) return;
        ShotPlanner.Shot shot = planner.solve(
                nectarStage() ? ShotPlanner.Ball.NECTAR : ShotPlanner.Ball.POLLEN,
                ShotPlanner.Target.AUDIENCE_SIDE, liveX, liveY, liveYaw);
        laneValid = shot.valid;
        if (!shot.valid) return;
        laneRange = shot.rangeIn;
        laneTurret = shot.turretDeg;
        laneHood = shot.hoodDeg;
        laneRpm = shot.rpm;
    }

    private void shoot(int pressed) {
        if ((pressed & A) == 0) return;
        if (mech.getState() != MechState.IDLE || mech.practiceIndexBusy()) {
            note = "Still loading";
            return;
        }
        if (!laneValid) {
            note = "No valid shot from here - check range and turret travel";
            return;
        }
        mech.startSetupSingle(nectarStage());
        shotRange = laneRange;
        shotTurret = laneTurret + mech.practiceTurretTrimDeg;
        shotHood = laneHood;
        shotRpm = laneRpm + mech.practiceRpmTrim;
        phase = Phase.GRADE;
        note = "Watch the plane, then grade";
    }

    private void grade(int pressed) {
        if ((pressed & UP) != 0) gradeV = gradeV == ShotTuneModel.Vert.HIGH
                ? ShotTuneModel.Vert.NONE : ShotTuneModel.Vert.HIGH;
        if ((pressed & DOWN) != 0) gradeV = gradeV == ShotTuneModel.Vert.LOW
                ? ShotTuneModel.Vert.NONE : ShotTuneModel.Vert.LOW;
        if ((pressed & LEFT) != 0) gradeH = gradeH == ShotTuneModel.Horiz.LEFT
                ? ShotTuneModel.Horiz.NONE : ShotTuneModel.Horiz.LEFT;
        if ((pressed & RIGHT) != 0) gradeH = gradeH == ShotTuneModel.Horiz.RIGHT
                ? ShotTuneModel.Horiz.NONE : ShotTuneModel.Horiz.RIGHT;
        if ((pressed & Y) != 0) gradeScored = true;
        if ((pressed & B) != 0) gradeScored = false;
        if ((pressed & LB) != 0) { clearGrade(); note = "Grade cleared"; }
        if ((pressed & RB) == 0) return;

        // Both speeds come from the same sample MechController takes at the instant of feed, so the
        // band compares like with like. The pre-shot solve is only a fallback for display: it can
        // drift from what was actually commanded, and the band must not be computed against a guess.
        shotHit = mech.lastLaunchRpm();
        double commanded = mech.lastLaunchTargetRpm();
        if (commanded > 0) shotRpm = commanded;
        shotVolts = battery == null ? 0 : battery.getVoltage();
        double range = Double.isNaN(shotRange) ? target().rangeIn : shotRange;

        ShotTuneModel.Band band = ShotTuneModel.band(shotRpm, shotHit, shotVolts);
        double attributable = ShotTuneModel.attributableMm(range, shotRpm, shotHit);
        lastBand = band == ShotTuneModel.Band.CLEAN ? "clean"
                : String.format(Locale.US, "%s (%.0f mm worth)",
                        ShotTuneModel.diagnosis(band), Math.abs(attributable));

        model.grade(range, laneTurret, shotRpm, shotHit, shotVolts, gradeV, gradeH, gradeScored);
        ShotTuneModel.Offset off = model.offsetFor(range, laneTurret);
        mech.logShot(ShotTuneModel.shotLine(target().index, liveX, liveY, liveYaw, range,
                nectarStage() ? "NECTAR" : "POLLEN", ballIndex, shotTurret, shotHood, shotRpm,
                off, gradeV, gradeH, gradeScored, shotVolts, shotHit));

        clearGrade();
        if (ballIndex >= stageCount()) {
            stage = (stage + 1) % STAGE_NECTAR.length;
            phase = Phase.LOAD;
            note = stage == 0 ? "Pose done. START for the next." : "X to load the next stage";
        } else {
            ballIndex++;
            phase = Phase.SHOOT;
            note = "A for ball " + ballIndex;
        }
    }

    private void report(ShotTuneModel.Offset off) {
        ShotTuneModel.Pose p = target();
        telemetry.addData("Pose", "%d of %d  target (%.0f, %.0f) @ %.0f",
                p.index, ShotTuneModel.POSES.length, p.x, p.y, p.headingDeg);
        double dx = liveX - p.x, dy = liveY - p.y;
        double drift = Math.sqrt(dx * dx + dy * dy);
        telemetry.addData("Live", "(%.1f, %.1f) @ %.1f   off by %.1f in, %.1f deg%s",
                liveX, liveY, liveYaw, drift, liveYaw - p.headingDeg,
                drift > 3 ? "  <-- WARNING" : "");
        telemetry.addData("Stage", "%s %d of %d   ball %d of %d   %s   held %d/%d",
                nectarStage() ? "NECTAR" : "POLLEN", stage + 1, STAGE_COUNT.length,
                ballIndex, stageCount(), phase, loaded(), stageCount());
        telemetry.addData("Command", "turret %+.1f  hood %.1f  rpm %.0f",
                shotTurret, shotHood, shotRpm);
        telemetry.addData("This lane", "range %.1f in  turret %+.1f  hood %.1f%s",
                laneRange, laneTurret, laneHood, laneValid ? "" : "   NO VALID SHOT");
        telemetry.addData("Learned", "turret %+.1f deg   rpm %+.0f   step %.0f mm",
                off.turretDeg, off.rpm, model.stepMm(laneRange, laneTurret));
        telemetry.addData("Grade", "%s / %s / %s",
                gradeV, gradeH, gradeScored ? "SCORED" : "missed");
        if (shotHit > 0) {
            telemetry.addData("Last shot", "%.0f / %.0f = %.1f%%  -> %s",
                    shotHit, shotRpm, 100 * shotHit / shotRpm, lastBand);
        }
        telemetry.addData("Battery", "%.2f V", battery == null ? 0 : battery.getVoltage());
        if (!intakeTuned) telemetry.addLine("Adaptive intake tuning NOT applied");
        telemetry.addLine(note);
        telemetry.addLine("X load  A shoot  d-pad grade  Y in  B out  RB confirm  LB clear"
                + "  START next pose  BACK re-shoot");
    }
}
