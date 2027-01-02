package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Iterator;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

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

    private enum Phase { LOAD, SHOOT, SEATING, GRADE }

    private final DriveController driveControl = new DriveController(0);
    /**
     * Bounded pose travel, the same helper CellShotPracticeRed uses for CSV rows: 50% power ceiling,
     * 48 in maximum hop, arrival at 0.5 in and 2 deg, with stall and timeout detection.
     *
     * <p>The design called for manual positioning because the earlier follower-based tool did not
     * work. This is not that: it is a bounded point-to-point move the operator asks for and can stop
     * at any time, not a path follower running the session. Touching a stick cancels it.
     */
    private final CellTargetDrive targetDrive = new CellTargetDrive();
    private final ShotTuneModel model = new ShotTuneModel();

    private ShotPlanner planner;
    private TurretController turret;
    private VisionController vision;
    private MechController mech;
    private VoltageSensor battery;

    private int poseIndex;          // 0-based into ShotTuneModel.POSES
    /**
     * Where the robot actually is, when that is not exactly on a station.
     *
     * <p>Selecting a station declares the start pose, which is right when the robot is parked on the
     * mark and wrong when it is not - and after a battery pull it usually is not. These let the
     * operator say where it really stands before play, in inches and degrees off the station, rather
     * than having to shove the robot onto a tile to match a number.
     */
    private double startTrimX, startTrimY, startTrimHeadingDeg;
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
    /** Balls in the volley just fired, and the speed sample already consumed by an earlier ball. */
    private int volleyBalls = 1;
    private double consumedHit;
    /** Volleys graded at this pose and stage, so repeats are visible while converging. */
    private int attempt;

    /** What each ball of this volley was graded, so a mistake can be stepped back and redone. */
    private final ShotTuneModel.Vert[] pastV = new ShotTuneModel.Vert[8];
    private final ShotTuneModel.Horiz[] pastH = new ShotTuneModel.Horiz[8];
    private final boolean[] pastScored = new boolean[8];
    private final double[][] pastOffset = new double[8][];
    private int graded;
    private long lastTurretLogMs;

    /**
     * The same seating sequence Shot Route runs on Y: belt and flywheel reversed at -25% to back the
     * balls off the wheel and rest them against the indexer.
     *
     * <p>Run automatically before every volley rather than held by the operator. Shot Route leaves it
     * on a button because a person is judging when the stack looks right; here the point is that
     * every volley starts from the <b>same</b> place, because where a ball sits against the wheel when
     * the belt starts is one of the few remaining sources of shot-to-shot scatter - and scatter is
     * exactly what this tool is trying to measure rather than generate.
     */
    static long SEAT_MS = 500;
    private long seatStartMs;

    /**
     * Where the learned offsets live between sessions.
     *
     * <p>Converging on one pose is twenty minutes of work, and before this it died with the OpMode.
     * The run log always held the numbers but nothing read them back, so every stop threw the
     * session away. Saved after each graded ball rather than only on stop, because a calibration
     * session ends by pulling the battery at least as often as it ends by pressing stop.
     */
    private File offsetFile;
    private String loadedNote = "";

    /**
     * A longer belt run than match play uses, so a whole lane actually clears the indexer.
     *
     * <p>Stock is 900 ms for POLLEN and 1700 for NECTAR, sized for one ball. A 3 or 4 ball stage
     * needs the belt held longer or the back of the lane never reaches the wheel. The hard ceiling
     * is {@code SHOOTER_FEED_TIMEOUT_MS}, 2500 ms and private, which aborts the feed outright - so
     * these stay clear of it.
     *
     * <p>Both fields are {@code public static} and survive the OpMode, so init saves the match
     * values and {@link #stop} puts them back. Leaving a calibration belt time in place for the
     * next TeleOp run would be a nasty thing to hand the drive team.
     */
    static long TUNER_FEED_MS = 3600, TUNER_NECTAR_FEED_MS = 4000;
    /** Above both belt times, or the timeout aborts the feed before the lane clears. */
    static long TUNER_FEED_TIMEOUT_MS = 6000;
    private long savedFeedMs, savedNectarFeedMs, savedFeedTimeoutMs;

    /**
     * How far the encoder may sit from the commanded angle and still count as arrived.
     *
     * <p>Stock is 2.0 deg, and that is what has killed the second shot of every session. The turret
     * slips about 2.2 deg during the feed and the offset <b>stands</b> - the encoder read a frozen
     * 22.24 against a commanded 20.06 for the whole 2.5 s of a failed AIM, while the same turret had
     * tracked 0.8 -> 20 perfectly on the shot before. Re-commanding does not close it, because the
     * servo already believes it is in position; the two simply disagree by a fixed amount after
     * recoil. So AIM waits for an arrival that cannot happen, fails by 0.18 of a degree, and nothing
     * fires.
     *
     * <p>2.2 deg at 33 in is about 35 mm of lateral error against a 508 mm CELL mouth, so tolerating
     * it costs very little aim and buys every second shot. <b>It does not fix the slip</b>, which is
     * mechanical - the robot's own note says "check slip and SERVO_MS_PER_TURRET_DEG" - so the slip
     * is logged on every shot to keep the real problem visible rather than quietly absorbed.
     */
    static double TUNER_ARRIVAL_DEG = 10.0;
    private double savedArrivalDeg;

    /**
     * Pose-drive power for station hops. The shared defaults (0.50 ceiling, 0.16 floor) are sized
     * for creeping onto a CSV row and sit under this robot's breakaway friction - it tried to move
     * and could not. Restored on stop so Cell Shot Practice is unaffected.
     */
    static double TUNER_DRIVE_POWER = 1.0, TUNER_DRIVE_BASE = 1.0;
    /**
     * Full power off the line, and a floor that stays there. The robot is heavy enough that nothing
     * below full authority moves it at all - 0.16, then 0.45, then 0.75 each failed in turn - so the
     * proportional taper was only ever dressing up a command it could not act on.
     *
     * <p>The arrival test is unchanged at 0.5 in and 2 deg, so it still stops where it should; it
     * now arrives at speed rather than easing in. Stall detection and the 48 in hop limit are the
     * guards that matter here, and both stay.
     */
    static double TUNER_KICK_POWER = 1.0;
    static long TUNER_KICK_MS = 400;
    private double savedDrivePower, savedDriveBase, savedKickPower;
    private long savedKickMs;
    private String note = "Drive to the pose. X load, A shoot, d-pad grade, RB confirm.";
    private String lastBand = "";

    private int previous;
    private static final int A = 1, B = 2, X = 4, Y = 8, LB = 16, RB = 32,
            UP = 64, DOWN = 128, LEFT = 256, RIGHT = 512, START = 1024, BACK = 2048, RT = 4096, LS = 8192, RS = 16384;

    private static int buttons(Gamepad g) {
        return (g.a ? A : 0) | (g.b ? B : 0) | (g.x ? X : 0) | (g.y ? Y : 0)
                | (g.left_bumper ? LB : 0) | (g.right_bumper ? RB : 0)
                | (g.dpad_up ? UP : 0) | (g.dpad_down ? DOWN : 0)
                | (g.dpad_left ? LEFT : 0) | (g.dpad_right ? RIGHT : 0)
                | (g.start ? START : 0) | (g.back ? BACK : 0)
                | (g.right_trigger > .5 ? RT : 0)    // left trigger is the slow-drive modifier
                | (g.left_stick_button ? LS : 0)
                | (g.right_stick_button ? RS : 0);
    }

    private ShotTuneModel.Pose target() { return ShotTuneModel.POSES[poseIndex]; }

    private boolean nectarStage() { return STAGE_NECTAR[stage]; }

    private int stageCount() { return STAGE_COUNT[stage]; }

    // B is the brake everywhere else in this codebase, but here it is the "missed" grade. The
    // operator has no second pad to brake with, so the stick release plus Pedro hold does that job.
    @Override protected Pose initialPose() {
        ShotTuneModel.Pose p = target();
        return new Pose(p.x + startTrimX, p.y + startTrimY,
                Math.toRadians(p.headingDeg + startTrimHeadingDeg));
    }

    @Override protected double powerLimit() {
        return targetDrive.active() ? CellTargetDrive.MAX_POWER
                : gamepad1.left_trigger > .5 ? .35 : 1;
    }

    @Override protected boolean directPoseDrive() { return targetDrive.active(); }

    /** B is the grade for "missed" while grading, but it must always stop the robot. */
    @Override protected boolean brakeHeld() { return gamepad1.b && targetDrive.active(); }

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
        // Arms the paced feed. NectarFeed holds the belt only while the wheel is at 96% of target and
        // pauses it otherwise, which is the whole reason balls 2 and 3 have been falling short.
        mech.useFixedStationSpinUp();
        // Keep 4-ball loads on the paced single-shot path instead of the match VOLLEY flow.
        mech.pacedSingleShots = true;
        mech.requireHiveSide(ShotPlanner.Target.AUDIENCE_SIDE);
        mech.initPositions(true);
        turret.zeroForPreparedPractice();
        mech.setState(MechState.IDLE);
        Iterator<VoltageSensor> sources = hardwareMap.voltageSensor.iterator();
        if (sources.hasNext()) battery = sources.next();
        savedFeedMs = MechController.FEED_RUN_MS;
        savedNectarFeedMs = MechController.NECTAR_FEED_RUN_MS;
        savedFeedTimeoutMs = MechController.SHOOTER_FEED_TIMEOUT_MS;
        savedArrivalDeg = TurretController.ARRIVED_TOLERANCE_DEG;
        TurretController.ARRIVED_TOLERANCE_DEG = TUNER_ARRIVAL_DEG;
        savedDrivePower = CellTargetDrive.MAX_POWER;
        savedDriveBase = CellTargetDrive.BASE_POWER;
        savedKickPower = CellTargetDrive.KICK_POWER;
        savedKickMs = CellTargetDrive.KICK_MS;
        CellTargetDrive.MAX_POWER = TUNER_DRIVE_POWER;
        CellTargetDrive.BASE_POWER = TUNER_DRIVE_BASE;
        CellTargetDrive.KICK_POWER = TUNER_KICK_POWER;
        CellTargetDrive.KICK_MS = TUNER_KICK_MS;
        MechController.FEED_RUN_MS = TUNER_FEED_MS;
        MechController.NECTAR_FEED_RUN_MS = TUNER_NECTAR_FEED_MS;
        MechController.SHOOTER_FEED_TIMEOUT_MS = TUNER_FEED_TIMEOUT_MS;
        offsetFile = new File(new File(AppUtil.FIRST_FOLDER, "ShotTuner"), "offsets-red.txt");
        loadOffsets();
        mech.startRunLog("ShotTuner");
        mech.logShot("TUNING " + loadedNote + " spots=" + model.tunedCount());
        mech.logShot("FEED pollenMs=" + TUNER_FEED_MS + " nectarMs=" + TUNER_NECTAR_FEED_MS
                + " (match values " + savedFeedMs + "/" + savedNectarFeedMs + ")");
    }

    /**
     * Read with {@code FileInputStream}, not {@code java.nio.file}. The Control Hub runs Android
     * 7.1 (API 25) and {@code Files}/{@code Path} need API 26 - they compile against the SDK and then
     * throw {@code NoClassDefFoundError} on the robot. Nothing else in this codebase touches nio,
     * which is the tell. {@code AdaptiveModelStore} does the same thing the same way.
     */
    private void loadOffsets() {
        try {
            if (!offsetFile.isFile()) { loadedNote = "starting fresh"; return; }
            String text;
            try (FileInputStream stream = new FileInputStream(offsetFile)) {
                long size = stream.getChannel().size();
                if (size < 1 || size > 64 * 1024) throw new IOException("odd offset file size");
                byte[] bytes = new byte[(int) size];
                new DataInputStream(stream).readFully(bytes);
                text = new String(bytes, StandardCharsets.UTF_8);
            }
            // The station comes back too. initialPose() already takes the start pose from whichever
            // station is selected, so remembering the selection is what lets a session resume where
            // the robot physically stands instead of re-localising to station 1 and insisting the
            // robot is at (48, 24) when it is not.
            for (String line : text.split("\n")) {
                try {
                    if (line.startsWith("station ")) {
                        int idx = Integer.parseInt(line.substring(8).trim()) - 1;
                        if (idx >= 0 && idx < ShotTuneModel.POSES.length) poseIndex = idx;
                    } else if (line.startsWith("start ")) {
                        String[] t = line.substring(6).trim().split(" +");
                        if (t.length == 3) {
                            startTrimX = Double.parseDouble(t[0]);
                            startTrimY = Double.parseDouble(t[1]);
                            startTrimHeadingDeg = Double.parseDouble(t[2]);
                        }
                    }
                } catch (NumberFormatException ignored) { }
            }
            int n = model.load(text);
            int tuned = model.tunedCount();
            // "Restored 1 spot" reads like tuning came back even when the file only carried a
            // scored flag and no offsets, which is exactly what the first saved file contained.
            loadedNote = n == 0 ? "saved file had nothing to restore"
                    : tuned == 0 ? "reloaded " + n + " spots, no corrections yet"
                    : "reloaded tuning for " + tuned + " of " + n + " spots";
        } catch (IOException | RuntimeException e) {
            // Never let a bad file stop a session starting: an unreadable save costs this run's
            // head start, a crash in init costs the whole session. Name the cause, though - a bare
            // "could not read" cost an hour working out that the failure was a stale build using
            // java.nio.file rather than anything wrong with the file.
            loadedNote = "could not read saved tuning (" + e.getClass().getSimpleName()
                    + ") - starting fresh";
        } catch (Error e) {
            // NoClassDefFoundError and friends are Errors, not Exceptions, so the catch above never
            // saw the API-25 nio failure that produced exactly this symptom. Catching Error is
            // normally wrong; here the alternative is a dead OpMode at a competition.
            loadedNote = "saved tuning unavailable (" + e.getClass().getSimpleName()
                    + ") - starting fresh";
        }
    }

    private void saveOffsets() {
        try {
            File dir = offsetFile.getParentFile();
            if (!dir.isDirectory() && !dir.mkdirs()) return;
            // "station N" has two fields, so ShotTuneModel.load skips it as unparseable and the
            // offsets round-trip is unaffected.
            String body0 = "station " + target().index + "\n" + model.export();
            byte[] body = body0.getBytes(StandardCharsets.UTF_8);
            try (FileOutputStream out = new FileOutputStream(offsetFile)) {
                out.write(body);
            }
        } catch (IOException | RuntimeException | Error e) {
            note = "Could not save tuning: " + e.getClass().getSimpleName();
        }
    }

    @Override public void stop() {
        if (offsetFile != null) saveOffsets();
        MechController.FEED_RUN_MS = savedFeedMs;
        MechController.NECTAR_FEED_RUN_MS = savedNectarFeedMs;
        MechController.SHOOTER_FEED_TIMEOUT_MS = savedFeedTimeoutMs;
        TurretController.ARRIVED_TOLERANCE_DEG = savedArrivalDeg;
        CellTargetDrive.MAX_POWER = savedDrivePower;
        CellTargetDrive.BASE_POWER = savedDriveBase;
        CellTargetDrive.KICK_POWER = savedKickPower;
        CellTargetDrive.KICK_MS = savedKickMs;
        super.stop();
    }

    /** Belt time for the lane on deck, adjustable on the field so this needs no rebuild. */
    private long beltMs() { return nectarStage() ? TUNER_NECTAR_FEED_MS : TUNER_FEED_MS; }

    private void nudgeBelt(int steps) {
        long next = Math.max(600, Math.min(9000, beltMs() + steps * 200L));
        if (nectarStage()) TUNER_NECTAR_FEED_MS = next; else TUNER_FEED_MS = next;
        MechController.FEED_RUN_MS = TUNER_FEED_MS;
        MechController.NECTAR_FEED_RUN_MS = TUNER_NECTAR_FEED_MS;
        // The timeout must stay clear of the belt time or it aborts mid-feed.
        TUNER_FEED_TIMEOUT_MS = Math.max(TUNER_FEED_TIMEOUT_MS, next + 1500);
        MechController.SHOOTER_FEED_TIMEOUT_MS = TUNER_FEED_TIMEOUT_MS;
        note = "Belt " + next + " ms";
        mech.logShot("BELT " + (nectarStage() ? "nectar" : "pollen") + "Ms=" + next);
    }

    @Override public void init_loop() {
        boolean changed = false;
        int pressed = edges();
        if ((pressed & START) != 0) { nextPose(); clearStartTrim(); changed = true; }
        if ((pressed & BACK) != 0) { previousPose(); clearStartTrim(); changed = true; }
        // Nudge the assumed start pose to wherever the robot really is.
        if ((pressed & UP) != 0)    { startTrimY += 1; changed = true; }
        if ((pressed & DOWN) != 0)  { startTrimY -= 1; changed = true; }
        if ((pressed & RIGHT) != 0) { startTrimX += 1; changed = true; }
        if ((pressed & LEFT) != 0)  { startTrimX -= 1; changed = true; }
        if ((pressed & RB) != 0)    { startTrimHeadingDeg += 5; changed = true; }
        if ((pressed & LB) != 0)    { startTrimHeadingDeg -= 5; changed = true; }
        if ((pressed & Y) != 0)     { clearStartTrim(); changed = true; }
        if (changed) { rememberStation(); resetInitialPose(); }
        super.init_loop();
        turret.update();
        ShotTuneModel.Pose p = target();
        telemetry.addData("Pose", "%d of %d  (%.0f, %.0f) @ %.0f deg",
                p.index, ShotTuneModel.POSES.length, p.x, p.y, p.headingDeg);
        telemetry.addData("POLLEN ref", "range %.1f in  turret %+.1f  hood %.1f  %s",
                p.rangeIn, p.turretDeg, p.hoodDeg, p.inPocket ? "in pocket" : "outside pocket");
        telemetry.addData("Saved tuning", loadedNote);
        ShotTuneModel.Pose t = target();
        telemetry.addData("Start pose", "%.1f, %.1f @ %.0f deg%s",
                t.x + startTrimX, t.y + startTrimY, t.headingDeg + startTrimHeadingDeg,
                startTrimX == 0 && startTrimY == 0 && startTrimHeadingDeg == 0
                        ? "   (on the station)" : "   (nudged)");
        telemetry.addLine("This IS the assumed start position. Tell it where the robot really is:");
        telemetry.addLine("  d-pad = move 1 in    LB/RB = turn 5 deg    Y = back to the station");
        telemetry.addLine("START next pose, BACK previous, then press play.");
    }

    private int edges() {
        int now = buttons(gamepad1);
        int pressed = now & ~previous;
        previous = now;
        return pressed;
    }

    /** Drive to the current target pose. Refuses rather than lurches if something is off. */
    private void driveToPose() {
        if (targetDrive.active()) { targetDrive.cancel("Drive stopped"); note = targetDrive.status(); return; }
        if (mech.getState() != MechState.IDLE) { note = "Finish the intake first"; return; }
        ShotTuneModel.Pose p = target();
        Pose here = currentPose();
        if (here == null) { note = "No position yet - wait for Pinpoint"; return; }
        // Say so rather than appearing to do nothing. A move that completes on the same tick looks
        // exactly like a dead button, which is how the first version of this read on the field.
        double gap = Math.hypot(here.x() - p.x, here.y() - p.y);
        double turn = Math.abs(ShotPlanner.wrap180(Math.toDegrees(here.heading()) - p.headingDeg));
        if (gap <= 0.5 && turn <= 2.0) {
            note = String.format(Locale.US,
                    "Already at pose %d (%.1f in, %.1f deg off) - START for the next one",
                    p.index, gap, turn);
            return;
        }
        if (!targetDrive.start(here, new Pose(p.x, p.y, Math.toRadians(p.headingDeg)),
                System.currentTimeMillis())) {
            note = targetDrive.status();
            return;
        }
        note = targetDrive.status();
        mech.logShot("DRIVE to pose=" + p.index + " x=" + p.x + " y=" + p.y + " hdg=" + p.headingDeg);
    }

    private void nextPose() {
        targetDrive.cancel("Pose changed");
        rememberStation();
        poseIndex = (poseIndex + 1) % ShotTuneModel.POSES.length;
        resetStage();
    }

    private void previousPose() {
        targetDrive.cancel("Pose changed");
        rememberStation();
        poseIndex = (poseIndex + ShotTuneModel.POSES.length - 1) % ShotTuneModel.POSES.length;
        resetStage();
    }

    /**
     * Move to the next load without firing, for a stage already measured or not wanted at this pose.
     * Nothing is logged: a skipped stage leaves no row, rather than a row with no grade.
     */
    private void skipStage() {
        if (mech.getState() != MechState.IDLE) mech.setState(MechState.IDLE);
        stage = (stage + 1) % STAGE_NECTAR.length;
        resetStage();
        note = "Now on " + stageCount() + " " + (nectarStage() ? "NECTAR" : "POLLEN");
    }

    /**
     * Changing pose keeps the current stage, so a single load can be carried across every station.
     * Only the attempt counter and the in-flight grade reset.
     */
    private void clearStartTrim() { startTrimX = startTrimY = startTrimHeadingDeg = 0; }

    /** Save as soon as the station changes, since a session often ends by pulling the battery. */
    private void rememberStation() {
        if (offsetFile != null) saveOffsets();
    }

    private void resetStage() {
        ballIndex = 1;
        attempt = 0;
        phase = Phase.LOAD;
        clearGrade();
    }

    private void undo() {
        if (gradeV != ShotTuneModel.Vert.NONE || gradeH != ShotTuneModel.Horiz.NONE || gradeScored) {
            clearGrade();
            note = "Call cleared - enter it again";
            return;
        }
        if (graded == 0) { note = "Nothing to undo"; return; }
        graded--;
        ballIndex = graded + 1;
        // Put the tuning back exactly as it stood, then re-show the call that was entered, so the
        // operator fixes one field rather than retyping the whole thing.
        model.restore(shotRange, laneTurret, pastOffset[graded]);
        gradeV = pastV[graded];
        gradeH = pastH[graded];
        gradeScored = pastScored[graded];
        saveOffsets();
        mech.logShot("AMEND ball=" + ballIndex + " - previous grade withdrawn");
        note = "Back to ball " + ballIndex + " - change it and press RB";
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
        DrivePowers manual = driveControl.command(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, p.heading());
        if (targetDrive.active()) {
            // Any stick input hands control straight back. An auto-move the operator cannot
            // interrupt is the thing that made the previous tool unusable.
            if (manual.forward() != 0 || manual.strafe() != 0 || manual.turn() != 0) {
                targetDrive.cancel("Drive cancelled - you have the sticks");
                note = targetDrive.status();
            } else {
                return targetDrive.update(p, System.currentTimeMillis());
            }
        }
        if (targetDrive.takeArrival() != null) note = "At the pose";
        return manual;
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (mech == null) return;
        if (!enabled) {
            mech.cancelPractice();
            mech.setCellCalibrationTrial(false);
            previous = 0;
            return;
        }

        int pressed = edges();
        solveLane();
        ShotTuneModel.Offset off = model.offsetFor(laneRange, laneTurret);
        mech.practiceTurretTrimDeg = off.turretDeg;
        mech.practiceRpmTrim = off.rpm;
        mech.practiceHoodTrimDeg = off.hoodDeg;

        if ((pressed & START) != 0) { nextPose(); note = "Pose " + target().index; }
        // START wraps forward through all twelve, which is a long way round to revisit pose 2.
        if ((pressed & LS) != 0) { previousPose(); note = "Back to pose " + target().index; }
        if ((pressed & BACK) != 0) { phase = Phase.SHOOT; clearGrade(); note = "Re-shoot"; }
        if ((pressed & RT) != 0) skipStage();
        // Drive on A in LOAD, or LT+A from anywhere. Binding it to LOAD alone made it unreachable:
        // load() flips to SHOOT on the first loop where the lane already holds the stage count, and
        // after a volley it usually does, so there was never a tick in LOAD to press A in.
        if ((pressed & A) != 0 && (phase == Phase.LOAD || gamepad1.left_trigger > .5)) {
            driveToPose();
        }
        // Empty both lanes, from any phase. The shot sequence subtracts one ball per feed however
        // many the belt actually pushed out, so after a volley the robot believes it still holds
        // balls that are gone and will not intake again. Reaching that only from LOAD was wrong:
        // the operator notices it while grading, which is when they cannot get to it.
        if ((pressed & RS) != 0) {
            mech.countNectar = 0;
            mech.countPollen = 0;
            if (mech.getState() == MechState.INTAKE_FIELD) mech.setState(MechState.IDLE);
            note = "Robot emptied - X to intake again";
            mech.logShot("HELD nectar=0 pollen=0 byHand=true emptied=true");
        }

        // Hold LT and the d-pad jogs the turret instead of the counts, for the calibration check.
        if (phase == Phase.LOAD && gamepad1.left_trigger > .5) {
            if ((pressed & RIGHT) != 0) jogTurret(+5);
            if ((pressed & LEFT) != 0) jogTurret(-5);
            if ((pressed & UP) != 0) jogTurret(0);
            pressed &= ~(RIGHT | LEFT | UP);
        }
        // The d-pad only means "grade" while grading, so counts stay adjustable the rest of the time.
        if (phase != Phase.GRADE && phase != Phase.SEATING) {
            if ((pressed & RIGHT) != 0) setHeld(true, mech.countNectar + 1);
            if ((pressed & LEFT) != 0) setHeld(true, mech.countNectar - 1);
            if ((pressed & Y) != 0) setHeld(false, mech.countPollen + 1);
            if ((pressed & B) != 0) setHeld(false, mech.countPollen - 1);
        }
        switch (phase) {
            case LOAD: load(pressed); break;
            case SHOOT: shoot(pressed); break;
            case SEATING: seating(); break;
            case GRADE: grade(pressed); break;
        }

        mech.setHiveDriveState(true, false);
        // mech.update() services the turret itself. Calling turret.update() again here breaks the
        // arrival latch: the first field run timed out in AIM with the turret already parked 0.016
        // deg from its commanded 19.7. CellShotPracticeRed does not call it in its run loop either.
        mech.update();

        // The turret needs its drift correction serviced every loop while a shot is in flight, or
        // AIM times out reporting "turret never arrived" with the turret already at its commanded
        // angle. Both field runs died here on the SECOND shot of a session: the first shot is a
        // large move from zero and latches on its own, while the second asks for a 0.03 deg nudge
        // that never re-latches without this. CellShotPracticeRed calls it every loop; so do we.
        if (phase != Phase.LOAD) {
            long now = System.currentTimeMillis();
            mech.correctPracticeAim(now);
            // Log the turret unconditionally at 10 Hz while a shot is in flight. Two sessions have
            // now died on "turret never arrived" and both times the sample line showed only the
            // COMMANDED angle, so there is still no evidence about the encoder. Guessing a third
            // time is worse than spending a few hundred log lines on the measurement.
            if (now - lastTurretLogMs >= 100) {
                lastTurretLogMs = now;
                mech.logShot("TURRET cmd=" + turret.getCommandedDeg()
                        + " enc=" + turret.getMeasuredDeg()
                        + " slip=" + turret.getSlipDeg()
                        + " settled=" + turret.isSettled()
                        + " homed=" + turret.isHomed()
                        + " zeroing=" + turret.isZeroing());
            }
        }

        mech.logControls(gamepad1, null);
        report(off);
    }

    /**
     * X toggles the field intake, and the adaptive intake and indexer do the rest - the same path
     * teleop uses, which is the point. The stage advances when the lane holds what it asked for,
     * counted by the colour sensors rather than declared.
     */
    private void load(int pressed) {
        if ((pressed & UP) != 0) nudgeBelt(+1);
        if ((pressed & DOWN) != 0) nudgeBelt(-1);
        if ((pressed & RB) != 0) nudgeHood(+1);
        if ((pressed & LB) != 0) nudgeHood(-1);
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
     * Correct the held count by hand.
     *
     * <p>The sensors and the shot sequence disagree about what a volley is. The belt empties the
     * whole lane, but {@code finishFeed} decrements by exactly one per feed cycle, so after firing
     * three the robot still believes it holds two. Until that is reconciled properly the operator
     * needs to be able to say what is actually in there, or the load gate never opens again.
     */
    /**
     * Hood trim by hand, half a degree at a time. Never moved by a grade - see
     * {@link ShotTuneModel.Offset#hoodDeg} for why automatic hood correction is a bad idea and
     * manual is not. Keyed and saved like the other offsets, so it survives a power cycle.
     */
    private void nudgeHood(int steps) {
        if (!ShotTuneModel.rangeUsable(laneRange)) { note = "No valid shot - cannot trim hood"; return; }
        ShotTuneModel.Offset o = model.offsetFor(laneRange, laneTurret);
        o.hoodDeg = Math.max(-8, Math.min(8, o.hoodDeg + steps * 0.5));
        saveOffsets();
        note = String.format(Locale.US, "Hood %+.1f deg (commanding %.1f)",
                o.hoodDeg, laneHood + o.hoodDeg);
        mech.logShot(String.format(Locale.US, "HOOD trim=%+.1f commanded=%.1f byHand=true",
                o.hoodDeg, laneHood + o.hoodDeg));
    }

    /**
     * Turret arrival tolerance, adjustable on the field because guessing it has failed three times.
     *
     * <p>Every value I have picked has been beaten by the next session: 2.0 stock failed at 2.18,
     * 4.0 failed at 4.22. The slip is not noise around a tracking turret - it is the commanded move
     * itself, made by a turret that does not follow. A gate cannot fix that, it can only decide
     * whether the shot is allowed out badly aimed, so the operator should own the number.
     */
    private void nudgeArrival(int steps) {
        TUNER_ARRIVAL_DEG = Math.max(2, Math.min(30, TUNER_ARRIVAL_DEG + steps * 2));
        TurretController.ARRIVED_TOLERANCE_DEG = TUNER_ARRIVAL_DEG;
        note = String.format(Locale.US, "Turret gate %.0f deg", TUNER_ARRIVAL_DEG);
        mech.logShot(String.format(Locale.US, "GATE turretArrivalDeg=%.0f", TUNER_ARRIVAL_DEG));
    }

    /**
     * Command the turret to a known angle and show the encoder beside it, so the disagreement
     * between the two can be measured instead of guessed at.
     *
     * <p>Three sessions have now died on "turret never arrived", and the logs narrow it to
     * {@code encoder = 0.918 x commanded + 3.8} - a scale error AND a zero offset, not the constant
     * difference a simple mis-zero would give. That leaves two possibilities the logs cannot
     * separate: the turret goes where it is told and the encoder misreports it, or the turret really
     * is short. One needs {@code ENCODER_TICKS_PER_REV} corrected, the other needs the mechanism
     * looked at, and widening the arrival gate is the wrong answer to both.
     *
     * <p>So: jog to an angle, look at where the turret is actually pointing, and compare. Zero is
     * the reference - at jog 0 the barrel should be straight ahead.
     */
    private void jogTurret(int deltaDeg) {
        jogDeg = deltaDeg == 0 ? 0 : Math.max(-60, Math.min(60, jogDeg + deltaDeg));
        turret.setTurretDeg(jogDeg);
        note = "Turret jog " + jogDeg + " deg - look at where it points";
        mech.logShot(String.format(Locale.US, "JOG cmd=%d enc=%.2f", jogDeg, turret.getMeasuredDeg()));
    }

    private int jogDeg;

    private void setHeld(boolean nectar, int value) {
        int next = Math.max(0, Math.min(9, value));
        if (nectar) mech.countNectar = next; else mech.countPollen = next;
        note = "Holding " + mech.countNectar + " nectar, " + mech.countPollen + " pollen";
        mech.logShot("HELD " + (nectar ? "nectar" : "pollen") + "=" + next + " byHand=true");
    }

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
        if ((pressed & A) == 0 || gamepad1.left_trigger > .5) return;
        if (mech.getState() != MechState.IDLE || mech.practiceIndexBusy()) {
            note = "Still loading";
            return;
        }
        if (!laneValid) {
            note = "No valid shot from here - check range and turret travel";
            return;
        }
        // Enables the calibration aim path, the same flag CellShotPracticeRed sets before each
        // attempt. Without it the tuned-hive encoder gate and the drift correction above do not
        // engage, and the turret arrival never latches on a small move.
        mech.setCellCalibrationTrial(true);
        // The pollen-only indexer and speed regulation CellShotPracticeRed sets before each attempt.
        // Without it the adaptive pollen path is not selected, so a pollen stage runs on the generic
        // sequence rather than the tuned pollen one.
        mech.setPracticePollenOnly(!nectarStage());
        // Seat first, then fire. startPreloadedShot refuses while a preload reverse is live, so the
        // two cannot overlap.
        mech.setPreloadReverse(nectarStage() ? ShotPlanner.Ball.NECTAR : ShotPlanner.Ball.POLLEN);
        seatStartMs = System.currentTimeMillis();
        phase = Phase.SEATING;
        note = "Seating the load";
    }

    /** Hold the reverse for SEAT_MS, release it, then start the shot. */
    private void seating() {
        if (System.currentTimeMillis() - seatStartMs < SEAT_MS) return;
        mech.setPreloadReverse(null);
        // startPreloadedShot, not startSetupSingle: it is the path that sets manualPreload, which
        // together with useFixedStationSpinUp turns on the paced feed. Without both, the belt runs
        // straight through and ball 2 leaves about 330 rpm short of target.
        if (!mech.startPreloadedShot(nectarStage() ? ShotPlanner.Ball.NECTAR : ShotPlanner.Ball.POLLEN,
                stageCount())) {
            note = mech.getState() != MechState.IDLE ? "Still busy - wait for the intake to finish"
                    : "Shot refused for " + stageCount() + " "
                      + (nectarStage() ? "nectar" : "pollen") + " - check pose and turret travel";
            phase = Phase.SHOOT;
            return;
        }
        // The feed empties the whole lane in one cycle - a 3-ball stage leaves as one volley, not
        // three presses of A. Grading therefore walks all of them on RB alone.
        volleyBalls = Math.max(1, stageCount());
        ballIndex = 1;
        graded = 0;
        consumedHit = -1;
        shotRange = laneRange;
        shotTurret = laneTurret + mech.practiceTurretTrimDeg;
        shotHood = laneHood + mech.practiceHoodTrimDeg;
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
        // One button, one idea: LB takes back. If a call is half-entered it clears that; otherwise
        // it steps back to the previous ball and restores the tuning to what it was before that
        // grade, so a mistyped call can be corrected rather than lived with.
        if ((pressed & LB) != 0) { undo(); return; }
        if ((pressed & RB) == 0) return;

        // Both speeds come from the same sample MechController takes at the instant of feed, so the
        // band compares like with like. The pre-shot solve is only a fallback for display: it can
        // drift from what was actually commanded, and the band must not be computed against a guess.
        //
        // Only the first ball of a volley gets one. The feed records a single LAUNCH_SPEED for the
        // whole cycle, so for later balls the speed is genuinely unknown - not zero, not the same.
        // Their grade is still real evidence and is still logged, but it must not move an offset:
        // a ball that flew low for an unmeasured reason cannot be told apart from one the pack
        // dragged down, and guessing here is exactly the mistake this tool exists to avoid.
        double sample = mech.lastLaunchRpm();
        boolean freshSample = sample > 0 && sample != consumedHit;
        shotHit = freshSample ? sample : 0;
        if (freshSample) {
            consumedHit = sample;
            double commanded = mech.lastLaunchTargetRpm();
            if (commanded > 0) shotRpm = commanded;
        }
        shotVolts = battery == null ? 0 : battery.getVoltage();
        double range = Double.isNaN(shotRange) ? target().rangeIn : shotRange;

        ShotTuneModel.Band band = ShotTuneModel.band(shotRpm, shotHit, shotVolts);
        double attributable = ShotTuneModel.attributableMm(range, shotRpm, shotHit);
        lastBand = band == ShotTuneModel.Band.CLEAN ? "clean"
                : String.format(Locale.US, "%s (%.0f mm worth)",
                        ShotTuneModel.diagnosis(band), Math.abs(attributable));

        int slot = Math.min(pastOffset.length - 1, ballIndex - 1);
        pastOffset[slot] = model.snapshot(range, laneTurret);
        pastV[slot] = gradeV;
        pastH[slot] = gradeH;
        pastScored[slot] = gradeScored;
        graded = ballIndex;

        if (freshSample) {
            model.grade(range, laneTurret, shotRpm, shotHit, shotVolts, gradeV, gradeH, gradeScored);
        } else {
            lastBand = "no speed sample for this ball - logged, not corrected";
        }
        ShotTuneModel.Offset off = model.offsetFor(range, laneTurret);
        mech.logShot("SLIP ball=" + ballIndex + " deg=" + turret.getSlipDeg()
                + " tol=" + TurretController.ARRIVED_TOLERANCE_DEG);
        mech.logShot(ShotTuneModel.shotLine(target().index, liveX, liveY, liveYaw, range,
                nectarStage() ? "NECTAR" : "POLLEN", ballIndex, shotTurret, shotHood, shotRpm,
                off, gradeV, gradeH, gradeScored, shotVolts, shotHit));

        saveOffsets();
        clearGrade();
        if (ballIndex >= volleyBalls) {
            // Stay on this stage. Converging on one load at one pose is the whole job, and the
            // halved step only pays off across repeats - a tool that marched to the next stage
            // after a single volley could never find the window edge. RT moves on when ready.
            attempt++;
            phase = Phase.LOAD;
            note = "Attempt " + attempt + " graded. X to reload, RT for the next stage.";
        } else {
            // Stay in GRADE: the remaining balls of this volley have already flown.
            ballIndex++;
            note = "Grade ball " + ballIndex + " of " + volleyBalls;
        }
    }

    /**
     * Written for someone holding a controller at the field, not reading a report. Every line is a
     * plain sentence or a number with a word in front of it; no abbreviations the operator has to
     * remember and no jargon from the model.
     */
    private void report(ShotTuneModel.Offset off) {
        ShotTuneModel.Pose p = target();
        for (String line : prompt()) telemetry.addLine(line);
        telemetry.addLine();

        // Both lanes, always - the stage only ever cares about one of them, but the operator needs
        // to know what is actually in the robot before deciding what to do next.
        telemetry.addData("Robot holds", "%d nectar   %d pollen   (%s)",
                mech.countNectar, mech.countPollen, mech.intakeStatus().toLowerCase(Locale.US));
        // The counter and the sensors disagree after a volley: finishFeed subtracts one per feed
        // cycle however many balls the belt actually pushed out. So show what the beds can see too,
        // and say plainly when the two do not agree rather than trusting the count.
        telemetry.addData("Beds see", "nectar %s   pollen %s%s",
                seen(mech.bedNectarMmL(), mech.bedNectarMmR()),
                seen(mech.bedPollenMmL(), mech.bedPollenMmR()),
                countLooksWrong() ? "   <- COUNT LOOKS WRONG, fix with Y/B" : "");

        telemetry.addLine();
        telemetry.addData("Where", "pose %d of %d  -  %s",
                p.index, ShotTuneModel.POSES.length, onPose(p));
        telemetry.addData("Doing", "%d %s  -  try %d",
                stageCount(), nectarStage() ? "nectar" : "pollen", attempt + 1);
        if (phase != Phase.LOAD) {
            telemetry.addData("Ball", "%d of %d  -  you said %s",
                    ballIndex, volleyBalls, saidSoFar());
        }

        telemetry.addLine();
        telemetry.addData("Aiming", laneValid
                ? String.format(Locale.US, "%.0f inches away, turret %.0f, hood %.0f, %.0f rpm",
                        laneRange, laneTurret + off.turretDeg, laneHood + off.hoodDeg,
                        laneRpm + off.rpm)
                : "CANNOT SHOOT FROM HERE - drive back toward the pose");
        if (off.turretDeg != 0 || off.rpm != 0 || off.hoodDeg != 0) {
            telemetry.addData("Tuned by", "%+.0f rpm, turret %+.1f, hood %+.1f",
                    off.rpm, off.turretDeg, off.hoodDeg);
        }
        if (!lastBand.isEmpty()) telemetry.addData("Last ball", lastBand);
        String feedNote = mech.getShotNote();
        if (feedNote != null && !feedNote.isEmpty()) telemetry.addData("Feed", feedNote);

        telemetry.addLine();
        telemetry.addData("Battery", "%.1f volts%s", battery == null ? 0 : battery.getVoltage(),
                intakeTuned ? "" : "  -  INTAKE TUNING MISSING");
        if (phase == Phase.LOAD && gamepad1.left_trigger > .5) {
            telemetry.addData("TURRET JOG", "commanded %d deg   encoder reads %.2f deg",
                    jogDeg, turret.getMeasuredDeg());
            telemetry.addLine("  d-pad L/R jogs 5 deg, UP returns to zero");
            telemetry.addLine("  at 0 the barrel should point straight ahead - does it?");
        }
        double slip = turret.getSlipDeg();
        if (!Double.isNaN(slip) && Math.abs(slip) > 0.5) {
            // 16 mm of lateral error per degree at 33 in, against a 508 mm mouth - worth seeing on
            // every shot now that the gate is wide enough to let a badly aimed one out.
            telemetry.addData("Turret OFF", "%.1f deg = about %.0f mm sideways   (gate %.0f)",
                    slip, Math.abs(slip) * 16, TUNER_ARRIVAL_DEG);
        }
    }

    /** What a pair of bed sensors can actually see, in words rather than millimetres. */
    private static String seen(double leftMm, double rightMm) {
        boolean l = occupied(leftMm), r = occupied(rightMm);
        if (l && r) return "both sides";
        if (l || r) return "one side";
        return "empty";
    }

    private static boolean occupied(double mm) {
        return mm > 0 && mm <= VisionController.DISTANCE_BED_MM;
    }

    /** The count claims a ball the beds cannot find, or vice versa. */
    private boolean countLooksWrong() {
        boolean anyNectar = occupied(mech.bedNectarMmL()) || occupied(mech.bedNectarMmR());
        boolean anyPollen = occupied(mech.bedPollenMmL()) || occupied(mech.bedPollenMmR());
        return (mech.countNectar > 0) != anyNectar || (mech.countPollen > 0) != anyPollen;
    }

    /** Plain yes or no, with the distance only when it matters. */
    private String onPose(ShotTuneModel.Pose p) {
        double drift = Math.hypot(liveX - p.x, liveY - p.y);
        if (Double.isNaN(drift)) return "waiting for position";
        return drift <= 3 ? "in position"
                : String.format(Locale.US, "%.0f inches off", drift);
    }

    private String saidSoFar() {
        if (gradeV == ShotTuneModel.Vert.NONE && gradeH == ShotTuneModel.Horiz.NONE) {
            return gradeScored ? "went in" : "nothing yet";
        }
        StringBuilder b = new StringBuilder();
        if (gradeV == ShotTuneModel.Vert.HIGH) b.append("too high ");
        if (gradeV == ShotTuneModel.Vert.LOW) b.append("too low ");
        if (gradeH == ShotTuneModel.Horiz.LEFT) b.append("too left ");
        if (gradeH == ShotTuneModel.Horiz.RIGHT) b.append("too right ");
        b.append(gradeScored ? "and went in" : "and missed");
        return b.toString();
    }

    /** The next thing to do, spelled out. Two lines at most. */
    private String[] prompt() {
        switch (phase) {
            case LOAD:
                return new String[] {
                    "PRESS X TO INTAKE  -  need " + stageCount() + " "
                            + (nectarStage() ? "nectar" : "pollen"),
                    "d-pad L/R = nectar " + mech.countNectar + "   B/Y = pollen "
                            + mech.countPollen,
                    String.format(Locale.US,
                            "A = drive   RT = lane   LB/RB = hood %+.1f   LT+d-pad = turret jog",
                            model.offsetFor(laneRange, laneTurret).hoodDeg),
                    "R-STICK-CLICK = empty robot"
                };
            case SEATING:
                return new String[] { "SEATING THE LOAD - wait", "belt reversed to rest the balls off the wheel" };
            case SHOOT:
                return new String[] {
                    "PRESS A TO SHOOT  -  all " + stageCount() + " go at once",
                    "LT+A drives to the pose instead   |   then grade one at a time",
                    "d-pad L/R = nectar " + mech.countNectar + "   B/Y = pollen "
                            + mech.countPollen + "   R-STICK-CLICK = empty"
                };
            default:
                return new String[] {
                    "GRADE BALL " + ballIndex + " OF " + volleyBalls,
                    "d-pad = too high/low/left/right   Y = went in   B = missed",
                    "RB = save and next     LB = go back and fix",
                    "R-STICK-CLICK = empty robot so you can intake again"
                };
        }
    }
}
