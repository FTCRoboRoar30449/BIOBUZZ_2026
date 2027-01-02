package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class MechController {
    public enum OperationStatus {
        NOT_STARTED, RUNNING, COMPLETED, ROBOT_FULL, FLOWER_EMPTY,
        VISION_UNAVAILABLE, TARGET_UNKNOWN, NOT_CONFIGURED, NO_SHOT,
        TURRET_NOT_HOMED, CANCELLED, TIMED_OUT, FAILED
    }
    private enum ConveyorType { NONE, POLLEN, NECTAR }
    private enum ShotPhase { IDLE, AIM, SPIN_UP, FEEDING, RECOVER }
    private enum BallToShoot { NONE, POLLEN, NECTAR, BOTH }

    private final RobotHardware robot;
    private final Telemetry telemetry;
    private final VisionController vision;
    private final ShotPlanner shooter;
    private final TurretController turret;

    private MechState currentState = MechState.START;
    private MechState previousState = MechState.START;
    private ShotPhase shotPhase = ShotPhase.IDLE;
    private BallToShoot activeShotBall = BallToShoot.NONE;
    private long shotPhaseStartMs = 0;
    private int feedTargetPosition = 0;
    private long conveyorStartMs = 0;
    private int shotsCompleted = 0;
    private OperationStatus operationStatus = OperationStatus.NOT_STARTED;

    // ---- robot pose, pushed in by the OpMode ------------------------------
    private double poseX = 72.0, poseY = 72.0, poseHeadingDeg = 0.0;
    private boolean poseValid = false;

    // ---- conveyor / storage ----------------------------------------------
    // One belt drives both tunnels at once, but each has its own pitch
    // because the balls differ. ONE ball in or out is a single pitch.
    public static int TICKS_PER_POLLEN_STORAGE = 250;
    public static int TICKS_PER_NECTAR_STORAGE = 300;
    public static int TICKS_INDEX_POLLEN = 250;
    public static int TICKS_INDEX_NECTAR = 300;
    // Both tunnels advance together, so the slower pitch governs.
    public static int TICKS_INDEX_BOTH = 300;
    public static int TICKS_TO_SHOOT_POLLEN = 250;
    public static int TICKS_TO_SHOOT_NECTAR = 300;
    public static int TICKS_TO_SHOOT_BOTH = 300;

    public static boolean FEED_BY_TICKS = false;
    public static long FEED_RUN_MS = 900;
    public static long NECTAR_FEED_RUN_MS = 1700;

    public static boolean INDEX_BY_TICKS = true;
    public static long INDEX_RUN_MS = 500;
    public static long INDEX_TIMEOUT_MS = 1500;
    public static final int MAX_CONVEYOR_ROTATION = 300;
    public static double BED_POLLEN_ENGAGED    = 0.7800;
    public static double BED_POLLEN_DISENGAGED = 0.5400;
    public static double BED_NECTAR_ENGAGED    = 0.2900;
    public static double BED_NECTAR_DISENGAGED = 0.4830;

    public static double CONVEYOR_POWER = 1, NECTAR_CONVEYOR_POWER = 1;
    private final IntakeController intake = new IntakeController();
    private boolean adaptiveIntake;
    private int previousIndexTolerance = -1;
    private com.qualcomm.robotcore.hardware.PIDFCoefficients previousIndexGains;
    private void restoreIndexTolerance() {
        if (previousIndexTolerance < 0) return;
        DcMotorEx belt = (DcMotorEx) robot.conveyorMot;
        belt.setTargetPositionTolerance(previousIndexTolerance);
        if (previousIndexGains != null) {
            belt.setPIDFCoefficients(DcMotor.RunMode.RUN_TO_POSITION,previousIndexGains);
            previousIndexGains = null;
        }
        previousIndexTolerance = -1;
    }
    private AdaptivePollenDip adaptivePollenDip;
    private AdaptivePollenSpeed adaptivePollenSpeed;
    private AdaptivePollenSpeed adaptiveNectarSpeed;
    private long adaptiveDualStart=-1;
    private boolean adaptiveNectarReleased;
    private long adaptiveDualDelayMs=AdaptivePollenSpeed.DUAL_START_MS;
    void setAdaptiveStartVoltage(double volts) {adaptiveDualDelayMs=AdaptivePollenSpeed.dualStartDelay(volts);}
    private boolean combinedGains;
    void setCombinedGains(boolean active) { combinedGains=active; }
    private boolean practiceBenchGains;
    private boolean practicePollenOnly;
    private boolean cellCalibrationTrial;
    void setCellCalibrationTrial(boolean active) { cellCalibrationTrial=active; }
    void setPracticePollenOnly(boolean active) { practicePollenOnly = active; }
    void setPracticeBenchGains(boolean active) { practiceBenchGains=active; }
    void enablePracticePollenControl() {
        adaptivePollenDip=new AdaptivePollenDip();
        adaptivePollenSpeed=new AdaptivePollenSpeed();
        adaptiveNectarSpeed=new AdaptivePollenSpeed();
    }
    double practicePollenCommand() { return adaptivePollenSpeed.commandRpm(); }
    double practiceNectarCommand() { return adaptiveNectarSpeed.commandRpm(); }
    String practiceDipEvent() { return adaptivePollenDip.event; }
    String practiceDipDiagnostic() { return adaptivePollenDip.diagnostic; }
    String practiceNectarDipDiagnostic="";
    int confirmPracticeLaneEmpty() {
        if(adaptivePollenDip==null || currentState!=MechState.SHOOTING_HIVE
                || !practiceFeedStarted || flowing || isShotLoading() || hiveMoving()
                || dipArmP==dipArmN) return 0;
        if(dipArmP && countPollen>0) { countPollen=0; return 1; }
        if(dipArmN && countNectar>0) { countNectar=0; return 2; }
        return 0;
    }
    private String intakeSample;
    private long intakeDecisionMs;
    long intakeDecisionMs() { return intakeDecisionMs; }
    private long nextIdleBedSample;
    void enableAdaptiveIntake() {
        adaptiveIntake=true;
        intake.enablePractice();
    }

    /**
     * Turns on the intake and indexer behaviour that Adaptive Shot Practice RED was tuned with, for
     * use in competition teleop.
     *
     * <p>This is the same pair of calls that OpMode makes at init, and it brings three things:
     * storage travel of 200 ticks for Pollen and 175 for Nectar rather than the shared 250, a 500 ms
     * Nectar reverse rather than 400, and closed-loop position indexing with bed verification in
     * place of the open-loop run. It also installs the adaptive dip and per-lane speed trackers, so
     * a ball leaving is detected from the flywheel's speed drop.
     *
     * <p>Must be called before anything is stored: {@code IntakeController.enablePractice} rejects
     * the change unless the intake is idle.
     */
    public void useAdaptivePracticeTuning() {
        enableAdaptiveIntake();
        enablePracticePollenControl();
    }
    public int practicePollenTicks() { return intake.practicePollenTicks(); }
    public int practiceNectarTicks() { return intake.practiceNectarTicks(); }
    public long practiceNectarReverseMs() { return intake.practiceNectarReverseMs(); }
    void togglePracticePollenTicks() { intake.togglePracticePollenTicks(); }
    String intakeSample() { return intakeSample; }
    String practiceIntakeColorFrame() { return vision.intakeColorFrame(); }
    boolean intakeFault() { return intakeSample!=null && intake.practiceFault; }
    boolean stationaryForCheckpoint() { return speedInPerSec<.5 && turnDegPerSec<2; }
    private MechState queuedState;
    private boolean receiving;
    private String lastIntakeEvent = "No ball detected";
    public boolean canSeek() {
        return currentState == MechState.INTAKE_FIELD && deployDone && totalBalls() < 4
                && !intake.busy() && !intake.waiting() && !intake.active()
                && !bedDropActive && activeConveyor == ConveyorType.NONE && queuedState == null;
    }

    public boolean waitingForColor() { return intake.waiting(); }
    private boolean seekHeld;
    public void setSeekHeld(boolean held) { seekHeld = held; }
    public boolean seekEntranceReady() {
        return receiving && intake.leftArmed() && intake.rightArmed()
                && IntakeController.valid(vision.rawIntakeL()) && IntakeController.valid(vision.rawIntakeR());
    }
    public void logSeek(String message) { benchLog.event("SEEK " + message); }
    /** One graded shot from {@link ShotTunerRed}. Extract a session with {@code grep '^SHOT '}. */
    public void logShot(String message) { benchLog.event("SHOT " + message); }

    /**
     * Per-shot trims {@link ShotTunerRed} adds on top of the solver's answer. Zero everywhere else.
     * Hood has none on purpose - see {@link ShotTuneModel} for why a grade never moves it.
     */
    public double practiceTurretTrimDeg, practiceRpmTrim, practiceHoodTrimDeg;

    /**
     * Force the paced single-shot path even for a 4-ball load. Off in match play, where a volley
     * should flow; on for ShotTunerRed, which needs every ball gated on wheel speed.
     */
    public boolean pacedSingleShots;
    private final IntakeController.ShotLoad shotLoad = new IntakeController.ShotLoad();
    public boolean isShotLoading() { return shotLoad.running(); }
    public boolean storageBusy() { return intake.busy(); }
    public boolean shotPending() { return queuedState != null && isShootingState(queuedState); }

    // ---- START deployment --------------------------------------------------
    public static long DEPLOY_MS = 1500;
    public static double DEPLOY_POWER = 0.60;
    public static long DEPLOY_SCOOP_DELAY_MS = 250;

    private long deployStartMs = 0;
    private boolean deployDone = false;

    // ---- flower approach ---------------------------------------------------
    public static double FLOWER_DEPLOY_IN  = 19.5;
    public static double FLOWER_INTAKE_IN  = 16.5;
    public static double FLOWER_RETRACT_IN = 20.0;

    public double flowerRangeIn() {
        if (!poseValid) return Double.NaN;
        double[] f = shooter.flowerTargetForPosition(poseX, poseY);
        if (f == null) return Double.NaN;
        return Math.hypot(f[0] - poseX, f[1] - poseY);
    }

    // ---- shooting timing / tolerances -------------------------------------
    private static final long SHOOTER_SPINUP_TIMEOUT_MS = 6000;
    /**
     * Hard stop on the FEEDING phase. Match play never needs more than this, but a calibration lane
     * hand-loaded with four balls does - it caps how long the belt may run, so ShotTunerRed raises it
     * and puts it back. Not final for that reason.
     */
    public static long SHOOTER_FEED_TIMEOUT_MS = 2500;
    public static long SHOOTER_RECOVER_MS = 1750;

    /**
     * How long the flywheel must stay at or above {@link #SHOOTER_READY_TOLERANCE} of target before
     * a ball is fed, in normal play. Guards against feeding while the wheel is still accelerating
     * through the threshold, which launches short. Calibration setup mode has its own, longer dwell
     * ({@code firstFeedReadyMs}).
     */
    public static long SHOOTER_SETTLE_MS = 120;

    /**
     * Ceiling on {@link ShotPhase#RECOVER}. Recovery normally ends when the flywheel is back at
     * speed; this stops a wheel that never recovers from stalling the volley, and logs that the
     * next shot is likely to fall short.
     */
    public static long SHOOTER_RECOVER_MAX_MS = 3000;
    private static final long FEED_MIN_MS = 150;
    private static final long TURRET_SETTLE_TIMEOUT_MS = 2500;
    public static double SHOOTER_READY_TOLERANCE = 0.95;
    public static boolean REQUIRE_HOMED = true;
    public static boolean HIVE_CONTINUOUS = true;
    public static double FLOWER_REST = 0.455, FLOWER_SCOOP = 0.355;
    // Both pickup endpoints are below the fully raised rest position.
    public static double FLOWER_SHAKE_END = 0.360;
    public static boolean SCOOP_DITHER = true;
    public static long SCOOP_DITHER_MS = 250;

    // Gates pollen out of the nectar tunnel. Held at GATE all game, dropped
    // to REST only while a nectar that was accepted goes through.
    public static double pollenGatePosition = 0.3100;
    public static double pollenRestPosition = 0.5267;
    public static long pollenGateTimer = 1000;

    // Solved for the 21.5 in rim at FLOWER_COLLECT_IN, 70 deg arrival.
    public static double FLOWER_HOOD_DEG = 75.3;
    public static double FLOWER_POLLEN_RPM = 1620.0;
    public static double FLOWER_NECTAR_RPM = 1618.0;

    // turretDegToPoint aims from the robot centre; the barrels sit
    // +-AXIS_LAT off it, which is ~20 deg each way at flower range.
    // Right Pollen aims left toward center. Left Nectar aims right (clockwise).
    public static double FLOWER_AIM_TRIM_POLLEN = -19.7;
    public static double FLOWER_AIM_TRIM_NECTAR = +19.6;

    public static double flowerAimTrim(boolean nectar) {
        return nectar ? FLOWER_AIM_TRIM_NECTAR : FLOWER_AIM_TRIM_POLLEN;
    }

    // ---- inventory ---------------------------------------------------------
    public int countNectar = 0, countPollen = 0;

    public int cellNectarIn = 0, cellPollenIn = 0;
    public static int CELL_NECTAR_VALUE = 4;
    public static int CELL_POLLEN_VALUE = 3;
    public static int CELL_TIP_THRESHOLD = 24;
    private ShotPlanner.Target lastKnownTarget = null;

    private int lastConveyorNectar = -1, lastConveyorPollen = -1;
    private ConveyorType activeConveyor = ConveyorType.NONE;
    private int conveyorTargetPosition = -1;
    private boolean pollenBedSeen, nectarBedSeen;

    // ---- last computed plan, for telemetry --------------------------------
    private ShotPlanner.FirePlan lastPlan = null;
    private String shotNote = "";
    private final HiveGuard hiveGuard = new HiveGuard();
    public static long HIVE_STEADY_MS = 150, HIVE_READY_MS = 80;
    private static final long ARMED_REPEAT_NECTAR_READY_MS = 250;
    private boolean hiveDriveBusy, hivePoseAvailable = true;
    private boolean movingDualTrial;
    private ShotPlanner.Target hiveTarget;
    private ShotPlanner.Target requiredHiveSide;
    public void requireHiveSide(ShotPlanner.Target side) { requiredHiveSide = side; }
    private int volleyId;

    public void setHiveDriveState(boolean available, boolean busy) {
        hivePoseAvailable = available;
        hiveDriveBusy = busy;
    }

    void setMovingDualTrial(boolean enabled) { movingDualTrial=enabled; }

    private boolean hiveMoving() {
        if (movingDualTrial) return !poseValid || !hivePoseAvailable
                || speedInPerSec>12 || turnDegPerSec>30;
        return hiveDriveBusy || !steadyOrDisabled();
    }

    private boolean canReach(ShotPlanner.FirePlan plan) {
        return HiveGuard.reachable(plan, TurretController.TURRET_LIMIT_DEG);
    }

    private String travelNote(ShotPlanner.FirePlan plan) {
        double angle = plan.mode == ShotPlanner.FireMode.SIMULTANEOUS ? plan.sharedTurretDeg
                : plan.pollen.valid && Math.abs(plan.pollen.turretDeg) > TurretController.TURRET_LIMIT_DEG
                ? plan.pollen.turretDeg : plan.nectar.turretDeg;
        return String.format(Locale.US, "Turn chassis: need %.1f deg, limit +/-%.1f",
                angle, TurretController.TURRET_LIMIT_DEG);
    }

    private static String laneAim(ShotPlanner.Shot s) {
        return !s.valid ? "-" : String.format(Locale.US, "%.2fin/%dRPM/%.1fdeg/%.1fdeg",
                s.rangeIn, Math.round(s.rpm), s.hoodDeg, s.turretDeg);
    }

    public String hiveAimStatus() {
        if (lastPlan == null || !lastPlan.valid) return "No current plan";
        return (shooter.usesShotMap(hiveTarget,poseX,poseY,poseHeadingDeg) ? "Tuned " : "Base ") + hiveTarget + " " + lastPlan.mode + " P=" + laneAim(lastPlan.pollen)
                + " N=" + laneAim(lastPlan.nectar)
                + (lastPlan.mode == ShotPlanner.FireMode.SIMULTANEOUS
                ? String.format(Locale.US, " shared=%.1f", lastPlan.sharedTurretDeg) : "");
    }

    private long cycleStartMs = 0;
    private long lastAimMs = 0, lastSpinMs = 0, lastFeedMs = 0, lastCycleMs = 0;

    private long lastLoopMs = 0;
    private double loopMsAvg = 0;
    private double loopMsWorst = 0;

    public MechController(RobotHardware robot, VisionController vision,
                          ShotPlanner shooter, TurretController turret) {
        this.robot = robot;
        this.telemetry = robot.telemetry;
        this.vision = vision;
        this.shooter = shooter;
        this.turret = turret;
    }

    public int allianceTeamNectar() { return shooter.allianceNectarColorId(); }

    public void updatePose(double xIn, double yIn, double headingDeg) {
        long now = System.currentTimeMillis();
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingDeg)) {
            poseValid = false;
            hiveGuard.reset();
            return;
        }
        if (poseValid && lastPoseMs != 0) {
            double dt = (now - lastPoseMs) / 1000.0;
            if (dt > 0.001) {
                double d = Math.hypot(xIn - poseX, yIn - poseY);
                double inst = d / dt;
                speedInPerSec = speedInPerSec * 0.8 + inst * 0.2;
                double dh = Math.abs(ShotPlanner.wrap180(headingDeg - poseHeadingDeg));
                turnDegPerSec = turnDegPerSec * 0.8 + (dh / dt) * 0.2;
            }
        }
        lastPoseMs = now;

        poseX = xIn; poseY = yIn; poseHeadingDeg = headingDeg; poseValid = true;
    }

    private long lastPoseMs = 0;
    // A camera correction changes the coordinate estimate, not robot speed.
    void resetDriveVelocity() {
        lastPoseMs=0;
        speedInPerSec=turnDegPerSec=0;
        hiveGuard.reset();
    }
    private double speedInPerSec = 0, turnDegPerSec = 0;

    public static double FIRE_MAX_SPEED_IN_S = 4.0;
    public static double FIRE_MAX_TURN_DEG_S = 15.0;

    private boolean steadyOrDisabled() {
        return !FIRE_ONLY_WHEN_STEADY || isSteadyEnoughToFire();
    }

    public boolean isSteadyEnoughToFire() {
        return speedInPerSec <= FIRE_MAX_SPEED_IN_S
                && turnDegPerSec <= FIRE_MAX_TURN_DEG_S;
    }

    public double getSpeedInPerSec() { return speedInPerSec; }
    public double getTurnDegPerSec() { return turnDegPerSec; }

    public void update() {
        long nowMs = System.currentTimeMillis();
        if (lastLoopMs != 0) {
            double dt = nowMs - lastLoopMs;
            loopMsAvg = loopMsAvg == 0 ? dt : (loopMsAvg * 0.9 + dt * 0.1);
            if (dt > loopMsWorst) loopMsWorst = dt;
        }
        lastLoopMs = nowMs;

        // Force both hubs to refresh HERE, so the snapshot and nowMs are the
        // same instant. Under AUTO the refresh moment is implicit and drifts
        // between hubs, and rate is a derivative, so that drift is the noise.
        robot.clearBulkCache();
        final long sampleMs = System.currentTimeMillis();

        // One read each, so the dip detector and the at-speed gate agree.
        vPollenTps = robot.pollenShootingMot.getVelocity();
        vNectarTps = robot.nectarShootingMot.getVelocity();
        // Correct the flywheel feedforward for pack voltage before anything reads at-speed. A fixed
        // kF leaves the wheel short of target on a sagging pack, by a margin that moves shot to
        // shot, so every ball of a volley leaves at a different speed.
        shooterVolts = robot.battery.getVoltage();
        robot.serviceShooterVoltageComp(shooterVolts);
        rawPosP = robot.pollenShootingMot.getCurrentPosition();
        rawPosN = robot.nectarShootingMot.getCurrentPosition();
        rawPosMs = sampleMs;
        servicePollenCurrent(sampleMs);

        turret.update();
        vision.updateRaisedTarget();
        if (shooter.calibratedRed()) {
            ShotPlanner.Target side = vision.getRaisedTarget();
            if (side == null) side = shooter.hiveTargetForPosition(poseX, poseY);
            // E3 calibration is robot-relative, even when the heading is
            // outside the Red shot map's spatial interpolation window.
            boolean adaptiveAim = practicePollenOnly && adaptivePollenSpeed != null && shooter.adaptiveVolley()
                    && countPollen > 0 && countNectar == 0;
            // The armed moving trial can begin beyond the narrow stationary
            // Red shot-map heading window. Its inverse turret pulse map is
            // robot-relative; retain that map and measured-angle recovery.
            boolean tuned = currentState == MechState.SHOOTING_HIVE && poseValid
                    && (adaptiveAim || (movingDualTrial && shooter.adaptiveVolley())
                        || (cellCalibrationTrial && shooter.adaptiveVolley())
                        || shooter.usesShotMap(side, poseX, poseY, poseHeadingDeg));
            turret.setTunedHive(tuned, countNectar > 0 && ((!HIVE_CONTINUOUS && !shooter.practice()) || countPollen == 0));
        }
        vision.serviceDashboardStream();
        serviceBallVision();

        receiving = false;
        lastPlan = null;
        hiveTarget = null;
        intakeSample=null;
        if (adaptivePollenDip!=null) {adaptivePollenDip.event="";adaptivePollenDip.diagnostic="";}
        practiceNectarDipDiagnostic="";
        if (isIntakeState(currentState)) serviceIntake();
        else {
            if (!serviceShotLoad()) handleMechState(currentState);
            if (!manualPreload && (flowing || shotOwnsBelt())) assistFeed();
            else stopIntake();
            // Keep the turret, the hood and the flywheels on the solution for wherever the robot
            // is standing, so a driver can roll into the zone and shoot without a separate aim
            // step. servicePreSpin stands down by itself while a shot is running, with no balls,
            // outside the hive zone, or when the turret cannot reach.
            if (PRE_SPIN_ENABLED) servicePreSpin();
        }
        serviceDeploy(nowMs);
        serviceBedDrop(nowMs);
        serviceScoop();
        if (testLog != null) {
            boolean firing = currentState == MechState.SHOOTING_HIVE && lastPlan != null && lastPlan.valid;
            double measured = turret.getMeasuredDeg();
            testLog.sample(firing ? lastPlan : null, poseX, poseY, poseHeadingDeg,
                    shooter.usesShotMap(hiveTarget,poseX,poseY,poseHeadingDeg),
                    flowing || shotPhase == ShotPhase.FEEDING, turret.getCommandedDeg(), measured,
                    RobotHardware.ticksPerSecToRpm(vPollenTps), RobotHardware.ticksPerSecToRpm(vNectarTps));
            traceHive(measured);
        }
        servicePollenGate();
        stopEmptyShooters();

        serviceExitDetect();

        serviceConveyorCompletion();
        if (!applyCalibrationAim()) parkUnusedHoods();
        previewRequested = false;
        if (!storageBusy() && queuedState != null) setState(queuedState);
    }

    private void serviceConveyorCompletion() {
        if (activeConveyor == ConveyorType.NONE) return;
        if (shotOwnsBelt()) return;
        long run = System.currentTimeMillis() - conveyorStartMs;
        if (INDEX_BY_TICKS) {
            // RUN_TO_POSITION never reports done against a jam, which would
            // leave activeConveyor set and the belt blocked for good.
            if (robot.conveyorMot.isBusy() && run < INDEX_TIMEOUT_MS) return;
        } else if (run < INDEX_RUN_MS) {
            return;
        }

        robot.conveyorMot.setPower(0);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        activeConveyor = ConveyorType.NONE;
        conveyorTargetPosition = -1;
        if (!flowing) setBedsUp();
    }

    public static boolean DEPLOY_AFTER_FIRST_PATH = true;
    private boolean deployArmed = false;
    public void armDeploy() { deployArmed = true; }
    public boolean isDeployArmed() { return deployArmed; }

    private void serviceDeploy(long now) {
        if (deployDone) return;
        if (DEPLOY_AFTER_FIRST_PATH && !deployArmed) return;
        if (deployStartMs == 0) deployStartMs = now;

        long since = now - deployStartMs;
        if (since < DEPLOY_MS) {
            setIntakePower(DEPLOY_POWER);
            return;
        }
        stopIntake();
        if (since >= DEPLOY_MS + DEPLOY_SCOOP_DELAY_MS) {
            robot.flowerIntake.setPosition(FLOWER_REST);
            deployDone = true;
        }
    }

    public void initPositions() { initPositions(false); }

    public void initPositions(boolean armAlreadyDeployed) {
        initIntakePositions(armAlreadyDeployed);
        robot.turretRot.setPosition(TurretController.SERVO_AT_ZERO);
        robot.hoodPollen.setPosition(HoodMap.POLLEN_INIT_POS);
        robot.hoodNectar.setPosition(HoodMap.NECTAR_INIT_POS);
    }

    public void initIntakePositions(boolean armAlreadyDeployed) {
        // Other setup pages can move the beds without updating these caches.
        lastConveyorPollen = lastConveyorNectar = -1;
        setBedsUp();
        intake.cancel();
        vision.resetIntakeColorEvidence();
        parkUnusedHoods();
        robot.gatePollen.setPosition(pollenGatePosition);

        deployDone = armAlreadyDeployed;
        if (deployDone) scoopTo(FLOWER_REST);
    }

    public MechState getCurrentState() { return currentState; }

    public void setState(MechState newState) {
        setState(newState, false);
    }

    private void setState(MechState newState, boolean preloadedTrial) {
        if (newState == null) return;
        if (storageBusy()) {
            if (!shotPending() || isShootingState(newState))
                queuedState = newState == currentState ? null : newState;
            if (queuedState != null) stopIntake();
            return;
        }
        queuedState = null;
        if (newState == currentState) return;
        setPreloadReverse(null);
        cancelShotLoad();
        if (standbyActive) {
            // Hand off to hive aim without a zero-speed pulse. Other modes own their own motors.
            if (newState != MechState.SHOOTING_HIVE) stopShooterMotors();
            standbyActive = false;
        }
        if (isIntakeState(currentState) || isIntakeState(newState)) {
            intake.cancel();
            vision.resetIntakeColorEvidence();
            stopShooterMotors();
            if (!bedDropActive && activeConveyor == ConveyorType.NONE) {
                stopFeedConveyor();
                setBedsUp();
            }
        }
        stopIntake();
        onStateExit(currentState, newState);
        setupLane = BallToShoot.NONE;
        setupVolley = pacedNectar = false;
        manualPreload = preloadedTrial;
        setupReadySince = -1;
        shooterHeldSince = -1;
        if (shooter.practice() && newState == MechState.SHOOTING_HIVE) {
            pairWait = -1;
            shooter.resetPracticePair();
        }
        previousState = currentState;
        currentState = newState;
        shotPhase = ShotPhase.IDLE;
        activeShotBall = BallToShoot.NONE;
        shotsCompleted = 0;
        shotNote = "";
        preSpinning = false;
        haltFlow();
        cellTipped = false;
        pollenExits = 0; nectarExits = 0;
        firstNectarReserveLogged = false;
        practiceFeedStarted = false;
        feedProgress.reset();
        pollenExitsAtArm = 0; nectarExitsAtArm = 0;
        pollenDipLow = true; nectarDipLow = true;
        rateP = 0; rateN = 0; histNP = 0; histNN = 0; pendP = false; pendN = false;
        pollenDepth = 0; nectarDepth = 0;
        lastDipMs = 0;
        if (isShootingState(newState) && !isIntakeState(newState)) {
            boolean loaded = newState == MechState.SHOOTING_HIVE ? totalBalls() > 0
                    : newState == MechState.SHOOTING_FLOWER_POLLEN ? countPollen > 0 : countNectar > 0;
            if (loaded && !manualPreload) beginShotLoad();
        }
        if (newState == MechState.IDLE) {
            stopIntake(); stopShooterMotors(); stopFeedConveyor();
            operationStatus = OperationStatus.CANCELLED;
            parkUnusedHoods();
        } else if (newState == MechState.START) {
            operationStatus = OperationStatus.NOT_STARTED;
        } else {
            operationStatus = OperationStatus.RUNNING;
            if (newState == MechState.SHOOTING_HIVE) vision.startHiveAprilTagPipeline();
            if (newState == MechState.INTAKE_FLOWER || newState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                    || newState == MechState.INTAKE_FLOWER_SHOOT_FLOWER) vision.startFlowerCountPipeline();
        }
    }

    // Called once at shot entry, including hand-loaded Robot Setup trials.
    public void beginShotLoad() {
        if (isShotLoading() || storageBusy()) return;
        bedDropActive = false;
        activeConveyor = ConveyorType.NONE;
        conveyorTargetPosition = -1;
        stopIntake();
        stopFeedConveyor();
        stopShooterMotors();
        // Manual setup pages may have moved either bed since the last update.
        lastConveyorPollen = lastConveyorNectar = -1;
        int minReverseTicks = shooter.adaptiveVolley() && totalBalls() > 1
                ? IntakeController.ShotLoad.MULTI_MIN_REVERSE_TICKS : 0;
        // The same leading-Nectar escape occurred in a mixed 2P/2N shot.
        // Retract multi-Nectar loads before either wheel spins, then verify
        // both Nectar bed sensors rather than trusting software inventory.
        if (HiveGuard.checkMultiNectarBed(shooter.adaptiveVolley(),countNectar))
            minReverseTicks = IntakeController.ShotLoad.MULTI_NECTAR_MIN_REVERSE_TICKS;
        shotLoad.start(System.nanoTime() / 1000000L,
                robot.conveyorMot.getCurrentPosition(), minReverseTicks, cellCalibrationTrial);
        if (!isShotLoading()) {
            setBedsUp();
            return;
        }
        conveyorPollen(0);
        conveyorNectar(0);
        robot.conveyorMot.setPower(-IntakeController.BELT_POWER);
        robot.pollenShootingMot.setPower(-IntakeController.SHOOTER_REVERSE);
        robot.nectarShootingMot.setPower(-IntakeController.SHOOTER_REVERSE);
    }

    public boolean serviceShotLoad() {
        if (!isShotLoading()) return false;
        long now = System.nanoTime() / 1000000L;
        int beltTicks = robot.conveyorMot.getCurrentPosition();
        boolean checkNectarBed=HiveGuard.checkMultiNectarBed(shooter.adaptiveVolley(),countNectar);
        boolean cellPollen=cellCalibrationTrial && countPollen>0;
        boolean cellNectar=cellCalibrationTrial && countNectar>0;
        double pollenLeft=Double.NaN,pollenRight=Double.NaN;
        double nectarLeft=Double.NaN,nectarRight=Double.NaN;
        if (cellPollen) {
            pollenLeft=robot.sensorPollenL.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            pollenRight=robot.sensorPollenR.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
        }
        if (checkNectarBed || cellNectar) {
            nectarLeft=robot.sensorNectarL.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            nectarRight=robot.sensorNectarR.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
        }
        boolean pollenSeated=!cellPollen || HiveGuard.cellBedSeated(pollenLeft,pollenRight);
        boolean nectarSeated=!cellNectar || (checkNectarBed
                ? HiveGuard.multiNectarBedSeated(nectarLeft,nectarRight)
                : HiveGuard.cellBedSeated(nectarLeft,nectarRight));
        if (cellPollen || cellNectar) {
            String p=cellPollen?String.format(java.util.Locale.US,"P %.0f/%.0f %s",
                    pollenLeft,pollenRight,pollenSeated?"OK":"WAIT"):"P --";
            String n=cellNectar?String.format(java.util.Locale.US,"N %.0f/%.0f %s",
                    nectarLeft,nectarRight,nectarSeated?"OK":"WAIT"):"N --";
            shotNote="Pre-shot seat " + p + " " + n + " mm";
        }
        boolean seatedEarly=checkNectarBed && shotLoad.seatedEnough(now,beltTicks,
                HiveGuard.multiNectarBedSeated(nectarLeft,nectarRight));
        boolean seatReady=pollenSeated && nectarSeated;
        if ((cellPollen || cellNectar) && !seatReady && !shotLoad.deadlineReached(now))
            return true;
        if ((seatedEarly && seatReady) || shotLoad.elapsed(now, beltTicks)
                || ((cellPollen || cellNectar) && shotLoad.deadlineReached(now))) {
            boolean shortReverse = !seatedEarly && shotLoad.shortReverse(now, beltTicks);
            int reversed = shotLoad.reverseTicks(beltTicks);
            boolean unseated=!seatReady || (checkNectarBed
                    && !HiveGuard.multiNectarBedSeated(nectarLeft,nectarRight));
            String seatStatus=shotNote;
            cancelShotLoad();
            if (shortReverse || unseated) {
                setState(MechState.IDLE);
                operationStatus = OperationStatus.FAILED;
                shotNote = shortReverse
                        ? "Pre-shot retraction short: " + reversed + " ticks; check ball position"
                        : cellPollen || cellNectar
                        ? "Pre-shot bed unseated; " + seatStatus + "; inspect load"
                        : String.format(java.util.Locale.US,
                        "Nectar bed uneven %.0f/%.0f mm; reseat load before shooting",
                        nectarLeft,nectarRight);
            }
        }
        // Finish this loop with both beds engaged and all motors stopped.
        return true;
    }

    public void cancelShotLoad() {
        if (!isShotLoading()) return;
        shotLoad.cancel();
        stopFeedConveyor();
        stopShooterMotors();
        setBedsUp();
    }

    private void onStateExit(MechState oldState, MechState newState) {
        if (oldState == MechState.INTAKE_FLOWER || oldState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || oldState == MechState.INTAKE_FLOWER_SHOOT_FLOWER) {
            stopIntake();
        }
        if (maySpin(oldState) && !maySpin(newState)) {
            stopFeedConveyor();
            stopShooterMotors();
        }
    }

    private static boolean maySpin(MechState s) {
        return s == MechState.SHOOTING_HIVE
                || s == MechState.SHOOTING_FLOWER_NECTAR
                || s == MechState.SHOOTING_FLOWER_POLLEN
                || s == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || s == MechState.INTAKE_FLOWER_SHOOT_FLOWER;
    }

    public void handleMechState(MechState state) {
        long now = System.currentTimeMillis();
        switch (state) {
            case START:
                stopShooterMotors();
                if (!deployDone) operationStatus = OperationStatus.RUNNING;
                else operationStatus = OperationStatus.COMPLETED;
                break;

            case IDLE:
                stopIntake();
                if (preloadReverse != null) {
                    boolean pollen = preloadReverse == ShotPlanner.Ball.POLLEN;
                    conveyorPollen(pollen ? 0 : 1);
                    conveyorNectar(pollen ? 1 : 0);
                    robot.pollenShootingMot.setPower(pollen ? PRELOAD_POWER : 0);
                    robot.nectarShootingMot.setPower(pollen ? 0 : PRELOAD_POWER);
                    robot.conveyorMot.setPower(PRELOAD_POWER);
                    break;
                }
                if (!tryDriveStandby()) stopShooterMotors();
                if (activeConveyor == ConveyorType.NONE) robot.conveyorMot.setPower(0);
                break;

            case SHOOTING_HIVE: {
                if (setupVolley) {
                    serviceContinuousFire(now, true);
                    break;
                }
                if (setupLane != BallToShoot.NONE) {
                    serviceSetupSingle(now);
                    break;
                }
                if (HIVE_CONTINUOUS || shooter.practice()) {
                    serviceContinuousFire(now, true);
                    break;
                }
                if (REQUIRE_HOMED && !turret.isHomed()) {
                    stopShooterMotors(); stopFeedConveyor();
                    operationStatus = OperationStatus.TURRET_NOT_HOMED;
                    shotNote = turret.getHomeMessage();
                    break;
                }
                if (!poseValid) {
                    stopShooterMotors(); operationStatus = OperationStatus.NOT_CONFIGURED;
                    shotNote = "no pose - OpMode must call updatePose()"; break;
                }

                ShotPlanner.Target tgt = vision.getRaisedTarget();
                if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
                targetSeen = tgt != null;
                if (tgt == null) {
                    stopFeedConveyor();
                    shotPhase = ShotPhase.IDLE;
                    operationStatus = OperationStatus.TARGET_UNKNOWN;
                    shotNote = "waiting for a CELL -- flywheels held at speed";
                    break;
                }
                if (checkCellTipped(tgt)) {
                    stopShooterMotors();
                    stopFeedConveyor();
                    shotPhase = ShotPhase.IDLE;
                    break;
                }

                if (totalBalls() <= 0 && shotPhase == ShotPhase.IDLE) {
                    stopShooterMotors(); operationStatus = OperationStatus.COMPLETED; break;
                }

                ShotPlanner.FirePlan plan =
                        shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
                hiveTarget = tgt;
                lastPlan = plan;
                if (!hivePoseAvailable || (plan.valid && (!canReach(plan) || hiveMoving()))) {
                    stopFeedConveyor(); stopShooterMotors();
                    shotPhase = ShotPhase.IDLE;
                    shotNote = !hivePoseAvailable ? "No live pose" :
                            !canReach(plan) ? travelNote(plan) : "Stop drive";
                    break;
                }
                if (!plan.valid) {
                    shotPhase = ShotPhase.IDLE;
                    stopShooterMotors(); stopFeedConveyor();
                    operationStatus = OperationStatus.NO_SHOT;
                    ShotPlanner.Shot ps = shooter.solve(
                            ShotPlanner.Ball.POLLEN, tgt, poseX, poseY, poseHeadingDeg);
                    ShotPlanner.Shot ns = shooter.solve(
                            ShotPlanner.Ball.NECTAR, tgt, poseX, poseY, poseHeadingDeg);
                    double gd = Math.hypot(shooter.goalX(tgt) - poseX,
                                           shooter.goalY(tgt) - poseY);
                    ShotPlanner.FirePlan would =
                            shooter.plan(tgt, poseX, poseY, poseHeadingDeg);
                    shotNote = String.format(
                            "no shot: %s @ %.0f in  [P %s  N %s]  %s",
                            tgt, gd,
                            ps.valid ? "ok" : "FAIL",
                            ns.valid ? "ok" : "FAIL",
                            would.valid
                                ? String.format("turn to %.0f deg", would.yawDeg)
                                : "table is 15-46 in");
                    break;
                }
                operationStatus = OperationStatus.RUNNING;

                if (shotPhase == ShotPhase.IDLE) armFromPlan(plan, now);
                runShotSequence(now);
                break;
            }

            case SHOOTING_FLOWER_NECTAR:
            case SHOOTING_FLOWER_POLLEN: {
                BallToShoot requested = state == MechState.SHOOTING_FLOWER_NECTAR
                        ? BallToShoot.NECTAR : BallToShoot.POLLEN;
                int available = requested == BallToShoot.NECTAR ? countNectar : countPollen;
                if (available <= 0) {
                    stopShooterMotors(); operationStatus = OperationStatus.COMPLETED; break;
                }
                if (REQUIRE_HOMED && !turret.isHomed()) {
                    stopShooterMotors(); operationStatus = OperationStatus.TURRET_NOT_HOMED; break;
                }
                if (!poseValid) {
                    stopShooterMotors(); operationStatus = OperationStatus.NOT_CONFIGURED; break;
                }
                double[] flower = shooter.flowerTargetForPosition(poseX, poseY);
                if (flower == null) {
                    stopShooterMotors(); operationStatus = OperationStatus.NO_SHOT;
                    shotNote = "not in a flower zone"; break;
                }
                operationStatus = OperationStatus.RUNNING;

                if (shotPhase == ShotPhase.IDLE && shotsCompleted == 0) {
                    activeShotBall = requested;
                    double turretDeg = ShotPlanner.turretDegToPoint(
                            poseX, poseY, poseHeadingDeg, flower[0], flower[1])
                            + flowerAimTrim(requested == BallToShoot.NECTAR);
                    double rpm = requested == BallToShoot.NECTAR
                            ? FLOWER_NECTAR_RPM : FLOWER_POLLEN_RPM;
                    aimAndPrepare(requested, turretDeg, FLOWER_HOOD_DEG, rpm);
                    shotPhase = ShotPhase.AIM; shotPhaseStartMs = now; cycleStartMs = now;
                }
                runShotSequence(now);
                if (shotPhase == ShotPhase.IDLE && shotsCompleted > 0) {
                    stopShooterMotors();
                    operationStatus = OperationStatus.COMPLETED;
                }
                break;
            }
        }
    }

    public static final double FEED_ASSIST = 0.60;

    private boolean inFiringPosition() {
        if (!poseValid || totalBalls() <= 0) return false;
        if (REQUIRE_HOMED && !turret.isHomed()) return false;
        ShotPlanner.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
        return tgt != null && shooter.inHiveZone(tgt, poseX, poseY);
    }

    private boolean canFireFromHere() {
        if (!inFiringPosition()) return false;

        if (cellTipped) {
            cellTipped = false;
            shotNote = "";
        }
        return true;
    }

    private void servicePreSpin() {
        if (!PRE_SPIN_ENABLED) { releaseWheels(); return; }
        if (shotPhase != ShotPhase.IDLE) { preSpinHoldUntilMs = 0; return; }
        // Once a shot is armed the shot sequence owns the turret. Two things commanding it is what
        // stalled AIM: every setTurretDeg call clears the prepared-aim state that isSettled()
        // needs, so a tracker re-commanding in the background means the turret never settles.
        if (currentState == MechState.SHOOTING_HIVE) { preSpinHoldUntilMs = 0; return; }
        if (totalBalls() <= 0 || !poseValid) { releaseWheels(); return; }
        if (REQUIRE_HOMED && !turret.isHomed()) { releaseWheels(); return; }

        ShotPlanner.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
        if (tgt == null || !shooter.inHiveZone(tgt, poseX, poseY)) {
            if (!tryDriveStandby()) releaseWheels();
            return;
        }

        ShotPlanner.FirePlan plan = shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
        if (!hivePoseAvailable || !canReach(plan)) { releaseWheels(); return; }

        // Aim and spin only; shotPhase does not advance.
        preSpinHoldUntilMs = 0;
        standbyActive = false;
        preSpinning = true;
        ShotPlanner.Shot s = countNectar > 0 ? plan.nectar : plan.pollen;
        double turretDeg = (plan.mode == ShotPlanner.FireMode.SIMULTANEOUS)
                ? plan.sharedTurretDeg : s.turretDeg;
        // Only re-command on real movement. setTurretDeg calls cancelPreparedAim() every time and
        // clearVolleyAim() on any change at all, so re-issuing the same angle each loop wipes the
        // state isSettled() depends on and the turret can never report settled - which stalls the
        // shot in AIM forever. Pose noise alone is well inside this deadband.
        // Track the turret WHILE THE ROBOT IS MOVING, and let go once it stops.
        //
        // setTurretDeg calls cancelPreparedAim() every time and clearVolleyAim() on any change, so
        // a tracker still issuing commands as the driver settles into a shot wipes the state
        // isSettled() needs and the shot stalls in AIM forever - which is exactly what happened on
        // 31 Dec. Releasing the turret as soon as the robot is stationary gives it a clear run to
        // settle before the shot sequence takes over, and tracking is only useful while moving
        // anyway: a parked robot's solution is not changing.
        boolean moving = speedInPerSec > PRE_SPIN_TRACK_MIN_IN_S
                || turnDegPerSec > PRE_SPIN_TRACK_MIN_DEG_S;
        if (moving && Math.abs(turretDeg - turret.getCommandedDeg()) > PRE_SPIN_TURRET_DEADBAND_DEG) {
            turret.setTurretDeg(turretDeg);
        }
        // The hood has no feedback, so a write per loop is harmless electrically, but a 5-turn
        // servo hunting on noise is visible and audible. Same treatment.
        if (countPollen > 0) {
            double want = HoodMap.pollenPos(plan.pollen.hoodDeg);
            if (Math.abs(want - lastPollenHoodCmd) > PRE_SPIN_HOOD_DEADBAND) {
                robot.hoodPollen.setPosition(want);
                lastPollenHoodCmd = want;
            }
        }
        if (countNectar > 0) {
            double want = HoodMap.nectarPos(plan.nectar.hoodDeg);
            if (Math.abs(want - lastNectarHoodCmd) > PRE_SPIN_HOOD_DEADBAND) {
                robot.hoodNectar.setPosition(want);
                lastNectarHoodCmd = want;
            }
        }
        // Aim continuously, spin only on request. Holding the flywheels at speed the whole time the
        // robot sits in the zone costs battery, heats the motors and is loud for no benefit until a
        // shot is actually wanted; the shot sequence sets its own targets in SPIN_UP. Turning this
        // on trades that cost for a shorter time to the first shot.
        if (PRE_SPIN_WHEELS) {
            if (countPollen > 0) {
                targetPollenTps = RobotHardware.rpmToTicksPerSec(plan.pollen.rpm);
                robot.pollenShootingMot.setVelocity(targetPollenTps);
            }
            if (countNectar > 0) {
                targetNectarTps = RobotHardware.rpmToTicksPerSec(plan.nectar.rpm);
                robot.nectarShootingMot.setVelocity(targetNectarTps);
            }
        } else {
            stopShooterMotors();
        }
    }

    /**
     * Whether pose tracking also holds the flywheels at the solution's speed. Off: the turret and
     * hood follow the robot continuously but the wheels stay stopped until a shot is requested.
     */
    public static boolean PRE_SPIN_WHEELS = false;

    /** Pose tracking re-commands the turret only past this much movement. */
    public static double PRE_SPIN_TURRET_DEADBAND_DEG = 0.5;
    /** Pose tracking only commands the turret while the robot is moving at least this fast. */
    public static double PRE_SPIN_TRACK_MIN_IN_S = 1.0;
    public static double PRE_SPIN_TRACK_MIN_DEG_S = 5.0;
    /** Pose tracking re-commands a hood only past this much servo travel (~0.5 deg of hood). */
    public static double PRE_SPIN_HOOD_DEADBAND = 0.0022;
    private double lastPollenHoodCmd = Double.NaN, lastNectarHoodCmd = Double.NaN;

    public static long PRE_SPIN_RELEASE_MS = 750;
    private long preSpinHoldUntilMs = 0;

    private void releaseWheels() {
        if (standbyActive) { stopShooterMotors(); return; }
        if (targetPollenTps <= 0 && targetNectarTps <= 0) { preSpinHoldUntilMs = 0; return; }
        long now = System.currentTimeMillis();
        if (preSpinHoldUntilMs == 0) { preSpinHoldUntilMs = now + PRE_SPIN_RELEASE_MS; return; }
        if (now < preSpinHoldUntilMs) return;
        preSpinHoldUntilMs = 0;
        stopShooterMotors();
    }

    /**
     * Pose tracking for the turret and hood while driving.
     *
     * <p>servicePreSpin had no callers before 31 Dec; wiring it into update() added a second
     * commander of the turret and stalled the shot in AIM, because setTurretDeg clears the
     * prepared-aim state that isSettled() depends on and the tracker kept issuing commands while
     * the driver lined up. Disabling this restored normal behaviour, which confirmed the cause.
     *
     * <p>It now only tracks while the robot is actually moving ({@link #PRE_SPIN_TRACK_MIN_IN_S},
     * {@link #PRE_SPIN_TRACK_MIN_DEG_S}) and releases the turret the moment it stops, so the turret
     * has a clear run to settle before the shot sequence takes over. Set false to disable again.
     */
    public static boolean PRE_SPIN_ENABLED = true;
    public static boolean DRIVE_STANDBY_ENABLED = true;
    public static double DRIVE_POLLEN_RPM = 2400, DRIVE_NECTAR_RPM = 2400;
    public static long DRIVE_STANDBY_HOLD_MS = 3000;
    private final DriveStandby standby = new DriveStandby();
    private boolean driveWarm, standbyActive;

    // Called only by match TeleOp, never by autonomous or mechanism tests.
    public void updateDriveStandby(boolean driving, boolean cancel) {
        driveWarm = standby.update(System.nanoTime() / 1000000L, driving, cancel,
                DRIVE_STANDBY_HOLD_MS);
    }

    public boolean isDriveStandby() { return standbyActive; }

    private boolean tryDriveStandby() {
        if (!DRIVE_STANDBY_ENABLED || !PRE_SPIN_ENABLED || !driveWarm || !deployDone
                || activeConveyor != ConveyorType.NONE || bedDropActive
                || flowing || shotPhase != ShotPhase.IDLE || cellTipped
                || !turret.isHomed() || currentState != MechState.IDLE) return false;
        double p = DriveStandby.rpm(countPollen, DRIVE_POLLEN_RPM);
        double n = DriveStandby.rpm(countNectar, DRIVE_NECTAR_RPM);
        if (p == 0 && n == 0) return false;
        preSpinHoldUntilMs = 0;
        standbyActive = true;
        targetPollenTps = RobotHardware.rpmToTicksPerSec(p);
        targetNectarTps = RobotHardware.rpmToTicksPerSec(n);
        robot.pollenShootingMot.setVelocity(targetPollenTps);
        robot.nectarShootingMot.setVelocity(targetNectarTps);
        return true;
    }
    private boolean preSpinning = false;

    // ---- ball-exit detection by flywheel RPM dip ---------------------------

    private boolean pollenDipLow = true, nectarDipLow = true;
    private int pollenExits = 0, nectarExits = 0;
    private int pollenExitsAtArm = 0, nectarExitsAtArm = 0;
    private boolean firstNectarReserveLogged = false;
    private boolean practiceFeedStarted = false;

    private double vPollenTps = 0, vNectarTps = 0;
    public double getPollenTps() { return vPollenTps; }
    public double getNectarTps() { return vNectarTps; }

    // Counts TICKS THE WHEEL DID NOT TURN, from encoder position, not from a
    // velocity sample. Position integrates, so a dip cannot fall between two
    // loops however slow the loop is -- which is why the velocity version
    // measured in RobotSetup and saw nothing in teleop.
    // A ball is a STEP down in speed; noise and rpm changes are slopes. The
    // test is the drop from one sample to the next, in ticks/s, from encoder
    // position so it is not quantised like getVelocity.
    // Pollen's wheel is the noisier of the two: idle spread measured 20-80
    // against nectar's flat 40, with a smaller ball dip of 180-200. 150
    // leaves only 30-50 of margin, so watch DEPTH for missed balls.
    // Below the smallest measured ball drop (138 on 10 Dec). The belt gate
    // and the pair test do the rejecting, not this.
    public static double DIP_DROP_POLLEN = 120;
    public static double DIP_DROP_NECTAR = 120;
    public static long DIP_REFRACTORY_MS = 250;
    // How much of the drop must still be there on the next sample. Raise to
    // reject drops that rebound; lower if real balls go uncounted.
    public static double DIP_CONFIRM_FRAC = 0.50;
    // The conveyor starting pulls the bus down and both wheels sag with it.
    public static long DIP_START_IGNORE_MS = 250;
    // The belt halts on every ball and restarts, surging the bus each time.
    // Shorter than the start window: a ball can reach the wheel soon after.
    public static long DIP_RESUME_IGNORE_MS = 120;

    public static double DIP_MAX_DT_S = 0.25;
    // Floor as well as ceiling: see serviceExitDetect.
    public static double DIP_MIN_DT_S = 0.020;

    // Second channel for pollen: the PID fighting the ball shows up in
    // current before it shows up in speed, and current does not care when
    // the encoder was sampled. Confirms a dip, never raises one alone.
    // OFF: measured 10 Dec, a ball moves the flywheel current by 0.00-0.34 A
    // against 0.11-0.41 A of noise. The hub's current sense is too slow to
    // see a few-millisecond event. Left in place behind the knob.
    public static boolean DIP_USE_CURRENT = false;
    public static double DIP_CURRENT_RISE_A = 2.0;
    public static long DIP_CURRENT_WINDOW_MS = 250;
    private double ampsP = 0, ampsBaseP = 0, ampsPeakP = 0;
    private long lastAmpSpikeMs = 0;

    // A ball cannot leave unless the belt carried it out. An electrical
    // transient moves no belt, so this rejects that whole class of false
    // dip using an encoder the flywheel cannot influence. 0 disables.
    public static double DIP_MIN_BELT_FRAC = 0.60;
    private int beltAtCountP = 0, beltAtCountN = 0;
    private int beltShortP = 0, beltShortN = 0;

    private int ticksPerBall(boolean pollen) {
        if (pollen) return TICKS_TO_SHOOT_POLLEN;
        return streamNectar ? TICKS_TO_SHOOT_BOTH : TICKS_TO_SHOOT_NECTAR;
    }

    private boolean beltMovedEnough(boolean pollen) {
        if (DIP_MIN_BELT_FRAC <= 0) return true;
        int per = ticksPerBall(pollen);
        if (per <= 0) return true;
        int since = robot.conveyorMot.getCurrentPosition()
                - (pollen ? beltAtCountP : beltAtCountN);
        if (since >= DIP_MIN_BELT_FRAC * per) return true;
        if (pollen) beltShortP++; else beltShortN++;
        return false;
    }

    private void markBeltCount(boolean pollen) {
        int now = robot.conveyorMot.getCurrentPosition();
        if (pollen) beltAtCountP = now; else beltAtCountN = now;
    }

    private void servicePollenCurrent(long now) {
        if (!DIP_USE_CURRENT) return;
        ampsP = robot.pollenShootingMot.getCurrent(CurrentUnit.AMPS);
        if (ampsBaseP == 0) ampsBaseP = ampsP;
        double over = ampsP - ampsBaseP;
        if (over > ampsPeakP) ampsPeakP = over;
        if (over >= DIP_CURRENT_RISE_A) {
            lastAmpSpikeMs = now;
        } else {
            // Only track the quiet level, or a ball would drag it up with it.
            ampsBaseP = ampsBaseP * 0.97 + ampsP * 0.03;
        }
    }

    private boolean ampsBackThisDip(long now) {
        return !DIP_USE_CURRENT || (now - lastAmpSpikeMs) <= DIP_CURRENT_WINDOW_MS;
    }

    private int posP = 0, posN = 0;
    private double rateP = 0, rateN = 0;
    private final double[] histP = new double[3], histN = new double[3];
    private int histNP = 0, histNN = 0;
    private long lastDipMs = 0;
    private int rawPosP = 0, rawPosN = 0;
    private long rawPosMs = 0;

    private void serviceExitDetect() {
        double dt = (rawPosMs - lastDipMs) / 1000.0;
        // Too short an interval divides a small tick count by a tiny dt and
        // invents a huge rate, and the NEXT sample then reads as a huge drop.
        // Do not advance the anchor: let the interval grow instead.
        if (dt > 0 && dt < DIP_MIN_DT_S) return;
        lastDipMs = rawPosMs;
        int pp = rawPosP, pn = rawPosN;

        // Latched for the whole volley, NOT the instantaneous flowing: a ball
        // pulls the wheel under SHOOTER_READY_TOLERANCE, which drops flowing
        // on the very loop the dip happens.
        boolean live = flowAnchorValid && dt >= DIP_MIN_DT_S && dt <= DIP_MAX_DT_S;
        if (!live) {
            if (adaptivePollenDip!=null) adaptivePollenDip.reset();
            posP = pp; posN = pn;
            pollenDepth = 0; nectarDepth = 0;
            rateP = 0; rateN = 0; histNP = 0; histNN = 0;
            pendP = false; pendN = false;
            return;
        }
        pollenDipLow = detectDip(true,  pp, dt, dipArmP ? targetPollenTps : 0);
        nectarDipLow = detectDip(false, pn, dt, dipArmN ? targetNectarTps : 0);
    }

    private boolean detectDip(boolean pollen, int pos, double dt, double target) {
        int last = pollen ? posP : posN;
        double moved = Math.abs(pos - last);
        if (pollen) posP = pos; else posN = pos;

        if (target <= 0) {
            if (pollen && adaptivePollenDip!=null) adaptivePollenDip.reset();
            if (pollen) { rateP = 0; histNP = 0; pendP = false; pollenDepth = 0; }
            else        { rateN = 0; histNN = 0; pendN = false; nectarDepth = 0; }
            return true;
        }
        // Zero travel over a real interval means the hub returned the same
        // snapshot twice, not a stopped wheel. Treating it as rate 0 was
        // worth a full-scale phantom dip.
        if (moved == 0) {
            if (pollen && adaptivePollenDip!=null) adaptivePollenDip.reset();
            if (pollen) pendP = false; else pendN = false;
            return true;
        }
        double actual = moved / dt;
        if (pollen) rateP = actual; else rateN = actual;
        double[] h = pollen ? histP : histN;
        int n = pollen ? histNP : histNN;
        if (n < 3) {
            h[n] = actual;
            if (pollen) histNP = n + 1; else histNN = n + 1;
            if (pollen && adaptivePollenDip!=null && countPollen>0)
                adaptivePollenDip.prime(rawPosMs,flowing,
                        RobotHardware.ticksPerSecToRpm(vPollenTps),
                        RobotHardware.ticksPerSecToRpm(target));
            return false;
        }
        // Reference is the MEDIAN of the last three, not the single previous
        // sample: one bad sample in the reference used to manufacture a drop.
        double a = h[0], b = h[1], c = h[2];
        double prev = Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
        double drop = prev - actual;
        h[0] = b; h[1] = c; h[2] = actual;

        long now = System.currentTimeMillis();
        long since = now - (pollen ? lastCountP : lastCountN);
        double thr = pollen ? DIP_DROP_POLLEN : DIP_DROP_NECTAR;
        boolean fired = false;
        boolean eligible=since>DIP_REFRACTORY_MS && now-flowStartMs>DIP_START_IGNORE_MS
                && now-beltResumeMs>DIP_RESUME_IGNORE_MS;

        if (pollen && adaptivePollenDip!=null) {
            int belt=robot.conveyorMot.getCurrentPosition();
            if (countPollen>0 && adaptivePollenDip.sample(rawPosMs,flowing,
                    RobotHardware.ticksPerSecToRpm(vPollenTps),RobotHardware.ticksPerSecToRpm(target),
                    drop,thr,DIP_CONFIRM_FRAC,eligible && ampsBackThisDip(now),
                    belt-beltAtCountP,DIP_MIN_BELT_FRAC*ticksPerBall(true),pollenExits>0)) {
                fired=true;
                beltAtCountP=belt;
                pollenExits++; pollenExitsTotal++; lastCountP=now; ampsPeakP=0;
            }
        } else if (pollen ? pendP : pendN) {
            // The next interval offsets a single mis-timed encoder sample.
            double ref = pollen ? pendRefP : pendRefN;
            double low = pollen ? pendLowP : pendLowN;
            if (pollen) pendP = false; else pendN = false;
            // Adaptive RED also checks the Hub velocity sample. Position
            // timing alone produced false exits on empty run 1798074684976.
            boolean amps = !pollen || ampsBackThisDip(now);
            boolean speedEvidence = pollen || adaptivePollenDip==null
                    || AdaptivePollenSpeed.nectarDipSpeed(pendNectarSpeed,vNectarTps,target);
            if(!pollen && adaptivePollenDip!=null)
                practiceNectarDipDiagnostic="confirm depth="+Math.round(ref-.5*(low+actual))
                        +" rpm="+Math.round(RobotHardware.ticksPerSecToRpm(vNectarTps))
                        +" speedEvidence="+speedEvidence+" beltDelta="+(robot.conveyorMot.getCurrentPosition()-beltAtCountN);
            if (ref - 0.5 * (low + actual) > DIP_CONFIRM_FRAC * thr
                    && speedEvidence && amps && beltMovedEnough(pollen)) {
                fired = true;
                markBeltCount(pollen);
                if (pollen) { pollenExits++; pollenExitsTotal++; lastCountP = now; ampsPeakP = 0; }
                else        { nectarExits++; nectarExitsTotal++; lastCountN = now; }
            }
        } else if (drop > thr && eligible) {
            if(!pollen && adaptivePollenDip!=null)
                practiceNectarDipDiagnostic="candidate drop="+Math.round(drop)
                        +" rpm="+Math.round(RobotHardware.ticksPerSecToRpm(vNectarTps));
            if (pollen) { pendP = true; pendRefP = prev; pendLowP = actual; }
            else        { pendN = true; pendRefN = prev; pendLowN = actual; pendNectarSpeed=vNectarTps; }
        }
        if (pollen) {
            pollenDepth = drop;
            if (fired) { if (drop > pollenFireMax) pollenFireMax = drop; }
            else       { if (drop > pollenDepthMax) pollenDepthMax = drop; }
        } else {
            nectarDepth = drop;
            if (fired) { if (drop > nectarFireMax) nectarFireMax = drop; }
            else       { if (drop > nectarDepthMax) nectarDepthMax = drop; }
        }
        if(!pollen && !practiceNectarDipDiagnostic.isEmpty())
            practiceNectarDipDiagnostic+=" accepted="+fired+" threshold="+thr
                    +" minBelt="+(DIP_MIN_BELT_FRAC*ticksPerBall(false));
        return fired;
    }

    private long lastCountP = 0, lastCountN = 0;
    private boolean pendP = false, pendN = false;
    private double pendRefP = 0, pendRefN = 0, pendLowP = 0, pendLowN = 0;
    private double pendNectarSpeed;

    // Survives the state change, so the evidence is still there afterwards.
    private double pollenDepth = 0, nectarDepth = 0;
    private double pollenDepthMax = 0, nectarDepthMax = 0;
    private double pollenFireMax = 0, nectarFireMax = 0;
    private int pollenExitsTotal = 0, nectarExitsTotal = 0;
    public void resetDipEvidence() {
        pollenDepthMax = 0; nectarDepthMax = 0;
        pollenFireMax = 0; nectarFireMax = 0;
        pollenExitsTotal = 0; nectarExitsTotal = 0;
    }

    public int getPollenExits() { return pollenExits; }
    public int getNectarExits() { return nectarExits; }

    public boolean isPreSpinning() { return preSpinning; }

    private void serviceContinuousFire(long now, boolean hive) {
        standbyActive = false;
        if ((REQUIRE_HOMED && !turret.isHomed()) || !poseValid || (hive && !hivePoseAvailable)) {
            shotNote = REQUIRE_HOMED && !turret.isHomed() ? "Turret not homed" : "No live pose";
            haltFlow();
            if (hive) stopShooterMotors();
            return;
        }
        if (hive ? totalBalls() <= 0 : countPollen <= 0) {
            shotNote = "holding fire: nothing to shoot"; haltFlow();
            if (currentState == MechState.SHOOTING_HIVE) {
                operationStatus = OperationStatus.COMPLETED;
            }
            return;
        }
        preSpinning = false;
        boolean wasPollen = dipArmP, wasNectar = dipArmN;
        streamNectar = false;
        nectarOnly = false;

        double turretDeg;
        double hoodDeg;
        double rpm;
        if (hive) {
            ShotPlanner.Target tgt = vision.getRaisedTarget();
            if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
            targetSeen = tgt != null;
            hiveTarget = tgt;
            if (requiredHiveSide != null && tgt != requiredHiveSide) {
                shotNote = "Waiting for selected hive side";
                haltFlow();
                stopShooterMotors();
                return;
            }
            if (tgt == null) {
                stopShooterMotors();
                shotNote = "No hive target. Move into a hive zone or face the tag";
                haltFlow(); return;
            }
            if (checkCellTipped(tgt)) {
                haltFlow();
                stopShooterMotors();
                if (TIP_STOPS_INTAKE) stopIntake();
                return;
            }
            ShotPlanner.FirePlan plan =
                    shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
            if (!plan.valid) {
                double d = Math.hypot(shooter.goalX(tgt) - poseX,
                                      shooter.goalY(tgt) - poseY);
                String lane = countPollen == 0 ? "nectar" : countNectar == 0 ? "pollen" : "mixed";
                shotNote = String.format(Locale.US, "No %s solution at %.1f in to %s. Reposition", lane, d, tgt);
                haltFlow();
                stopShooterMotors();
                return;
            }
            lastPlan = plan;
            if (!canReach(plan)) {
                shotNote = travelNote(plan);
                operationStatus = OperationStatus.NO_SHOT;
                haltFlow();
                stopShooterMotors();
                return;
            }

            if (shooter.practice()) {
                if (plan.mode == ShotPlanner.FireMode.SEQUENTIAL) shooter.sequentialOnly();
                boolean nextP = countPollen > 0;
                boolean nextN = countNectar > 0 && (!nextP || plan.mode == ShotPlanner.FireMode.SIMULTANEOUS);
                if ((wasPollen || wasNectar) && (wasPollen != nextP || wasNectar != nextN)) {
                    // Disarm the old lane before changing the bed or turret. Never
                    // carry a confirmed RPM dwell into a different feed pattern.
                    boolean keepRemainingWheel = wasPollen && wasNectar && nextP != nextN;
                    haltFlow();
                    stopFeedConveyor();
                    // In a mixed burst, one barrel can exit before the other.
                    // Preserve the remaining wheel's speed for its solo handoff.
                    if (!keepRemainingWheel) stopShooterMotors();
                    setBedsUp();
                    pairWait = -1;
                    return;
                }
            }
            nectarOnly = countPollen <= 0 && countNectar > 0;

            if (nectarOnly) {
                turretDeg = plan.nectar.turretDeg;
                hoodDeg = plan.nectar.hoodDeg;
                rpm = plan.nectar.rpm;
            } else {
                turretDeg = (plan.mode == ShotPlanner.FireMode.SIMULTANEOUS)
                        ? plan.sharedTurretDeg : plan.pollen.turretDeg;
                hoodDeg = plan.pollen.hoodDeg;
                rpm = plan.pollen.rpm;
            }

            streamNectar = plan.mode == ShotPlanner.FireMode.SIMULTANEOUS
                    && countNectar > 0 && !nectarOnly;
            if (streamNectar) {
                robot.hoodNectar.setPosition(HoodMap.nectarPos(plan.nectar.hoodDeg));
                targetNectarTps = RobotHardware.rpmToTicksPerSec(plan.nectar.rpm);
                if(!(shooter.adaptiveVolley() && adaptivePollenSpeed!=null))setNectarShotSpeed(plan.nectar.rpm);
            }
        } else {
            double[] f = shooter.flowerTargetForPosition(poseX, poseY);
            if (f == null) { haltFlow(); return; }
            // Pollen only: the entry gate requires countPollen > 0.
            turretDeg = ShotPlanner.turretDegToPoint(
                    poseX, poseY, poseHeadingDeg, f[0], f[1]) + FLOWER_AIM_TRIM_POLLEN;
            hoodDeg = FLOWER_HOOD_DEG;
            rpm = FLOWER_POLLEN_RPM;
        }

        boolean regulatePollen=hive && !nectarOnly && adaptivePollenSpeed!=null && shooter.adaptiveVolley();
        boolean regulateNectar=hive && (nectarOnly || streamNectar)
                && adaptiveNectarSpeed!=null && shooter.adaptiveVolley();
        boolean practicePollen=practicePollenOnly && regulatePollen && countNectar==0 && !streamNectar;
        boolean pollenStart=regulatePollen && !streamNectar && !flowAnchorValid;
        boolean adaptiveAim=hive && shooter.adaptiveVolley() && adaptivePollenSpeed!=null;
        boolean aimSpinHold=false;
        if(adaptiveAim) {
            if(flowAnchorValid && turret.needsPreparedPracticeAim(turretDeg)) {
                stopFeedConveyor();
                flowing=false;
                flowAnchorValid=false;
                turret.clearVolleyAim();
                hiveGuard.reset();
                syncExitBaseline();
                logTrialEvent("Turret target changed. Feed paused for prepared approach.");
            }
            boolean finiteSpeeds=Double.isFinite(vPollenTps) && Double.isFinite(vNectarTps);
            // Cable clearance is checked independently. Aim and wheel acceleration
            // share the preparation window; only feeding waits for settled aim.
            turret.setPreparedPracticeDeg(turretDeg,HiveGuard.preparedMotionAllowed(
                    flowing,finiteSpeeds,now,aimRecoveryBedsReadyMs),movingDualTrial,now);
            aimSpinHold=!finiteSpeeds;
            if(aimSpinHold) {
                robot.pollenShootingMot.setPower(0);
                robot.nectarShootingMot.setPower(0);
                adaptivePollenSpeed.reset();adaptiveNectarSpeed.reset();
                adaptiveDualStart=-1;
                adaptiveNectarReleased=false;
            }
        } else if (practicePollen) turret.setPracticePollenDeg(turretDeg);
        else turret.setTurretDeg(turretDeg);
        if (nectarOnly) {
            robot.hoodNectar.setPosition(HoodMap.nectarPos(hoodDeg));
            double reserve=HiveGuard.armedFirstNectarReserve(rpm,hoodDeg,
                    movingDualTrial && shooter.adaptiveVolley(),true,nectarExits);
            double nectarRequestRpm=rpm+reserve;
            if (reserve>0 && !firstNectarReserveLogged) {
                logTrialEvent("First Nectar speed reserve base="+Math.round(rpm)
                        +" reserve="+Math.round(reserve)+" rpm");
                firstNectarReserveLogged=true;
            }
            targetNectarTps = RobotHardware.rpmToTicksPerSec(nectarRequestRpm);
            if(!aimSpinHold)setNectarShotSpeed(nectarRequestRpm);
        } else {
            robot.hoodPollen.setPosition(HoodMap.pollenPos(hoodDeg));
            targetPollenTps = RobotHardware.rpmToTicksPerSec(rpm);
            double request=aimSpinHold?0:regulatePollen ? adaptivePollenSpeed.update(rawPosMs,
                    RobotHardware.ticksPerSecToRpm(vPollenTps),rpm,
                    practiceBenchGains && (pollenStart || (combinedGains && !flowAnchorValid))) : rpm;
            if(!aimSpinHold)robot.pollenShootingMot.setVelocity(RobotHardware.rpmToTicksPerSec(request));
        }
        if(adaptiveAim && streamNectar && !aimSpinHold) {
            if(adaptiveDualStart<0)adaptiveDualStart=now;
            if(now-adaptiveDualStart<adaptiveDualDelayMs)robot.nectarShootingMot.setPower(0);
            else {
                if(!adaptiveNectarReleased) {
                    turret.resetPreparedAcquisition();
                    adaptiveNectarReleased=true;
                    logTrialEvent("Nectar released after stagger. Reacquiring loaded aim.");
                }
                setNectarShotSpeed(RobotHardware.ticksPerSecToRpm(targetNectarTps));
            }
        } else if(!streamNectar) {adaptiveDualStart=-1;adaptiveNectarReleased=false;}
        operationStatus = OperationStatus.RUNNING;

        // Watch only the barrel whose bed is open. The other wheel keeps its
        // last commanded speed, so target > 0 was arming a detector on a
        // barrel that was not feeding anything.
        dipArmP = !nectarOnly;
        dipArmN = streamNectar || nectarOnly;

        // Hold both beds engaged through spin-up. Select lanes at first feed,
        // and retain the selection through any subsequent speed dips.

        // Pausing the motor must not disarm the exit detector mid-dip.
        if ((dipArmP && !wasPollen) || (dipArmN && !wasNectar)) {
            turret.resetPreparedAcquisition();
            volleyOpen = false;
            flowAnchorValid = false;
        }
        boolean nextIndex = false;
        double practiceEncoder = Double.NaN;
        if (hive) {
            boolean repeat = setupVolley && fixedStationTrial && flowAnchorValid;
            boolean pollenReady = shooterAtSpeed(BallToShoot.POLLEN);
            // The first pitch has a separate full-speed spin-up check.
            if (setupVolley && !flowing && !repeat)
                pollenReady &= HiveGuard.nearTrialSpeed(vPollenTps, targetPollenTps);
            if (repeat) pollenReady &= HiveGuard.indexReady(vPollenTps, targetPollenTps, true);
            boolean moving = hiveMoving();
            if (moving) turret.clearVolleyAim();
            if (practicePollen) practiceEncoder = turret.getMeasuredDeg();
            boolean aligned = practicePollen ? turret.encoderSettled(now, practiceEncoder) : turret.isSettled();
            if(aimSpinHold)aligned=false;
            boolean holdTick = practicePollen && !aligned && !moving && flowing && flowAnchorValid
                    && turret.holdsPracticeFeedAim(now, practiceEncoder);
            aligned |= holdTick;
            if (pollenStart && aligned) aligned=turret.practiceAimReady();
            boolean nectarReady = shooterAtSpeed(BallToShoot.NECTAR);
            long practiceWait = HIVE_READY_MS;
            if (shooter.practice()) {
                if (streamNectar) {
                    boolean overlap = HiveGuard.bothAligned(lastPlan, turret.angleForPlanCheck());
                    if(adaptiveAim && (aimSpinHold || !turret.finalCommandWaitElapsed(now)
                            || !HiveGuard.nearTrialSpeed(vPollenTps,targetPollenTps)
                            || !HiveGuard.nearTrialSpeed(vNectarTps,targetNectarTps))) {
                        pairWait=-1;
                    } else if (!overlap && !moving && !flowAnchorValid) {
                        if (pairWait < 0) pairWait = now;
                        if (now - pairWait >= 1800) {
                            if (lastPlan.stationAverageTrial) {
                                haltFlow();
                                stopFeedConveyor();
                                stopShooterMotors();
                                setBedsUp();
                                operationStatus = OperationStatus.FAILED;
                                shotNote = "Station dual trial aim not acquired";
                                return;
                            }
                            shooter.sequentialOnly();
                            haltFlow();
                            stopFeedConveyor();
                            stopShooterMotors();
                            setBedsUp();
                            shotNote = "Dual alignment failed. Switching to sequential.";
                            return;
                        }
                    } else pairWait = -1;
                    aligned &= overlap;
                }
                if (!flowAnchorValid) {
                    long dwell=regulatePollen ? adaptivePollenSpeed.firstDwellMs(practiceBenchGains
                            && (!streamNectar || regulateNectar)) : 0;
                    if (regulateNectar) dwell=Math.max(dwell,adaptiveNectarSpeed.firstDwellMs(combinedGains));
                    if (dwell==0) dwell=HiveGuard.setupReadyMs(true,false);
                    practiceWait = Math.max(HIVE_READY_MS, dwell);
                    pollenReady &= HiveGuard.nearTrialSpeed(vPollenTps,targetPollenTps);
                    nectarReady &= HiveGuard.nearTrialSpeed(vNectarTps,targetNectarTps);
                }
            }
            if (!aligned) turret.checkVolleyRecoil();
            if (setupVolley && fixedStationTrial && !volleyFed) {
                boolean drift = !moving && !aligned && pollenReady;
                if (!drift) alignmentWait = -1;
                else if (alignmentWait < 0) alignmentWait = now;
                if (turret.correctStationDrift(now, drift)) {
                    logTrialEvent("Turret trim before feed cmd=" + turret.getCommandedDeg()
                            + " encoder=" + turret.getMeasuredDeg() + " servo=" + robot.turretRot.getPosition());
                }
                if (drift && now - alignmentWait >= 4000) {
                    shotNote = "Turret alignment timeout";
                    haltFlow();
                    stopShooterMotors();
                    operationStatus = OperationStatus.TIMED_OUT;
                    return;
                }
            }
            if (shooter.adaptiveVolley() && flowAnchorValid) {
                int extra = shooter.recoveryWait(dipArmP,dipArmN);
                if (extra > 0) {
                    pollenReady &= HiveGuard.nearTrialSpeed(vPollenTps,targetPollenTps);
                    nectarReady &= HiveGuard.nearTrialSpeed(vNectarTps,targetNectarTps);
                    practiceWait += extra;
                }
                // A first Nectar launch can dip the wheel. Require a fresh,
                // full-speed dwell before restarting its belt for the next
                // ball; the first feed and other lanes retain their gates.
                if (nectarOnly && !flowing) {
                    nectarReady &= HiveGuard.reachedTrialSpeed(vNectarTps,targetNectarTps);
                    practiceWait = Math.max(practiceWait,ARMED_REPEAT_NECTAR_READY_MS);
                }
            }
            // Include overspeed in the dwell, so feeding cannot start on a
            // transient crossing as the wheel slows. Also guard every restart.
            boolean tooFast=regulatePollen && AdaptivePollenSpeed.overSpeed(vPollenTps,targetPollenTps);
            if (tooFast) pollenReady=false;
            boolean nectarFast=regulateNectar && AdaptivePollenSpeed.overSpeed(vNectarTps,targetNectarTps);
            if (nectarFast) nectarReady=false;
            String hold = hiveGuard.hold(now, (dipArmP ? 1 : 0) | (dipArmN ? 2 : 0),
                    moving, aligned, pollenReady,
                    nectarReady, HIVE_STEADY_MS,
                    setupVolley ? Math.max(HiveGuard.setupReadyMs(fixedStationTrial, flowAnchorValid),
                            HIVE_READY_MS) : practiceWait, repeat);
            if (tooFast && !moving && aligned) hold="Pollen overspeed";
            else if (nectarFast && !moving && aligned) hold="Nectar overspeed";
            if (setupVolley && hold == null) {
                boolean done = flowing && !robot.conveyorMot.isBusy();
                if (done && !repeat) hold = "Pollen index complete";
                else if (!flowing && !repeat && !HiveGuard.reachedTrialSpeed(vPollenTps, targetPollenTps))
                    hold = "Waiting for full pollen RPM";
                else nextIndex = done;
            }
            boolean stationDualTrial = lastPlan != null && lastPlan.stationAverageTrial;
            if (shooter.practice() && hold == null && !flowAnchorValid
                    && ((dipArmP && !HiveGuard.firstPracticeFeedSpeed(vPollenTps,targetPollenTps,stationDualTrial))
                    || (dipArmN && !HiveGuard.firstPracticeFeedSpeed(vNectarTps,targetNectarTps,stationDualTrial))))
                hold = "Waiting for full wheel speed";
            volleyOpen = hold == null;
            shotNote = !volleyOpen ? hold : holdTick ? "Feeding (one encoder tick)" : "Feeding";
        } else {
            if (turret.isSettled() && shooterAtSpeed(BallToShoot.POLLEN)) volleyOpen = true;
            shotNote = volleyOpen ? "Feeding" : !turret.isSettled()
                    ? "Waiting for turret" : "Spinning up pollen";
        }
        if (volleyOpen) {
            if (activeConveyor != ConveyorType.NONE) flowAnchorValid = false;
            activeConveyor = ConveyorType.NONE;
            conveyorTargetPosition = -1;
            if (!flowAnchorValid) {
                if (hive) volleyId++;
                flowAnchorTicks = robot.conveyorMot.getCurrentPosition();
                beltAtCountP = flowAnchorTicks;
                beltAtCountN = flowAnchorTicks;
                beltShortP = 0; beltShortN = 0;
                flowAnchorValid = true;
                flowStartMs = System.currentTimeMillis();
            }
            turret.markPreparedFeed(now);
            conveyorPollen(nectarOnly ? 0 : 1);
            conveyorNectar((streamNectar || nectarOnly) ? 1 : 0);
            // A completed pitch can hand straight off to the next target.
            // Only an actual motor restart masks dip detection.
            if (!flowing || nextIndex) {
                if (!flowing) {
                    beltResumeMs = System.currentTimeMillis();
                    if (practicePollen) turret.capturePracticeFeedAim(now, practiceEncoder);
                }
                if (setupVolley) {
                    // One fixed position target per advance. Recheck RPM and aim
                    // before starting another pitch, even if no dip was detected.
                    int advance = Math.min(MAX_CONVEYOR_ROTATION, TICKS_INDEX_POLLEN);
                    if (advance <= 0) {
                        haltFlow();
                        stopShooterMotors();
                        operationStatus = OperationStatus.FAILED;
                        return;
                    }
                    int from = robot.conveyorMot.getCurrentPosition();
                    if (nextIndex) logIndexStop("next pitch without pause");
                    indexStartTicks = from;
                    indexStartMs = System.currentTimeMillis();
                    if (fixedStationTrial && !volleyFed) {
                        turret.captureVolleyAim(indexStartMs);
                        logTrialEvent("First feed turret cmd=" + turret.getCommandedDeg()
                                + " reference=" + turret.getVolleyReferenceDeg());
                    }
                    volleyFed = true;
                    robot.conveyorMot.setTargetPosition(from + advance);
                    if (!flowing) robot.conveyorMot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    logTrialEvent("Index start ticks=" + from + " advance=" + advance
                            + " rpm=" + Math.round(RobotHardware.ticksPerSecToRpm(vPollenTps)));
                }
            }
            flowing = true;
            if (shooter.practice()) practiceFeedStarted = true;
            if (!setupVolley) robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.conveyorMot.setPower(nectarOnly ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER);
        } else {
            // Waiting for the selected wheel(s) and turret.
            robot.conveyorMot.setPower(0);
            if (practicePollen) turret.clearVolleyAim();
            if (setupVolley && flowing) {
                robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                logIndexStop(shotNote);
            }
            flowing = false;
            if (!flowAnchorValid) { syncExitBaseline(); return; }
        }

        if (setupVolley) countFlowByDip(true);
        else countFlowByBeltTravel(hive);
        if(hive && shooter.adaptiveVolley() && adaptivePollenDip!=null) {
            int selected=(dipArmP?1:0)|(dipArmN?2:0);
            int observed=selected==3?pollenExits+nectarExits:selected==1?pollenExits:nectarExits;
            int remaining=selected==3?countPollen+countNectar:selected==1?countPollen:countNectar;
            int pitch=selected==3?Math.max(ticksPerBall(true),ticksPerBall(false)):
                    ticksPerBall(selected==1);
            FeedProgressGuard.Action action=feedProgress.sample(now,selected,
                    observed,remaining,
                    flowing,volleyOpen&&!hiveMoving(),robot.conveyorMot.getCurrentPosition(),
                    pitch);
            if(action!=FeedProgressGuard.Action.NONE) {
                flowing=volleyOpen=false;
                stopFeedConveyor();setBedsUp();
                if(action==FeedProgressGuard.Action.STOP) {
                    stopShooterMotors();operationStatus=OperationStatus.FAILED;
                    shotNote="No launch progress after one reload; check throat";
                    logTrialEvent(shotNote);return;
                }
                // Reuse the already-established pre-shot reverse load. Preserve
                // observed exits, inventory and the acquired turret correction.
                flowAnchorValid=false;syncExitBaseline();hiveGuard.reset();
                turret.resetPreparedAcquisition();
                adaptivePollenDip.reset();adaptivePollenSpeed.reset();adaptiveNectarSpeed.reset();
                dipArmP=dipArmN=false;adaptiveDualStart=-1;adaptiveNectarReleased=false;
                shotNote="No launch progress; reloading once";
                logTrialEvent(shotNote);beginShotLoad();return;
            }
        }
        if (hive ? totalBalls() <= 0 : countPollen <= 0) haltFlow();
    }

    // Watch EXITS drift. Steady negative = dips being missed, set false.
    public static boolean COUNT_FLOW_BY_DIP = true;

    private int flowAnchorTicks = 0;
    private boolean flowAnchorValid = false;

    private boolean volleyOpen = false;
    private final FeedProgressGuard feedProgress=new FeedProgressGuard();
    int practiceFeedRecoverySequence() {return feedProgress.sequence();}
    private long flowStartMs = 0;
    private long beltResumeMs = 0;
    private int indexStartTicks;
    private long indexStartMs;
    private boolean dipArmP = false, dipArmN = false;

    private void countFlowByBeltTravel(boolean hive) {
        if (COUNT_FLOW_BY_DIP) { countFlowByDip(hive); return; }

        int perBall = streamNectar ? TICKS_TO_SHOOT_BOTH
                    : nectarOnly   ? TICKS_TO_SHOOT_NECTAR
                                   : TICKS_TO_SHOOT_POLLEN;
        if (perBall <= 0) return;

        int travelled = robot.conveyorMot.getCurrentPosition() - flowAnchorTicks;
        while (travelled >= perBall) {
            flowAnchorTicks += perBall;
            travelled -= perBall;
            if (!nectarOnly && countPollen > 0) {
                countPollen--;
                shotsCompleted++;
                if (hive) cellPollenIn++;
            }
            if ((streamNectar || nectarOnly) && countNectar > 0) {
                countNectar--;
                shotsCompleted++;
                if (hive) cellNectarIn++;
            }
        }
        syncExitBaseline();
    }

    private void countFlowByDip(boolean hive) {
        int goneP = pollenExits - pollenExitsAtArm;
        if (goneP > 0) {
            pollenExitsAtArm = pollenExits;
            if (!nectarOnly) {
                for (int i = 0; i < goneP && countPollen > 0; i++) {
                    countPollen--;
                    shotsCompleted++;
                    if (hive) cellPollenIn++;
                }
            }
        }
        int goneN = nectarExits - nectarExitsAtArm;
        if (goneN > 0) {
            nectarExitsAtArm = nectarExits;
            if (streamNectar || nectarOnly) {
                for (int i = 0; i < goneN && countNectar > 0; i++) {
                    countNectar--;
                    shotsCompleted++;
                    if (hive) cellNectarIn++;
                }
            }
        }
    }

    private long pairWait = -1;
    private boolean nectarOnly = false;
    private boolean streamNectar = false;

    private void logIndexStop(String reason) {
        int ticks = robot.conveyorMot.getCurrentPosition();
        logTrialEvent("Index end ticks=" + ticks + " travel=" + (ticks - indexStartTicks)
                + " stepMs=" + (System.currentTimeMillis() - indexStartMs)
                + " rpm=" + Math.round(RobotHardware.ticksPerSecToRpm(vPollenTps)) + " " + reason);
    }

    private void setNectarShotSpeed(double rpm) {
        double request = adaptiveNectarSpeed!=null && shooter.adaptiveVolley()
                ? adaptiveNectarSpeed.update(rawPosMs,RobotHardware.ticksPerSecToRpm(vNectarTps),rpm,combinedGains && !flowAnchorValid)
                : rpm;
        robot.nectarShootingMot.setVelocity(RobotHardware.rpmToTicksPerSec(request));
    }

    private void haltFlow() {
        adaptiveDualStart=-1;
        adaptiveNectarReleased=false;
        if (adaptivePollenDip!=null) adaptivePollenDip.reset();
        if (adaptivePollenSpeed!=null) adaptivePollenSpeed.reset();
        if (adaptiveNectarSpeed!=null) adaptiveNectarSpeed.reset();
        hiveGuard.reset();
        turret.clearVolleyAim();
        turret.cancelPreparedAim();
        nectarOnly = false;
        volleyOpen = false;
        dipArmP = false; dipArmN = false;
        syncExitBaseline();
        flowAnchorValid = false;
        if (!flowing) return;
        flowing = false;
        robot.conveyorMot.setPower(0);
        if (setupVolley) logIndexStop("flow ended");
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void syncExitBaseline() {
        pollenExitsAtArm = pollenExits;
        nectarExitsAtArm = nectarExits;
    }

    public boolean isFlowing() { return flowing; }

    boolean pausePracticeStorage() {
        if(!intake.pauseStorage(System.nanoTime()/1000000L))return false;
        stopIntake();
        robot.conveyorMot.setPower(0);
        robot.pollenShootingMot.setPower(0);robot.nectarShootingMot.setPower(0);
        lastIntakeEvent="Storage paused; outputs stopped";
        return true;
    }
    boolean practiceStorageTransaction() {return intake.storageTransaction();}

    private long aimRecoveryBedsReadyMs;

    boolean correctPracticeAim(long now) {
        ShotPlanner.Ball lane=HiveGuard.singleAimLane(dipArmP,dipArmN,countPollen,countNectar);
        boolean shared=lastPlan!=null && lastPlan.stationAverageTrial
                && dipArmP && dipArmN && countPollen>0 && countNectar>0;
        double speed=lane==ShotPlanner.Ball.NECTAR?vNectarTps:vPollenTps;
        boolean eligible = shooter.adaptiveVolley() && currentState == MechState.SHOOTING_HIVE
                && lastPlan != null && (lane!=null || shared)
                && HiveGuard.aimCorrectionAllowed(flowing,isShotLoading(),hiveMoving())
                && (lane==ShotPlanner.Ball.NECTAR?targetNectarTps:targetPollenTps)>0
                && Double.isFinite(speed) && speed>0;
        boolean corrected=shared ? turret.correctAdaptiveSharedDrift(now,eligible)
                : lane==ShotPlanner.Ball.NECTAR ? turret.correctAdaptiveNectarDrift(now,eligible)
                : turret.correctAdaptivePollenDrift(now,eligible);
        if(corrected) {
            // Preserve the volley/count/travel history. "Has fed" does not
            // mean "is feeding": an aim pause must be able to reacquire.
            stopFeedConveyor();
            setBedsUp();
            aimRecoveryBedsReadyMs=now+150;
            volleyOpen=false;
            hiveGuard.reset();
            pairWait=-1;
            logTrialEvent("Aim recovery: beds engaged; belt stopped; remaining="+countPollen+"/"+countNectar);
        }
        return corrected;
    }

    // Actual bed distances, separate from the similarly named servo commands.
    // Observer only: never changes inventory, gates or motor requests.
    String practiceExitEvidence(long sessionMs,PracticeVolley volley,double volts) {
        int lanes=(dipArmP?1:0)|(dipArmN?2:0);
        if(lanes==0)lanes=(countPollen>0?1:0)|(countNectar>0?2:0);
        long start=System.nanoTime();
        double pl=Double.NaN,pr=Double.NaN,nl=Double.NaN,nr=Double.NaN;
        if((lanes&1)!=0) {
            pl=robot.sensorPollenL.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            pr=robot.sensorPollenR.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
        }
        if((lanes&2)!=0) {
            nl=robot.sensorNectarL.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
            nr=robot.sensorNectarR.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
        }
        double cost=(System.nanoTime()-start)/1000000.0;
        return sessionMs+","+volley.number+","+volley.elapsed+","+lanes+","+(flowing?lanes:0)
                +","+robot.conveyorMot.getCurrentPosition()+","+robot.conveyorMot.getPower()
                +","+rawPosP+","+rawPosN+","+RobotHardware.ticksPerSecToRpm(vPollenTps)
                +","+RobotHardware.ticksPerSecToRpm(vNectarTps)+","+RobotHardware.ticksPerSecToRpm(targetPollenTps)
                +","+RobotHardware.ticksPerSecToRpm(targetNectarTps)+","+pl+","+pr+","+nl+","+nr+","+volts
                +","+pollenExits+","+nectarExits+","+countPollen+","+countNectar
                +","+lastConveyorPollen+","+lastConveyorNectar+","+cost+","+loopMsAvg+","+loopMsWorst;
    }

    // Reuse the same motor samples as exit detection in both practice modes.
    void practiceFrame(PracticeVolley v, PracticeLog log, long now, double volts) {
        log.sample(practiceRow(v,null,now,volts));
    }

    String practiceRow(PracticeVolley v, ShotFeedback feedback, long now, double volts) {
        double p=RobotHardware.ticksPerSecToRpm(vPollenTps);
        double n=RobotHardware.ticksPerSecToRpm(vNectarTps);
        int mask=flowing ? ((dipArmP?1:0) | (dipArmN?2:0)) : 0;
        if (v != null) v.sample(now,volts,mask,p,n,pollenExits,nectarExits);
        double encoder=turret.getMeasuredDeg();
        int belt=robot.conveyorMot.getCurrentPosition();
        if (feedback!=null) feedback.observe(v.elapsed,mask,p,n,pollenExits,nectarExits,
                turret.getCommandedDeg(),encoder,belt);
        ShotPlanner.Shot ps=lastPlan==null?null:lastPlan.pollen;
        ShotPlanner.Shot ns=lastPlan==null?null:lastPlan.nectar;
        String phase=isShotLoading()?"LOAD":flowing?"FEED":flowAnchorValid?"RECOVER":"AIM";
        return (v==null?"0,0,DRIVE":v.number+","+v.elapsed+","+phase)+","+poseX+","+poseY+","+poseHeadingDeg
                +","+speedInPerSec+","+turnDegPerSec+","+volts+","+p+","+RobotHardware.ticksPerSecToRpm(targetPollenTps)
                +","+n+","+RobotHardware.ticksPerSecToRpm(targetNectarTps)+","+rawPosP+","+rawPosN
                +","+(ps!=null && ps.valid?ps.hoodDeg:Double.NaN)+","+(ns!=null && ns.valid?ns.hoodDeg:Double.NaN)
                +","+(ps!=null && ps.valid?ps.turretDeg:Double.NaN)+","+(ns!=null && ns.valid?ns.turretDeg:Double.NaN)
                +","+turret.getCommandedDeg()+","+encoder+","+belt
                +","+robot.conveyorMot.getPower()+","+lastConveyorPollen+","+lastConveyorNectar+","+isPollenGateOpen()
                +","+countPollen+","+countNectar+","+pollenExits+","+nectarExits+","+pollenDepth+","+nectarDepth
                +","+mask+","+(lastPlan==null?"NONE":lastPlan.mode)+","
                +(shooter.usesShotMap(hiveTarget,poseX,poseY,poseHeadingDeg)?"MAP":"BASE")+","
                +shotNote.replace(',', ' ').replace('\n',' ').replace('\r',' ');
    }

    String practiceCurrents() {
        return diagnosticCurrent(robot.pollenShootingMot)+","+diagnosticCurrent(robot.nectarShootingMot)
                +","+diagnosticCurrent(robot.conveyorMot);
    }
    private boolean flowing = false;

    private boolean checkCellTipped(ShotPlanner.Target tgt) {
        if (lastKnownTarget != null && tgt != lastKnownTarget) {
            resetCellCount();
            lastKnownTarget = tgt;
            cellTipped = true;
            operationStatus = OperationStatus.TARGET_UNKNOWN;
            shotNote = "CELL tipped -- holding " + totalBalls()
                     + " balls, reposition to the other side";
            return true;
        }
        lastKnownTarget = tgt;

        if (cellTipped && shooter.inHiveZone(tgt, poseX, poseY)) {
            cellTipped = false;
            shotNote = "";
        }
        return cellTipped;
    }

    public static boolean TIP_STOPS_INTAKE = false;

    private boolean cellTipped = false;

    public void clearCellTipped() { cellTipped = false; }
    public boolean isCellTipped() { return cellTipped; }

    private void issueAim(ShotPlanner.FirePlan plan) {
        boolean pairAvailable = countNectar > 0 && countPollen > 0;
        if (plan.mode == ShotPlanner.FireMode.SIMULTANEOUS && pairAvailable) {
            activeShotBall = BallToShoot.BOTH;
            aimAndPrepareBoth(plan.sharedTurretDeg,
                    plan.pollen.hoodDeg, plan.pollen.rpm,
                    plan.nectar.hoodDeg, plan.nectar.rpm);
        } else {
            activeShotBall = countNectar > 0 ? BallToShoot.NECTAR : BallToShoot.POLLEN;
            ShotPlanner.Shot s = (activeShotBall == BallToShoot.NECTAR)
                    ? plan.nectar : plan.pollen;
            double turretDeg = (plan.mode == ShotPlanner.FireMode.SIMULTANEOUS)
                    ? plan.sharedTurretDeg : s.turretDeg;
            aimAndPrepare(activeShotBall, turretDeg, s.hoodDeg, s.rpm);
        }
    }

    private void armFromPlan(ShotPlanner.FirePlan plan, long now) {
        issueAim(plan);
        shotPhase = ShotPhase.AIM; shotPhaseStartMs = now; cycleStartMs = now;
    }

    private void reAim() {
        if (!poseValid) return;
        ShotPlanner.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
        if (tgt == null) return;
        ShotPlanner.FirePlan plan = shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
        if (!canReach(plan)) return;
        lastPlan = plan;
        issueAim(plan);
    }

    public static boolean FIRE_ONLY_WHEN_STEADY = true;

    private boolean manualScoop;
    private void setIntakePower(double power) {
        robot.intakeMot.setPower(power);
    }
    private void stopIntake() { setIntakePower(0); }
    private void assistFeed() {
        setIntakePower(FEED_ASSIST);
    }
    void setManualScoop(boolean held) { manualScoop=held; }

    // Robot Setup can test a hand-loaded lane without manufacturing inventory.
    private BallToShoot setupLane = BallToShoot.NONE;
    private boolean setupVolley, manualPreload, fixedStationTrial;
    private boolean volleyFed;
    private long alignmentWait = -1;
    private long setupReadySince = -1;
    private long shooterHeldSince = -1;

    public void useFixedStationSpinUp() { fixedStationTrial = true; }
    public long firstFeedReadyMs() { return HiveGuard.setupReadyMs(fixedStationTrial, false); }

    private final NectarFeed nectarFeed = new NectarFeed();
    private boolean pacedNectar;
    private double nectarPower;

    public boolean isSetupFeeding() {
        return setupLane != BallToShoot.NONE && shotPhase == ShotPhase.FEEDING
                && (!pacedNectar || nectarFeed.running());
    }

    // Shot Route only. The count is a one-use declaration, never a sensor event.
    public boolean startPreloadedShot(ShotPlanner.Ball lane, int count) {
        boolean nectar = lane == ShotPlanner.Ball.NECTAR;
        // Any count from 1 to 4, either lane. The old guard allowed only a single ball or four
        // Pollen, which is what Shot Route happens to fire - it silently rejected ShotTunerRed's
        // 3-Nectar stage and there was no way to shoot it at all. Nothing below depends on the
        // count beyond setupVolley, which still keys on four.
        if (lane == null || count < 1 || count > 4 || !fixedStationIdle() || preloadReverse != null)
            return false;
        // The chute declaration replaces both counters for this trial only.
        countNectar = nectar ? count : 0;
        countPollen = nectar ? 0 : count;
        // Manual Shot Route owns preload on Y. A starts spin-up without another reversal.
        setBedsUp();
        setState(MechState.SHOOTING_HIVE, true);
        // A 4-ball load normally becomes a continuous-fire VOLLEY, which is the right thing in a
        // match and the wrong thing here: it bypasses serviceSetupSingle, so the speed-gated feed
        // never engages and the balls go out back-to-back on a drooping wheel. ShotTunerRed clears
        // this so every count, 4 included, runs the paced single-shot path.
        setupVolley = count == 4 && !pacedSingleShots;
        volleyFed = false;
        alignmentWait = -1;
        if (setupVolley) turret.correctStationDrift(System.currentTimeMillis(), false);
        setupLane = nectar ? BallToShoot.NECTAR : BallToShoot.POLLEN;
        operationStatus = OperationStatus.RUNNING;
        return true;
    }

    public void startSetupSingle(boolean nectar) {
        setState(MechState.SHOOTING_HIVE);
        setupLane = nectar ? BallToShoot.NECTAR : BallToShoot.POLLEN;
        // A hand-loaded trial can have zero counted balls.
        if (totalBalls() == 0) beginShotLoad();
        setupReadySince = -1;
        shooterHeldSince = -1;
        operationStatus = OperationStatus.RUNNING;
    }

    private void serviceSetupSingle(long now) {
        if (operationStatus != OperationStatus.RUNNING) return;
        if (REQUIRE_HOMED && !turret.isHomed()) {
            shotNote = turret.getHomeMessage();
            if (shotPhase != ShotPhase.IDLE) {
                stopFeedConveyor();
                stopShooterMotors();
                operationStatus = OperationStatus.FAILED;
            }
            setupReadySince = -1;
        shooterHeldSince = -1;
            return;
        }
        boolean nectar = setupLane == BallToShoot.NECTAR;
        ShotPlanner.Target side = vision.getRaisedTarget();
        if (side == null) side = shooter.hiveTargetForPosition(poseX, poseY);
        hiveTarget = side;
        lastPlan = shooter.planForLoad(side, poseX, poseY, poseHeadingDeg,
                nectar ? 0 : 1, nectar ? 1 : 0);
        if (!poseValid || !hivePoseAvailable || !canReach(lastPlan) || hiveMoving()
                || checkCellTipped(side)) {
            stopFeedConveyor();
            stopShooterMotors();
            if (shotPhase != ShotPhase.IDLE || !canReach(lastPlan)) operationStatus = OperationStatus.FAILED;
            shotNote = "Check pose, target side and turret travel";
            return;
        }
        if (shotPhase == ShotPhase.IDLE) {
            ShotPlanner.Shot shot = nectar ? lastPlan.nectar : lastPlan.pollen;
            activeShotBall = setupLane;
            // Shot Tuner's learned offsets. Applied only here, on the hand-loaded setup-single
            // path, so a match cannot inherit them: setupLane is NONE throughout normal play.
            aimAndPrepare(setupLane, shot.turretDeg, shot.hoodDeg, shot.rpm);
            shotPhase = ShotPhase.AIM;
            shotPhaseStartMs = cycleStartMs = now;
        }
        runShotSequence(now);
        if (shotPhase == ShotPhase.RECOVER) {
            // A feed cycle can complete even if no ball was present.
            operationStatus = OperationStatus.COMPLETED;
            stopShooterMotors();
        }
    }

    private boolean readyToFeed(long now, boolean beltFree) {
        boolean ready = beltFree && shooterAtSpeed(activeShotBall);
        if (setupLane == BallToShoot.NONE) {
            // Hold the speed, do not just touch it. shooterAtSpeed only asks whether the wheel has
            // reached SHOOTER_READY_TOLERANCE of target; a wheel still accelerating through that
            // threshold launches at the threshold rather than at the target. The first ball of a
            // volley is unaffected because pre-spin has held it at target for seconds, but every
            // later ball is recovering from the previous shot's droop and was being fed on the way
            // up - which is why later balls fell short while the first went in.
            if (!ready) { shooterHeldSince = -1; return false; }
            if (shooterHeldSince < 0) shooterHeldSince = now;
            return now - shooterHeldSince >= SHOOTER_SETTLE_MS;
        }
        boolean nectar = setupLane == BallToShoot.NECTAR;
        double actual = nectar ? vNectarTps : vPollenTps;
        double target = nectar ? targetNectarTps : targetPollenTps;
        if (!ready || !turret.isSettled() || (fixedStationTrial && !HiveGuard.nearTrialSpeed(actual, target))) {
            setupReadySince = -1;
        shooterHeldSince = -1;
            return false;
        }
        if (setupReadySince < 0) setupReadySince = now;
        return now - setupReadySince >= firstFeedReadyMs()
                && (!fixedStationTrial || HiveGuard.reachedTrialSpeed(actual, target));
    }

    private void runShotSequence(long now) {
        switch (shotPhase) {
            case AIM:
                if (FIRE_ONLY_WHEN_STEADY && !isSteadyEnoughToFire()) {
                    reAim();
                    shotPhaseStartMs = now;
                    shotNote = String.format("holding: moving %.1f in/s", speedInPerSec);
                    break;
                }
                if (turret.isSettled()) {
                    lastAimMs = now - shotPhaseStartMs;
                    shotPhase = ShotPhase.SPIN_UP; shotPhaseStartMs = now;
                } else if (now - shotPhaseStartMs > TURRET_SETTLE_TIMEOUT_MS) {
                    stopShooterMotors(); operationStatus = OperationStatus.TIMED_OUT;
                    shotNote = "turret never arrived - check slip and SERVO_MS_PER_TURRET_DEG";
                    shotPhase = ShotPhase.IDLE;
                }
                break;
            case SPIN_UP:
                boolean beltFree = activeConveyor == ConveyorType.NONE;
                if (readyToFeed(now, beltFree)) {
                    lastSpinMs = now - shotPhaseStartMs;
                    // Paced feeding is no longer Nectar-only. NectarFeed never was Nectar-specific -
                    // it takes a speed and a target and pauses the belt below 96% of it - and Pollen
                    // droops exactly the same way. Measured on 1 Jan: in a 3-ball volley, ball 1 left
                    // at 3129 rpm of a 3200 target and ball 2 at 2871, about 300 mm of arrival height
                    // short, because the belt ran straight through without waiting. The wheel
                    // recovered to 3214 afterwards, so the speed was there to be had.
                    pacedNectar = manualPreload && fixedStationTrial && !FEED_BY_TICKS
                            && (activeShotBall == BallToShoot.NECTAR
                                || activeShotBall == BallToShoot.POLLEN);
                    if (pacedNectar) {
                        boolean nectarLane = activeShotBall == BallToShoot.NECTAR;
                        nectarFeed.begin(now, nectarLane ? NECTAR_FEED_RUN_MS : FEED_RUN_MS);
                        nectarPower = Math.min(NectarFeed.POWER,
                                nectarLane ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER);
                        logTrialEvent("Nectar feed power=" + nectarPower + " activeMs=" + NECTAR_FEED_RUN_MS);
                    }
                    recordLaunchSpeed(activeShotBall);
                    beginFeed(activeShotBall); shotPhase = ShotPhase.FEEDING; shotPhaseStartMs = now;
                } else if (now - shotPhaseStartMs > spinUpLimitMs()) {
                    shotNote = "Spin timeout: check RPM, wheel drag, encoder and battery";
                    stopShooterMotors(); operationStatus = OperationStatus.TIMED_OUT;
                    shotPhase = ShotPhase.IDLE;
                }
                break;
            case FEEDING:
                if (pacedNectar) {
                    serviceNectarFeed(now);
                } else if (feedComplete(now)) {
                    lastFeedMs = now - shotPhaseStartMs;
                    finishFeed(activeShotBall); shotPhase = ShotPhase.RECOVER; shotPhaseStartMs = now;
                } else if (now - shotPhaseStartMs > SHOOTER_FEED_TIMEOUT_MS) {
                    stopFeedConveyor(); stopShooterMotors();
                    operationStatus = OperationStatus.TIMED_OUT; shotPhase = ShotPhase.IDLE;
                }
                break;
            case RECOVER:
                // Leave recovery on the wheel's speed, not purely on the clock. The fixed wait
                // stays as a floor (the belt and indexer still need it) and SHOOTER_RECOVER_MAX_MS
                // as a ceiling so a wheel that never recovers cannot stall the volley.
                boolean recovered = shooterAtSpeed(activeShotBall);
                if (now - shotPhaseStartMs >= SHOOTER_RECOVER_MS
                        && (recovered || now - shotPhaseStartMs >= SHOOTER_RECOVER_MAX_MS)) {
                    if (!recovered) {
                        shotNote = "recovery timed out below target - next shot may fall short";
                    }
                    lastCycleMs = now - cycleStartMs;
                    activeShotBall = BallToShoot.NONE; shotPhase = ShotPhase.IDLE;
                }
                break;
            default:
                break;
        }
    }

    /** Paced feed for whichever lane is firing. The belt pauses below 96% and waits for recovery. */
    private void serviceNectarFeed(long now) {
        boolean wasRunning = nectarFeed.running();
        boolean nectarLane = activeShotBall == BallToShoot.NECTAR;
        double speed = nectarLane ? vNectarTps : vPollenTps;
        double target = nectarLane ? targetNectarTps : targetPollenTps;
        NectarFeed.Action action = nectarFeed.update(now, speed, target, turret.isSettled());
        if (action == NectarFeed.Action.TIMEOUT) {
            stopFeedConveyor();
            stopShooterMotors();
            operationStatus = OperationStatus.TIMED_OUT;
            shotPhase = ShotPhase.IDLE;
            shotNote = (nectarLane ? "Nectar" : "Pollen") + " recovery timeout. Check remaining load.";
        } else if (action == NectarFeed.Action.DONE) {
            lastFeedMs = now - shotPhaseStartMs;
            finishFeed(activeShotBall);
            shotPhase = ShotPhase.RECOVER;
            shotPhaseStartMs = now;
        } else if (wasRunning != nectarFeed.running()) {
            robot.conveyorMot.setPower(nectarFeed.running() ? nectarPower : 0);
            shotNote = nectarFeed.running() ? (nectarLane ? "Nectar" : "Pollen") + " feeding"
                    : (nectarLane ? "Nectar" : "Pollen") + " recovery | belt paused";
        } else return;
        logTrialEvent((nectarLane ? "Nectar" : "Pollen") + " belt " + action
                + " poweredMs=" + nectarFeed.poweredMs()
                + " rpm=" + Math.round(RobotHardware.ticksPerSecToRpm(speed))
                + " ticks=" + robot.conveyorMot.getCurrentPosition());
    }

    private long spinUpLimitMs() {
        boolean n=setupLane==BallToShoot.NECTAR;
        boolean near=setupLane!=BallToShoot.NONE && HiveGuard.atSpeed(n?vNectarTps:vPollenTps,
                n?targetNectarTps:targetPollenTps,.75);
        return SHOOTER_SPINUP_TIMEOUT_MS+(near?3000:0);
    }

    private void aimAndPrepare(BallToShoot ball, double turretDeg, double hoodDeg, double rpm) {
        // Applied here rather than at one call site, because a 4-ball volley aims through issueAim
        // and a single shot through serviceSetupSingle. Trimming only the latter meant ShotTunerRed's
        // learned offsets were silently ignored for exactly the 4-pollen stage it most needs them on.
        // Zero on every other code path, so match play is unaffected.
        turretDeg += practiceTurretTrimDeg;
        hoodDeg += practiceHoodTrimDeg;
        rpm += practiceRpmTrim;
        turret.setTurretDeg(turretDeg);
        double tps = RobotHardware.rpmToTicksPerSec(rpm);
        if (ball == BallToShoot.POLLEN) {
            robot.hoodPollen.setPosition(HoodMap.pollenPos(hoodDeg));
            robot.pollenShootingMot.setVelocity(tps);
            targetPollenTps = tps;
        } else if (ball == BallToShoot.NECTAR) {
            robot.hoodNectar.setPosition(HoodMap.nectarPos(hoodDeg));
            robot.nectarShootingMot.setVelocity(tps);
            targetNectarTps = tps;
        }
        shotNote = String.format("%s  turret %.1f  hood %.1f  rpm %.0f",
                ball, turretDeg, hoodDeg, rpm);
    }

    private void aimAndPrepareBoth(double turretDeg,
                                   double pollenHoodDeg, double pollenRpm,
                                   double nectarHoodDeg, double nectarRpm) {
        turret.setTurretDeg(turretDeg);
        targetPollenTps = RobotHardware.rpmToTicksPerSec(pollenRpm);
        targetNectarTps = RobotHardware.rpmToTicksPerSec(nectarRpm);
        robot.hoodPollen.setPosition(HoodMap.pollenPos(pollenHoodDeg));
        robot.hoodNectar.setPosition(HoodMap.nectarPos(nectarHoodDeg));
        robot.pollenShootingMot.setVelocity(targetPollenTps);
        robot.nectarShootingMot.setVelocity(targetNectarTps);
        shotNote = String.format("BOTH  turret %.1f  P hood %.0f/%.0f rpm  N hood %.0f/%.0f rpm",
                turretDeg, pollenHoodDeg, pollenRpm, nectarHoodDeg, nectarRpm);
    }

    // ---- launch speed accuracy -------------------------------------------------
    // The ball leaves at whatever the wheel is doing at the instant of feed, not at the target, and
    // range goes roughly as the square of exit speed. Measured 31 Dec on a sagging pack: four shots
    // of one volley left at 0.960, 0.974, 0.960 and 0.975 of target, which is four different
    // trajectories. These track it per shot so the spread is visible rather than inferred.
    private double lastLaunchRatio = Double.NaN, worstLaunchRatio = Double.NaN;
    private double lastLaunchRpm = Double.NaN, lastLaunchTargetRpm = Double.NaN;
    private int launchSamples = 0;
    private double launchRatioSum = 0;

    private void recordLaunchSpeed(BallToShoot ball) {
        double actual, target;
        if (ball == BallToShoot.NECTAR) { actual = vNectarTps; target = targetNectarTps; }
        else { actual = vPollenTps; target = targetPollenTps; }
        if (!(target > 0) || !Double.isFinite(actual)) return;
        double ratio = actual / target;
        lastLaunchRatio = ratio;
        lastLaunchRpm = RobotHardware.ticksPerSecToRpm(actual);
        lastLaunchTargetRpm = RobotHardware.ticksPerSecToRpm(target);
        launchSamples++;
        launchRatioSum += ratio;
        if (Double.isNaN(worstLaunchRatio) || ratio < worstLaunchRatio) worstLaunchRatio = ratio;
        benchLog.event(String.format(Locale.US,
                "LAUNCH_SPEED lane=%s rpm=%.0f target=%.0f ratio=%.4f volts=%.2f kf=%.2f",
                ball, lastLaunchRpm, lastLaunchTargetRpm, ratio, shooterVolts, robot.appliedKf()));
    }

    /** Achieved over commanded flywheel speed at the instant the last ball was fed. */
    public double lastLaunchRatio() { return lastLaunchRatio; }
    public double worstLaunchRatio() { return worstLaunchRatio; }
    public double meanLaunchRatio() { return launchSamples == 0 ? Double.NaN : launchRatioSum / launchSamples; }
    public int launchSamples() { return launchSamples; }
    public double lastLaunchRpm() { return lastLaunchRpm; }
    public double lastLaunchTargetRpm() { return lastLaunchTargetRpm; }

    public void resetLaunchSpeedStats() {
        lastLaunchRatio = worstLaunchRatio = Double.NaN;
        launchSamples = 0; launchRatioSum = 0;
    }

    private double targetPollenTps = 0, targetNectarTps = 0;
    private double shooterVolts = Double.NaN;
    public double shooterVolts() { return shooterVolts; }
    public double shooterKf() { return robot.appliedKf(); }

    private boolean shooterAtSpeed(BallToShoot ball) {
        if (ball == BallToShoot.POLLEN) {
            return HiveGuard.atSpeed(vPollenTps, targetPollenTps, SHOOTER_READY_TOLERANCE);
        }
        if (ball == BallToShoot.NECTAR) {
            return HiveGuard.atSpeed(vNectarTps, targetNectarTps, SHOOTER_READY_TOLERANCE);
        }
        if (ball == BallToShoot.BOTH) {
            return shooterAtSpeed(BallToShoot.POLLEN) && shooterAtSpeed(BallToShoot.NECTAR);
        }
        return false;
    }

    public String getShotNote() { return shotNote; }

    public String hiveShotStatus() {
        return whyLine() + " | RPM P " + Math.round(RobotHardware.ticksPerSecToRpm(vPollenTps))
                + "/" + Math.round(RobotHardware.ticksPerSecToRpm(targetPollenTps))
                + " N " + Math.round(RobotHardware.ticksPerSecToRpm(vNectarTps))
                + "/" + Math.round(RobotHardware.ticksPerSecToRpm(targetNectarTps));
    }

    private boolean shotOwnsBelt() { return shotPhase == ShotPhase.FEEDING; }

    private boolean targetSeen = false;

    private static boolean isShootingState(MechState s) {
        return s == MechState.SHOOTING_HIVE
                || s == MechState.SHOOTING_FLOWER_POLLEN
                || s == MechState.SHOOTING_FLOWER_NECTAR
                || s == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || s == MechState.INTAKE_FLOWER_SHOOT_FLOWER;
    }

    // Names the one gate holding the belt, in the order the shot path checks
    // them. Several of those branches leave the wheels spinning with no
    // timeout, so "spinning but not feeding" otherwise looks the same however
    // it was caused. Reads only state this loop already computed.
    public String beltBlockReason() {
        if (isShotLoading()) return cellCalibrationTrial && !shotNote.isEmpty()
                ? shotNote : "loading before spin-up";
        if (flowing || shotOwnsBelt()) return "feeding";
        if (!isShootingState(currentState)) return "not shooting";
        if (REQUIRE_HOMED && !turret.isHomed()) return "turret not homed";
        if (!poseValid) return "no pose";
        if (totalBalls() <= 0) return "tunnel empty";
        if (!targetSeen) return "no CELL: pose not in a hive zone";
        if (shotNote != null && shotNote.startsWith("holding fire:")) return shotNote;
        if (hiveMoving()) {
            return String.format(Locale.US, "moving %.1f in/s", speedInPerSec);
        }
        if (!turret.isSettled()) return "turret settling";
        if (activeConveyor != ConveyorType.NONE) return "belt indexing";

        BallToShoot b = HIVE_CONTINUOUS
                ? (nectarOnly ? BallToShoot.NECTAR : BallToShoot.POLLEN)
                : activeShotBall;
        if (b == BallToShoot.NONE) return "no barrel armed";
        if (!shooterAtSpeed(b)) {
            double have = (b == BallToShoot.NECTAR) ? vNectarTps : vPollenTps;
            double want = (b == BallToShoot.NECTAR) ? targetNectarTps : targetPollenTps;
            return String.format(Locale.US, "%s wheel %.0f/%.0f tps", b, have, want);
        }
        return "clear";
    }

    // ---- driver-commanded bed drop ---------------------------------------
    public static long BED_DROP_MS = 2000;
    private long bedDropUntilMs = 0;
    private boolean bedDropActive = false;

    public void dropBedsMomentarily() {
        if (isIntakeState(currentState) || isShootingState(currentState)) return;
        bedDropUntilMs = System.currentTimeMillis() + BED_DROP_MS;
        bedDropActive = true;
        conveyorNectar(0);
        conveyorPollen(0);
    }

    public boolean bedsDropped() { return bedDropActive; }

    public long bedDropRemainingMs() {
        return bedDropActive
                ? Math.max(0, bedDropUntilMs - System.currentTimeMillis()) : 0;
    }

    private void serviceBedDrop(long nowMs) {
        if (!bedDropActive) return;
        if (nowMs < bedDropUntilMs) {
            conveyorNectar(0);
            conveyorPollen(0);
            return;
        }
        bedDropActive = false;
        setBedsUp();
    }

    // ---- driver-commanded index -----------------------------------------
    public boolean practiceIndexBusy() {
        return activeConveyor != ConveyorType.NONE || storageBusy() || bedDropActive;
    }

    private static final double PRELOAD_POWER = -0.25;
    private ShotPlanner.Ball preloadReverse;

    public boolean fixedStationIdle() {
        return fixedStationTrial && currentState == MechState.IDLE
                && !practiceIndexBusy() && !isShotLoading() && queuedState == null;
    }

    public void setPreloadReverse(ShotPlanner.Ball lane) {
        if (lane != null && !fixedStationIdle()) lane = null;
        if (preloadReverse != lane) {
            robot.conveyorMot.setPower(0);
            stopShooterMotors();
            if (lane == null) setBedsUp();
        }
        preloadReverse = lane;
    }

    public void cancelPractice() {
        if (testLog != null) testLog.finish();
        if (setupVolley && flowing) haltFlow();
        if (manualPreload) countPollen = countNectar = 0;
        intake.cancel();
        vision.resetIntakeColorEvidence();
        queuedState = null;
        setState(MechState.IDLE);
        bedDropActive=false;
        stopAll();
        setBedsUp();
    }

    public boolean indexPollen() { return manualIndex(ConveyorType.POLLEN); }
    public boolean indexNectar() { return manualIndex(ConveyorType.NECTAR); }

    private boolean manualIndex(ConveyorType type) {
        if (isIntakeState(currentState) || isShootingState(currentState) || bedDropActive) return false;
        if (flowing || shotOwnsBelt() || activeConveyor != ConveyorType.NONE) {
            return false;
        }
        startConveyor(type);
        return true;
    }

    private void startConveyor(ConveyorType type) {
        int ticks;
        if (type == ConveyorType.POLLEN) {
            conveyorNectar(0); conveyorPollen(1); ticks = TICKS_PER_POLLEN_STORAGE;
        } else if (type == ConveyorType.NECTAR) {
            conveyorNectar(1); conveyorPollen(0); ticks = TICKS_PER_NECTAR_STORAGE;
        } else return;
        conveyorTargetPosition = robot.conveyorMot.getCurrentPosition() + ticks;
        flowAnchorValid = false;
        activeConveyor = type;
        double power = type == ConveyorType.NECTAR ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER;
        conveyorStartMs = System.currentTimeMillis();
        if (!INDEX_BY_TICKS) {
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.conveyorMot.setPower(power);
            return;
        }
        robot.conveyorMot.setTargetPosition(conveyorTargetPosition);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.conveyorMot.setPower(power);
    }

    private void beginFeed(BallToShoot ball) {
        setBedsUp();
        double power = ball == BallToShoot.NECTAR ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER;
        if (pacedNectar) power = nectarPower;
        int ticks;
        if (ball == BallToShoot.BOTH) {
            conveyorPollen(1); conveyorNectar(1); ticks = TICKS_INDEX_BOTH;
        } else if (ball == BallToShoot.POLLEN) {
            conveyorPollen(1); conveyorNectar(0); ticks = TICKS_INDEX_POLLEN;
        } else {
            conveyorNectar(1); conveyorPollen(0); ticks = TICKS_INDEX_NECTAR;
        }
        if (!FEED_BY_TICKS) {
            feedTargetPosition = 0;
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.conveyorMot.setPower(power);
            return;
        }
        feedTargetPosition = robot.conveyorMot.getCurrentPosition() + ticks;
        robot.conveyorMot.setTargetPosition(feedTargetPosition);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.conveyorMot.setPower(power);
    }

    private boolean feedComplete(long now) {
        long elapsed = now - shotPhaseStartMs;
        if (!FEED_BY_TICKS) return elapsed >=
                (activeShotBall == BallToShoot.NECTAR ? NECTAR_FEED_RUN_MS : FEED_RUN_MS);
        return elapsed >= FEED_MIN_MS && !robot.conveyorMot.isBusy();
    }

    private void finishFeed(BallToShoot ball) {
        stopFeedConveyor();
        boolean hive = currentState == MechState.SHOOTING_HIVE;
        boolean firedPollen = (ball == BallToShoot.POLLEN || ball == BallToShoot.BOTH);
        boolean firedNectar = (ball == BallToShoot.NECTAR || ball == BallToShoot.BOTH);
        if (firedPollen && countPollen > 0) {
            countPollen--;
            if (hive) cellPollenIn++;
            shotsCompleted++;
        }
        if (firedNectar && countNectar > 0) {
            countNectar--;
            if (hive) cellNectarIn++;
            shotsCompleted++;
        }
        setBedsUp();
    }

    private void stopFeedConveyor() {
        robot.conveyorMot.setPower(0);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        restoreIndexTolerance();
        feedTargetPosition = 0;
    }

    // ---- CELL deposit estimate --------------------------------------------

    public void addPartnerNectar() { cellNectarIn++; }
    public void addPartnerPollen() { cellPollenIn++; }
    public void resetCellCount() { cellNectarIn = 0; cellPollenIn = 0; }
    public int cellPoints() {
        return cellNectarIn * CELL_NECTAR_VALUE + cellPollenIn * CELL_POLLEN_VALUE;
    }

    // ---- atomic helpers ----------------------------------------------------

    public static double bedPollenPos(boolean engaged) {
        return engaged ? BED_POLLEN_ENGAGED : BED_POLLEN_DISENGAGED;
    }
    public static double bedNectarPos(boolean engaged) {
        return engaged ? BED_NECTAR_ENGAGED : BED_NECTAR_DISENGAGED;
    }

    public void conveyorNectar(int up1Down0) {
        int p = up1Down0 == 1 ? 1 : 0;
        if (p == lastConveyorNectar) return;
        robot.conveyorNectar.setPosition(bedNectarPos(p == 1));
        lastConveyorNectar = p;
    }
    public void conveyorPollen(int up1Down0) {
        int p = up1Down0 == 1 ? 1 : 0;
        if (p == lastConveyorPollen) return;
        robot.conveyorPollen.setPosition(bedPollenPos(p == 1));
        lastConveyorPollen = p;
    }

    private void setBedsUp() { conveyorNectar(1); conveyorPollen(1); }

    private final BenchLog benchLog = new BenchLog();
    public void startRunLog() {
        startRunLog("Teleop");
    }

    public void startRunLog(String mode) {
        benchLog.start(mode + "_" + shooter.getAlliance());
        logSettings();
    }

    public void startShotRouteLog(java.io.File sessionCsv) {
        benchLog.start(sessionCsv.getParentFile(), "ShotRoute_" + shooter.getAlliance());
        benchLog.event("SESSION " + sessionCsv.getName());
        logSettings();
        benchLog.event("INDEX autoGate=1 preSpin=0 reversePower=" + IntakeController.SHOOTER_REVERSE
                + " leftMM=" + VisionController.DISTANCE_INTAKE_MM + "/" + IntakeController.CLEAR_MM
                + " rightMM=" + intake.rightTrigger(VisionController.DISTANCE_INTAKE_MM)
                + "/" + intake.rightRelease(IntakeController.CLEAR_MM)
                + " voteMs=" + IntakeController.VOTE_MS + " bedMM=" + VisionController.DISTANCE_BED_MM
                + "/" + IntakeController.BED_CLEAR_MM + " delayMs=" + IntakeController.BED_DELAY_MS
                + " indexTicks=" + IntakeController.INDEX_TICKS);
    }

    private void logSettings() {
        benchLog.event("SETTINGS gateMs=" + pollenGateTimer + " cruise=" + IntakeController.ROLLER_POWER
                + " belt=" + IntakeController.BELT_POWER + " reverseMs=" + IntakeController.REVERSE_MS
                + " scoopUp=" + FLOWER_REST + " scoopDown=" + FLOWER_SCOOP + " shakeEnd=" + FLOWER_SHAKE_END + " shakeMs=" + SCOOP_DITHER_MS);
    }

    public void logControls(com.qualcomm.robotcore.hardware.Gamepad one, com.qualcomm.robotcore.hardware.Gamepad two) {
        benchLog.controls(one, two);
    }

    private String diagnosticCurrent(com.qualcomm.robotcore.hardware.DcMotor motor) {
        if (!(motor instanceof com.qualcomm.robotcore.hardware.DcMotorEx)) return "NA";
        try {
            return Double.toString(((com.qualcomm.robotcore.hardware.DcMotorEx) motor).getCurrent(CurrentUnit.AMPS));
        } catch (RuntimeException unavailable) { return "NA"; }
    }

    // RED match only. Observe the existing decision without requesting any motor action.
    public String runLogStatus() { return benchLog.status(); }

    private boolean quietHiveLog() {
        return testLog != null && currentState == MechState.SHOOTING_HIVE && totalBalls() == 0
                && !flowing && !isShotLoading() && shotPhase == ShotPhase.IDLE
                && targetPollenTps == 0 && targetNectarTps == 0 && lastPlan == null;
    }

    private void traceHive(double measured) {
        long now = System.currentTimeMillis();
        boolean shooting = currentState == MechState.SHOOTING_HIVE;
        String reason = whyLine();
        if (!testLog.frameDue(now, shooting, reason, quietHiveLog())) return;
        try {
            String amps = testLog.currentDue(now) ? " ampsPNB=" + diagnosticCurrent(robot.pollenShootingMot)
                    + "/" + diagnosticCurrent(robot.nectarShootingMot) + "/" + diagnosticCurrent(robot.conveyorMot) : "";
            testLog.frame("state=" + currentState + " status=" + operationStatus + " phase=" + shotPhase
                    + " load=" + isShotLoading() + " queued=" + queuedState + " inventory=" + countPollen + "/" + countNectar
                    + " pose=" + poseX + "/" + poseY + "/" + poseHeadingDeg + " side=" + hiveTarget
                    + " driveBusy=" + hiveDriveBusy + " speed=" + speedInPerSec + " turn=" + turnDegPerSec
                    + turret.diagnostic(now, measured) + " rpm=" + RobotHardware.ticksPerSecToRpm(vPollenTps)
                    + "/" + RobotHardware.ticksPerSecToRpm(vNectarTps) + " target=" + RobotHardware.ticksPerSecToRpm(targetPollenTps)
                    + "/" + RobotHardware.ticksPerSecToRpm(targetNectarTps) + " wheelTicks=" + rawPosP + "/" + rawPosN
                    + " speedOK=" + shooterAtSpeed(BallToShoot.POLLEN) + "/" + shooterAtSpeed(BallToShoot.NECTAR)
                    + " feed=" + (flowing || shotPhase == ShotPhase.FEEDING) + " lane=" + activeConveyor
                    + " belt=" + robot.conveyorMot.getPower() + " ticks=" + robot.conveyorMot.getCurrentPosition()
                    + " mode=" + robot.conveyorMot.getMode() + " beds=" + lastConveyorPollen + "/" + lastConveyorNectar
                    + " gate=" + isPollenGateOpen() + " exits=" + pollenExits + "/" + nectarExits
                    + " loopMs=" + loopMsAvg + amps + " reason=" + reason);
        } catch (RuntimeException unavailable) {
            benchLog.trace("HIVE_TRACE unavailable=" + unavailable.getClass().getSimpleName());
        }
    }

    private HiveTestLog testLog;
    public void logHiveTests(com.qualcomm.robotcore.hardware.VoltageSensor voltage) {
        testLog = new HiveTestLog(benchLog, voltage);
    }
    public void closeRunLog() {
        if (testLog != null) testLog.finish();
        benchLog.close();
    }

    public void logTrialEvent(String message) { benchLog.event("TRIAL " + message); }

    public void useSharedIntakeThresholds() { intake.useSharedEntrance(); }

    // Both calibration modes save and restore their previous settings on exit.
    public void setIndexIntake(boolean held) {
        GATE_FORCE = 0;
        PRE_SPIN_ENABLED = false;
        setState(held ? MechState.INTAKE_FIELD : MechState.IDLE);
    }

    /** Record every intake loop, including storage that continues after Y comes up. */
    public void logTrialIntake() {
        if (currentState != MechState.INTAKE_FIELD && !storageBusy()) return;
        benchLog.event("INDEX phase=" + intake.status() + " receiving=" + receiving
                + " mm=" + vision.rawIntakeL() + "/" + vision.rawIntakeR()
                + " armed=" + intake.leftArmed() + "/" + intake.rightArmed()
                + " color=" + vision.intakeColL() + "/" + vision.intakeColR()
                + " lastBedMM=" + bedPmmL + "/" + bedPmmR + "/" + bedNmmL + "/" + bedNmmR
                + " roller=" + intake.roller + " belt=" + intake.belt + " wheels=" + intake.wheels
                + " ticks=" + robot.conveyorMot.getCurrentPosition() + " bedsUp=" + intake.bedsUp
                + " P=" + countPollen + " N=" + countNectar);
    }

    String practicePhase() { return shotPhase.name(); }

    // 0 = timed sensor control, 1 = hold gated, 2 = hold open.
    public static int GATE_FORCE = 0;

    private void servicePollenGate() {
        boolean open = isPollenGateOpen();
        robot.gatePollen.setPosition(open ? pollenRestPosition : pollenGatePosition);
        if (benchLog.due(currentState.name(), open, isPassOpen(), countPollen, countNectar,
                receiving ? vision.intakeColL() : 0, receiving ? vision.intakeColR() : 0, quietHiveLog())) {
            benchLog.write("intake=" + robot.intakeMot.getPower() + " belt=" + robot.conveyorMot.getPower()
                    + " feeding=" + (flowing || (shotOwnsBelt() && (!pacedNectar || nectarFeed.running()))) + " rpm="
                    + Math.round(RobotHardware.ticksPerSecToRpm(vPollenTps)) + "/"
                    + Math.round(RobotHardware.ticksPerSecToRpm(vNectarTps))
                    + " target=" + Math.round(RobotHardware.ticksPerSecToRpm(targetPollenTps))
                    + "/" + Math.round(RobotHardware.ticksPerSecToRpm(targetNectarTps))
                    + " standby=" + standbyActive
                    + " bedCmd=" + lastConveyorPollen + "/" + lastConveyorNectar
                    + " hoodCmd=" + robot.hoodPollen.getPosition() + "/" + robot.hoodNectar.getPosition()
                    + (setupLane==BallToShoot.NONE ? "" : " phase="+(isShotLoading() ? "LOAD" :
                    setupVolley ? (flowing ? "VOLLEY_FEED" : "VOLLEY_WAIT") : shotPhase.name())+" wheelTicks="+rawPosP+"/"+rawPosN
                    +" beltTicks="+robot.conveyorMot.getCurrentPosition()+" wheelAmps="
                    +(setupLane==BallToShoot.POLLEN?robot.pollenShootingMot:robot.nectarShootingMot).getCurrent(CurrentUnit.AMPS))
                    + " loopMs=" + loopMsAvg + " worstMs=" + loopMsWorst
                    + " turretDeg=" + turret.getCommandedDeg()
                    + (fixedStationTrial ? " turretEncDeg=" + turret.getMeasuredDeg()
                            + " turretErrorDeg=" + turret.getSlipDeg()
                            + " turretSettled=" + turret.isSettled()
                            + " volleyReferenceDeg=" + turret.getVolleyReferenceDeg()
                            + " turretServo=" + robot.turretRot.getPosition() : "")
                    + " status=" + operationStatus
                    + (receiving ? " mm=" + vision.intakeDistL() + "/" + vision.intakeDistR()
                    + " rawMm=" + vision.rawIntakeL() + "/" + vision.rawIntakeR()
                    + " armed=" + intake.leftArmed() + "/" + intake.rightArmed()
                    + " phase=" + intake.status() + " beds=" + bedPmmL + "/" + bedPmmR + "/" + bedNmmL + "/" + bedNmmR : "")
                    + " pose=" + poseX + "/" + poseY + "/" + poseHeadingDeg
                    + " tag=" + vision.getRaisedTarget()
                    + (currentState == MechState.SHOOTING_HIVE || hiveTarget != null
                    ? " volley=" + volleyId + " exits=" + pollenExits + "/" + nectarExits
                    + " speedIps=" + speedInPerSec + " turnDps=" + turnDegPerSec
                    + " driveBusy=" + hiveDriveBusy + " aim=" + hiveAimStatus()
                    + " note=" + whyLine() : ""));
        }
    }

    public boolean isPollenGateOpen() {
        if (GATE_FORCE == 1) return false;
        if (GATE_FORCE == 2) return true;
        return intake.gateOpen(System.nanoTime() / 1000000L);
    }

    public boolean isPassOpen() { return intake.confirmedEntrance(); }
    public int getPassEpisodes() { return intake.episodes; }
    public int getPassUnclassified() { return intake.unread; }
    public int getRejected() { return intake.rejected; }
    public void resetPassTally() { intake.episodes = intake.unread = intake.rejected = 0; }
    public String lastIntakeEvent() { return lastIntakeEvent; }
    public String intakeSensors() {
        return vision.entranceSummary(intake.leftArmed(), intake.rightArmed());
    }
    public String intakeStatus() {
        if (queuedState != null) return intake.status() + " -> " + queuedState;
        if (storageBusy() || waitingForColor()) return intake.status();
        if (totalBalls() >= 4) return "FULL";
        return receiving ? "COLLECTING" : "IDLE";
    }

    private boolean previewRequested, previewNectar;
    private double previewTurret, previewHood;

    /** One idle update only. The caller must explicitly renew this before each update. */
    public void previewCalibrationAim(boolean nectar, double turretDeg, double hoodDeg) {
        previewRequested = true;
        previewNectar = nectar;
        previewTurret = turretDeg;
        previewHood = hoodDeg;
    }

    private boolean applyCalibrationAim() {
        if (!previewRequested || currentState != MechState.IDLE || !turret.isHomed()
                || turret.isZeroing() || storageBusy() || isShotLoading() || bedDropActive
                || activeConveyor != ConveyorType.NONE || queuedState != null
                || !(Math.abs(previewTurret) <= Math.min(105, TurretController.TURRET_LIMIT_DEG))
                || !(previewHood >= HoodMap.HOOD_MIN_DEG && previewHood <= HoodMap.HOOD_MAX_DEG))
            return false;
        turret.setTurretDeg(previewTurret);
        robot.hoodPollen.setPosition(previewNectar ? HoodMap.POLLEN_INIT_POS : HoodMap.pollenPos(previewHood));
        robot.hoodNectar.setPosition(previewNectar ? HoodMap.nectarPos(previewHood) : HoodMap.NECTAR_INIT_POS);
        return true;
    }

    private void parkUnusedHoods() {
        boolean shooting = isShootingState(currentState) && operationStatus == OperationStatus.RUNNING;
        if (!shooting || targetPollenTps <= 0)
            robot.hoodPollen.setPosition(HoodMap.POLLEN_INIT_POS);
        if (!shooting || targetNectarTps <= 0)
            robot.hoodNectar.setPosition(HoodMap.NECTAR_INIT_POS);
    }

    private void serviceIntake() {
        if (!deployDone || activeConveyor != ConveyorType.NONE || bedDropActive) {
            stopIntake();
            return;
        }
        boolean flower = currentState != MechState.INTAKE_FIELD;
        boolean empty = flower && !storageBusy() && !waitingForColor() && vision.getFlowerPollenCount() == 0;
        boolean full = totalBalls() >= 4 && !storageBusy();
        operationStatus = full ? OperationStatus.ROBOT_FULL :
                empty ? OperationStatus.FLOWER_EMPTY : OperationStatus.RUNNING;
        if ((empty || full) && flower && currentState != MechState.INTAKE_FLOWER) {
            setState(currentState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                    ? MechState.SHOOTING_HIVE : MechState.SHOOTING_FLOWER_POLLEN);
            return;
        }
        receiving = queuedState == null && !full && !empty
                && (!flower || !poseValid || flowerRangeIn() <= FLOWER_INTAKE_IN);
        if (!flower && TIP_STOPS_INTAKE && vision.getRaisedTarget() != null
                && checkCellTipped(vision.getRaisedTarget())) receiving = false;

        int color = receiving && totalBalls() < 4 ? vision.ballColor(robot.sensorIntakeL, robot.sensorIntakeR,
                intake, this::stopIntake) : 0;
        int edges = 0;
        pollenBedSeen = nectarBedSeen = false;
        boolean sampleEdges=intake.needsBed() || (adaptiveIntake && intake.crossingPending());
        // Capture evidence even if an entrance trigger never arrives. These
        // snapshots are diagnostic only and never arm or count a bed crossing.
        boolean sampledBeds=sampleEdges || intake.checkPlacement();
        // A staged next Pollen can move while storage owns the shared belt.
        // Observe the beds during that interval without arming an edge or
        // changing inventory, so the next physical trial can distinguish
        // a second arrival from motion of the ball already being stored.
        if (adaptiveIntake && receiving && intake.storageTransaction() && !sampledBeds) {
            long now=System.nanoTime()/1000000L;
            if (now>=nextIdleBedSample) {
                sampledBeds=true;
                nextIdleBedSample=now+100;
            }
        }
        if (adaptiveIntake && receiving && !intake.busy() && !sampledBeds) {
            long now=System.nanoTime()/1000000L;
            if (now>=nextIdleBedSample) {
                sampledBeds=true;
                nextIdleBedSample=now+200;
            }
        }
        if (sampledBeds) {
            pollenBedSeen = vision.ballCheck(robot.sensorPollenL, robot.sensorPollenR);
            bedPmmL = vision.bedLastL(); bedPmmR = vision.bedLastR();
            nectarBedSeen = vision.ballCheck(robot.sensorNectarL, robot.sensorNectarR);
            bedNmmL = vision.bedLastL(); bedNmmR = vision.bedLastR();
            // Post-index distances are evidence only. Never arm a new crossing from them.
            if (sampleEdges) edges = intake.bedEdges(bedPmmL, bedPmmR, bedNmmL, bedNmmR,
                    VisionController.DISTANCE_BED_MM);
        }
        int rejected = intake.rejected;
        long intakeMs = System.nanoTime() / 1000000L;
        if (intake.recoverSeek(intakeMs, seekHeld && receiving && currentState == MechState.INTAKE_FIELD, color)) {
            lastIntakeEvent = "Unread entrance cleared";
            logSeek("rearmed after clear " + intakeSensors());
        } else if (rejected != intake.rejected) {
            logSeek("unread roller retry " + vision.intakeRaw());
        }
        String prior=adaptiveIntake?intake.status():"";
        boolean wasIndexing=intake.positionIndex();
        int beltTicks=robot.conveyorMot.getCurrentPosition();
        if (adaptiveIntake) intakeDecisionMs=intakeMs;
        int confirmed = intake.update(intakeMs, receiving, color,
                allianceTeamNectar(), GATE_FORCE, countPollen, countNectar,
                edges, beltTicks, pollenGateTimer);
        if (confirmed == 1) countPollen++;
        else if (confirmed != 0) countNectar++;
        if (confirmed != 0) lastIntakeEvent = "Bed confirmed " + VisionController.colorName(confirmed);
        if (rejected != intake.rejected) lastIntakeEvent = "Rejected ball";
        int unverified=intake.unverifiedBedArrival(intakeMs,sampledBeds,receiving,totalBalls(),
                bedPmmL,bedPmmR,bedNmmL,bedNmmR);
        if(unverified!=0) {
            intake.stopUnverifiedBed(unverified);
            lastIntakeEvent=intake.practiceEvent;
        }
        setIntakePower(intake.roller);
        conveyorPollen(intake.bedsUp ? 1 : 0);
        conveyorNectar(intake.bedsUp ? 1 : 0);
        if (intake.positionIndex() && !wasIndexing) {
            if (robot.conveyorMot instanceof DcMotorEx) {
                DcMotorEx belt = (DcMotorEx) robot.conveyorMot;
                previousIndexTolerance = belt.getTargetPositionTolerance();
                belt.setTargetPositionTolerance(IntakeController.INDEX_TOLERANCE);
                if (intake.practicePollenTicks()<=200) {
                    previousIndexGains = belt.getPIDFCoefficients(DcMotor.RunMode.RUN_TO_POSITION);
                    belt.setPositionPIDFCoefficients(16);
                }
            }
            robot.conveyorMot.setTargetPosition(intake.indexTarget());
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        } else if (wasIndexing && !intake.positionIndex()) {
            robot.conveyorMot.setPower(0);
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            restoreIndexTolerance();
        }
        robot.conveyorMot.setPower(intake.belt);
        robot.pollenShootingMot.setPower(intake.wheels);
        robot.nectarShootingMot.setPower(intake.wheels);
        if (adaptiveIntake) {
            if (!intake.practiceEvent.isEmpty()) lastIntakeEvent=intake.practiceEvent;
            String entrance=receiving && !full
                    ? vision.rawIntakeL()+","+vision.rawIntakeR()+","+vision.intakeColL()+","+vision.intakeColR()
                    : ",,,";
            String beds=sampledBeds?bedPmmL+","+bedPmmR+","+bedNmmL+","+bedNmmR:",,,";
            intakeSample=prior+" > "+intake.status()+","+entrance+","+color+","+beds+","+edges+","
                    +intake.roller+","+intake.belt+","+isPollenGateOpen()+","+countPollen+","+countNectar+","
                    +(!intake.practiceEvent.isEmpty()?intake.practiceEvent:
                            confirmed!=0?"BED_"+VisionController.colorName(confirmed):"")
                    +","+lastConveyorPollen+","+lastConveyorNectar+","+intake.wheels+","+intake.wheels
                    +","+beltTicks+","+rawPosP+","+rawPosN+","+RobotHardware.ticksPerSecToRpm(vPollenTps)
                    +","+RobotHardware.ticksPerSecToRpm(vNectarTps)
                    +","+robot.conveyorMot.getMode()+","+(intake.positionIndex() || intake.checkPlacement()
                            ? Integer.toString(intake.indexTarget()) : "")
                    +","+bedPollenPos(lastConveyorPollen==1)+","+bedNectarPos(lastConveyorNectar==1);
        }
    }
    private int totalBalls() { return countNectar + countPollen; }

    private static boolean isIntakeState(MechState s) {
        return s == MechState.INTAKE_FIELD || s == MechState.INTAKE_FLOWER
                || s == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || s == MechState.INTAKE_FLOWER_SHOOT_FLOWER;
    }

    public static boolean BALL_VISION_BY_STATE = true;

    private void serviceBallVision() {
        if (!BALL_VISION_BY_STATE) { vision.setBallDetectionEnabled(true); return; }
        vision.setBallDetectionEnabled(
                currentState == MechState.INTAKE_FIELD
                || currentState == MechState.INTAKE_FLOWER
                || currentState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || currentState == MechState.INTAKE_FLOWER_SHOOT_FLOWER);
    }

    private void scoopTo(double pos) {
        if (!deployDone) return;
        robot.flowerIntake.setPosition(pos);
    }

    private double lastScoopCommand = Double.NaN;
    private void serviceScoop() {
        if (!deployDone) return;

        boolean noPose = !poseValid;
        double r = flowerRangeIn();
        boolean know = !Double.isNaN(r);
        boolean collecting = currentState == MechState.INTAKE_FLOWER
                || currentState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || currentState == MechState.INTAKE_FLOWER_SHOOT_FLOWER;

        boolean nearEnough = noPose || (know && r <= FLOWER_DEPLOY_IN);
        boolean wellClear  = noPose ? false : (!know || r > FLOWER_RETRACT_IN);

        boolean atFlower = noPose || (know && r <= FLOWER_INTAKE_IN);

        // Only retain the previous position during an active approach.
        if (manualScoop && totalBalls() < 4 && (currentState==MechState.IDLE || currentState==MechState.INTAKE_FIELD))
            scoopTo(FLOWER_SCOOP);
        else if (!collecting || wellClear || (!receiving && (operationStatus == OperationStatus.FLOWER_EMPTY
                || operationStatus == OperationStatus.ROBOT_FULL))) scoopTo(FLOWER_REST);
        else if (nearEnough) scoopTo(atFlower ? scoopDitherPos() : FLOWER_SCOOP);
        double cmd = robot.flowerIntake.getPosition();
        if (cmd != lastScoopCommand) {
            lastScoopCommand = cmd;
            benchLog.event("SCOOP cmd=" + cmd + " rangeIn=" + r + " state=" + currentState);
        }
    }

    // Match pickup and the two calibration modes share the same endpoints.
    public static double scoopDitherPos() {
        if (!SCOOP_DITHER || SCOOP_DITHER_MS <= 0) return FLOWER_SCOOP;
        boolean lifted = ((System.nanoTime() / 1000000L / SCOOP_DITHER_MS) & 1L) == 1L;
        return lifted ? FLOWER_SHAKE_END : FLOWER_SCOOP;
    }


    public boolean isDeployed() { return deployDone; }

    private void stopEmptyShooters() {
        // A bench trial commands only its selected wheel, even with zero inventory.
        if (setupLane != BallToShoot.NONE) return;
        if (countPollen <= 0 && targetPollenTps != 0) {
            robot.pollenShootingMot.setVelocity(0);
            targetPollenTps = 0;
        }
        if (countNectar <= 0 && targetNectarTps != 0) {
            robot.nectarShootingMot.setVelocity(0);
            targetNectarTps = 0;
        }
    }

    private void stopShooterMotors() {
        standbyActive = false;
        preSpinning = false;
        robot.nectarShootingMot.setVelocity(0);
        robot.pollenShootingMot.setVelocity(0);
        targetPollenTps = 0; targetNectarTps = 0;
    }

    public MechState getState() { return currentState; }
    public MechState getPreviousState() { return previousState; }
    public OperationStatus getOperationStatus() { return operationStatus; }
    public boolean isOperationComplete() {
        return operationStatus != OperationStatus.RUNNING
                && operationStatus != OperationStatus.NOT_STARTED;
    }

    public void stopAll() {
        turret.clearVolleyAim();
        setPreloadReverse(null);
        previewRequested = false;
        shotLoad.cancel();
        queuedState = null;
        intake.cancel();
        vision.resetIntakeColorEvidence();
        standby.cancel();
        driveWarm = receiving = bedDropActive = false;
        setBedsUp();
        robot.gatePollen.setPosition(pollenGatePosition);
        flowing = false;
        stopIntake(); stopShooterMotors(); robot.conveyorMot.setPower(0);
        parkUnusedHoods();
        scoopTo(FLOWER_REST);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        restoreIndexTolerance();
        activeConveyor = ConveyorType.NONE; conveyorTargetPosition = -1;
        operationStatus = OperationStatus.CANCELLED;
    }

    public static boolean COMPACT_TELEMETRY = true;

    private String whyLine() {
        if (isShotLoading()) return cellCalibrationTrial && !shotNote.isEmpty()
                ? shotNote : "loading before spin-up";
        if (!turret.isHomed())      return "turret NOT HOMED";
        if (currentState == MechState.SHOOTING_HIVE && !shotNote.isEmpty())
            return flowing ? "FIRING" : shotNote;
        if (!deployDone)            return "arm still stowed";
        if (flowing)                return "FIRING";
        if (shotPhase != ShotPhase.IDLE) return shotPhase + " " + activeShotBall;
        if (cellTipped)             return "CELL TIPPED - reposition";
        if (!poseValid)             return "no pose";
        if (totalBalls() <= 0)      return "empty";
        if (!shotNote.isEmpty())    return shotNote;
        if (standbyActive)         return "Drive standby";
        if (!inFiringPosition())    return "not in a hive zone for this target";
        if (!steadyOrDisabled())
            return String.format("moving %.1f in/s - holding", speedInPerSec);
        if (preSpinning)            return "pre-spun, ready";
        return "ready";
    }

    // Bare numbers only: the dashboard graphs a value it can parse. Keys
    // are prefixed by unit so one plot never mixes scales:
    // deg rpm tps in mm sv lvl n ms A tk.
    public static boolean GRAPH_TELEMETRY = true;

    // One packet per loop carries text, numbers and the field overlay. The
    // dashboard keeps only the newest packet, so a second sender would make
    // the panels alternate.
    public static boolean DASHBOARD_FIELD = true;
    public static double ROBOT_LEN_IN = 18.0, ROBOT_WID_IN = 18.0;
    public static double ARROW_LEN_IN = 5.0;
    private TelemetryPacket dash;

    private void t(String key, Object value) {
        telemetry.addData(key, value);
        if (dash != null) dash.put(key.trim(), value);
    }

    private void t(String key, String fmt, Object... args) {
        String v = String.format(Locale.US, fmt, args);
        telemetry.addData(key, v);
        if (dash != null) dash.put(key.trim(), v);
    }

    // The dashboard field is 144 in square centred on 0, so -72..+72.
    // Pedro poses are 0..144 from a corner. Without this the robot lands
    // a whole quadrant away.
    public static double FIELD_OFFSET_IN = 72.0;

    // Empty = leave the dashboard's own backdrop. Otherwise a square image
    // under TeamCode/src/main/assets/images/, drawn before the robot.
    public static String FIELD_IMAGE = "/images/biobuzz.png";
    public static double FIELD_IMAGE_ROT_DEG = 0;

    private static boolean haveFieldImage() {
        return FIELD_IMAGE != null && !FIELD_IMAGE.isEmpty();
    }

    // The dashboard seeds every packet with its own season field and grid.
    // Suppress that when we are drawing our own, or ours lands underneath
    // whatever the client happens to ship.
    public static TelemetryPacket newPacket() {
        return new TelemetryPacket(!haveFieldImage());
    }

    // Images use the PAGE frame: origin top-left of the field square, +x
    // right, +y down, inches. That is the dashboard's own default and does
    // not depend on the canvas transform.
    public static void drawFieldImage(Canvas f) {
        if (!haveFieldImage()) return;
        if (FIELD_IMAGE_ROT_DEG == 0) {
            f.drawImage(FIELD_IMAGE, 0, 0, 144, 144);
        } else {
            f.drawImage(FIELD_IMAGE, 0, 0, 144, 144,
                    Math.toRadians(FIELD_IMAGE_ROT_DEG), 72, 72, true);
        }
    }

    // Pedro: 0,0 at the bottom-left of the field image, +x right, +y up.
    // Dashboard canvas: 0,0 at the centre, +x up the screen, +y left.
    public static double fieldCx(double pedroY) { return pedroY - FIELD_OFFSET_IN; }
    public static double fieldCy(double pedroX) { return FIELD_OFFSET_IN - pedroX; }
    public static double fieldCdeg(double headingDeg) { return headingDeg - 90.0; }

    public static void strokeFieldCircle(Canvas f, double x, double y, double r) {
        f.strokeCircle(fieldCx(y), fieldCy(x), r);
    }

    public static void drawRobotOn(Canvas f, double x, double y,
                                   double headingDeg, boolean valid) {
        f.setStroke(valid ? "#4CAF50" : "#9E9E9E").setStrokeWidth(1);
        f.setTranslation(fieldCx(y), fieldCy(x));
        f.setRotation(Math.toRadians(fieldCdeg(headingDeg)));
        f.strokeRect(-ROBOT_LEN_IN / 2, -ROBOT_WID_IN / 2, ROBOT_LEN_IN, ROBOT_WID_IN);
        double tip = ROBOT_LEN_IN / 2 + ARROW_LEN_IN;
        double barb = ARROW_LEN_IN * 0.9;
        f.strokeLine(0, 0, tip, 0);
        f.strokeLine(tip, 0, tip - barb, barb * 0.6);
        f.strokeLine(tip, 0, tip - barb, -barb * 0.6);
        f.setRotation(0);
        f.setTranslation(0, 0);
    }

    private void drawField() {
        if (dash == null) return;
        Canvas f = dash.fieldOverlay();
        drawFieldImage(f);
        drawRobotOn(f, poseX, poseY, poseHeadingDeg, poseValid);
    }

    // One-liner for opmodes that have a pose but no MechController.
    public static void sendField(double x, double y, double headingDeg) {
        if (!DASHBOARD_FIELD) return;
        TelemetryPacket pk = newPacket();
        pk.put("in_x", x);
        pk.put("in_y", y);
        pk.put("deg_heading", headingDeg);
        Canvas f = pk.fieldOverlay();
        drawFieldImage(f);
        drawRobotOn(f, x, y, headingDeg, true);
        FtcDashboard.getInstance().sendTelemetryPacket(pk);
    }

    // For INIT, where loop() and so allTelemetry have not run yet.
    public void dashboardField() {
        if (!DASHBOARD_FIELD) return;
        dash = newPacket();
        dash.put("in_x", poseX);
        dash.put("in_y", poseY);
        dash.put("deg_heading", poseHeadingDeg);
        dash.put("n_poseValid", poseValid ? 1 : 0);
        drawField();
        FtcDashboard.getInstance().sendTelemetryPacket(dash);
        dash = null;
    }
    private double bedPmmL = 999, bedPmmR = 999, bedNmmL = 999, bedNmmR = 999;

    // Last polled value, not a fresh read: the beds are only read while
    // indexing, so these hold between passes rather than costing I2C.
    public double bedPollenMmL() { return bedPmmL; }
    public double bedPollenMmR() { return bedPmmR; }
    public double bedNectarMmL() { return bedNmmL; }
    public double bedNectarMmR() { return bedNmmR; }

    private void graphTelemetry() {
        if (!GRAPH_TELEMETRY) return;
        t("tps_P", vPollenTps);
        t("tps_N", vNectarTps);
        t("tps_Pset", targetPollenTps);
        t("tps_Nset", targetNectarTps);

        // Read back from the servo and wheel, so these hold on the flower
        // path too, not just when lastPlan is a hive solution.
        t("deg_hoodP", HoodMap.pollenDeg(robot.hoodPollen.getPosition()));
        t("deg_hoodN", HoodMap.nectarDeg(robot.hoodNectar.getPosition()));
        t("rpm_P", RobotHardware.ticksPerSecToRpm(vPollenTps));
        t("rpm_N", RobotHardware.ticksPerSecToRpm(vNectarTps));
        t("rpm_Pset", RobotHardware.ticksPerSecToRpm(targetPollenTps));
        t("rpm_Nset", RobotHardware.ticksPerSecToRpm(targetNectarTps));
        t("deg_turretCmd", turret.getCommandedDeg());
        t("deg_turretEnc", turret.getMeasuredDeg());

        // One turret, two solutions: the barrels sit either side of its axis.
        if (lastPlan != null && lastPlan.valid) {
            t("deg_turretPsol", lastPlan.pollen.turretDeg);
            t("deg_turretNsol", lastPlan.nectar.turretDeg);
            t("deg_hoodPsol", lastPlan.pollen.hoodDeg);
            t("deg_hoodNsol", lastPlan.nectar.hoodDeg);
            t("rpm_Psol", lastPlan.pollen.rpm);
            t("rpm_Nsol", lastPlan.nectar.rpm);
            t("in_rangeP", lastPlan.pollen.rangeIn);
            t("in_rangeN", lastPlan.nectar.rangeIn);
        }
        t("in_x", poseX);
        t("in_y", poseY);
        t("deg_heading", poseHeadingDeg);
        t("n_poseValid", poseValid ? 1 : 0);
        t("tps_dipP", pollenDepth);
        t("tps_dipN", nectarDepth);
        t("tps_dipThreshP", DIP_DROP_POLLEN);
        t("A_pollen", ampsP);
        t("tk_belt", robot.conveyorMot.getCurrentPosition());
        t("ms_loop", loopMsAvg);
        t("n_countP", countPollen);
        t("n_countN", countNectar);

        // Cached reads, not fresh ones: these are I2C and not bulk cached.
        // Bed values hold their last value while the beds are not polled.
        t("mm_intakeL", vision.intakeDistL());
        t("mm_intakeR", vision.intakeDistR());
        t("n_colL", vision.intakeColL());
        t("n_colR", vision.intakeColR());
        t("lvl_L", vision.intakeLvlL());
        t("lvl_R", vision.intakeLvlR());
        t("mm_bedPL", bedPmmL);
        t("mm_bedPR", bedPmmR);
        t("mm_bedNL", bedNmmL);
        t("mm_bedNR", bedNmmR);
        t("n_bedPseen", pollenBedSeen ? 1 : 0);
        t("n_bedNseen", nectarBedSeen ? 1 : 0);
        t("mm_bedGate", VisionController.DISTANCE_BED_MM);
        t("mm_intakeGate", VisionController.DISTANCE_INTAKE_MM);
        t("mm_intakeGateR", IntakeController.RIGHT_TRIGGER_MM);
        t("n_passOpen", isPassOpen() ? 1 : 0);
        t("n_passEps", intake.episodes);
        t("n_rejected", intake.rejected);

        // Nearest detected ball, for the range calibration on step 14.
        BallDetector.Detection gd = vision.nearestWantedBall(allianceTeamNectar());
        t("n_ballSeen", gd == null ? 0 : 1);
        t("in_ballRange", gd == null ? 0 : gd.rangeIn);
        t("deg_ballBearing", gd == null ? 0 : gd.bearingDeg);
        t("n_ballArea", gd == null ? 0 : gd.areaPx);

        t("sv_flower", robot.flowerIntake.getPosition());
        t("sv_bedP", robot.conveyorPollen.getPosition());
        t("sv_bedN", robot.conveyorNectar.getPosition());
        t("sv_gate", robot.gatePollen.getPosition());
        t("n_gateOpen", isPollenGateOpen() ? 1 : 0);
    }

    public void allTelemetry() {
        dash = DASHBOARD_FIELD ? newPacket() : null;
        t("STATE ", "%s / %s", currentState, operationStatus);
        t("BALLS ", "P%d N%d = %d/4    shots %d",
                countPollen, countNectar, totalBalls(), shotsCompleted);
        t("EXITS ", "now P%d N%d   total P%d N%d   trip P%.0f N%.0f   %s",
                pollenExits, nectarExits, pollenExitsTotal, nectarExitsTotal,
                DIP_DROP_POLLEN, DIP_DROP_NECTAR,
                COUNT_FLOW_BY_DIP ? "dip" : "belt");
        t("BELT G", "need %.0f%% of P%d N%d ticks   rejected P%d N%d   amps %s",
                DIP_MIN_BELT_FRAC * 100, TICKS_TO_SHOOT_POLLEN, TICKS_TO_SHOOT_NECTAR,
                beltShortP, beltShortN, DIP_USE_CURRENT ? "on" : "off");
        t("DEPTH ", "P noise %.0f / fired %.0f of %.0f   N noise %.0f / fired %.0f of %.0f",
                pollenDepthMax, pollenFireMax, DIP_DROP_POLLEN,
                nectarDepthMax, nectarFireMax, DIP_DROP_NECTAR);
        t("WHY   ", whyLine());
        ShotPlanner.Target seen = vision.getRaisedTarget();
        ShotPlanner.Target guess = seen != null
                ? null : shooter.hiveTargetForPosition(poseX, poseY);
        t("WHERE ", "%s    %s",
                poseValid ? String.format("%.0f,%.0f @%.0f",
                                          poseX, poseY, poseHeadingDeg)
                          : "POSE NOT SET",
                seen != null ? seen + " (tag)"
                             : (guess == null ? "none (no hive zone)"
                                              : guess + " (by zone)"));
        t("VISION", "%d tags [%s] %d ours   lock %d/%d   flower %d  pipe %d",
                vision.getRawTagCount(),
                vision.getLastRawIds().isEmpty() ? "-" : vision.getLastRawIds(),
                vision.getVisibleTagCount(),
                vision.getCandidateFrames(), VisionController.REQUIRED_STABLE_FRAMES,
                vision.getFlowerPollenCount(), vision.getCurrentPipeline());
        t("GATE  ", "%s  %.3f",
                isPollenGateOpen() ? "OPEN for nectar" : "gated",
                isPollenGateOpen() ? pollenRestPosition : pollenGatePosition);
        t("BELT  ", "beds P:%s N:%s   idx %s%s",
                pollenBedSeen ? "BALL" : "-", nectarBedSeen ? "BALL" : "-",
                activeConveyor,
                activeConveyor != ConveyorType.NONE
                        ? " busy " + robot.conveyorMot.isBusy()
                        : (totalBalls() >= 4 ? " BLOCKED:full"
                           : flowing ? " BLOCKED:flowing" : ""));
        double tEnc = turret.getMeasuredDeg();
        t("TURRET", "cmd %+.1f   enc %s   %s",
                turret.getCommandedDeg(),
                Double.isNaN(tEnc) ? "-" : String.format(Locale.US, "%+.1f", tEnc),
                turret.isSettled() ? "settled" : "moving");
        t("LOOP  ", "%.1fms  %.0fHz   worst %.0f",
                loopMsAvg, loopMsAvg > 0 ? 1000.0 / loopMsAvg : 0, loopMsWorst);

        if (isIntakeState(currentState)) t("INTAKE", intakeStatus());
        if (currentState == MechState.INTAKE_FIELD) {
            BallDetector.Detection d = vision.nearestWantedBall(allianceTeamNectar());
            t("BALL", d == null
                    ? "none in view"
                    : String.format("%s  %.0f in  %+.0f deg", d.type, d.rangeIn, d.bearingDeg));
        }
        if (currentState == MechState.INTAKE_FLOWER
                || currentState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || currentState == MechState.INTAKE_FLOWER_SHOOT_FLOWER) {
            double[] f = shooter.flowerTargetForPosition(poseX, poseY);
            double fr = flowerRangeIn();
            t("FLOWER", f == null
                    ? "not in any flower zone"
                    : String.format("%.0f,%.0f   %.1f in   %s", f[0], f[1], fr,
                            fr <= FLOWER_INTAKE_IN
                              ? (SCOOP_DITHER ? "scoop+intake SHAKING" : "scoop+intake")
                          : fr <= FLOWER_DEPLOY_IN ? "scoop only"
                          : fr >  FLOWER_RETRACT_IN ? "folded" : "holding"));
        }

        String alerts = "";
        if (cellTipped)                 alerts += "[CELL TIPPED] ";
        if (!turret.isHomed())          alerts += "[TURRET NOT HOMED] ";
        if (!deployDone)   alerts += "[ARM STOWED] ";
        if (!HoodMap.pollenRangeFits()) alerts += "[POLLEN HOOD CLAMPED] ";
        if (!HoodMap.nectarRangeFits()) alerts += "[NECTAR HOOD CLAMPED] ";
        if (!alerts.isEmpty()) t("!!    ", alerts.trim());

        graphTelemetry();

        if (COMPACT_TELEMETRY) {
            sendDash();
            telemetry.update();
            return;
        }

        // ---- full diagnostic page ------------------------------------------
        telemetry.addLine();
        t("GATE  ", "%s   %.1f in/s  %.1f deg/s  %s",
                inFiringPosition() ? "in zone" : "no zone/target",
                speedInPerSec, turnDegPerSec,
                isSteadyEnoughToFire() ? "steady" : "MOVING");
        if (lastPlan != null && lastPlan.valid) {
            t("POLLEN", "%.1f in  hood %.0f  %.0f rpm  turret %.1f",
                    lastPlan.pollen.rangeIn, lastPlan.pollen.hoodDeg,
                    lastPlan.pollen.rpm, lastPlan.pollen.turretDeg);
            t("NECTAR", "%.1f in  hood %.0f  %.0f rpm  turret %.1f",
                    lastPlan.nectar.rangeIn, lastPlan.nectar.hoodDeg,
                    lastPlan.nectar.rpm, lastPlan.nectar.turretDeg);
            t("MODE  ", "%s   yaw %.1f", lastPlan.mode, lastPlan.yawDeg);
        } else {
            t("PLAN  ", "none");
        }
        t("CELL  ", "%d N + %d P = %d/%d",
                cellNectarIn, cellPollenIn, cellPoints(), CELL_TIP_THRESHOLD);
        t("BLOCKED", beltBlockReason());
        if (!shotNote.isEmpty()) t("NOTE  ", shotNote);
        turret.addTelemetry(telemetry);
        // Do not call pinpoint.update() here; PedroPathing/localizer owns it.
        robot.addPinpointTelemetry(telemetry);
        sendDash();
        telemetry.update();
    }

    private void sendDash() {
        if (dash == null) return;
        drawField();
        FtcDashboard.getInstance().sendTelemetryPacket(dash);
        dash = null;
    }
}
