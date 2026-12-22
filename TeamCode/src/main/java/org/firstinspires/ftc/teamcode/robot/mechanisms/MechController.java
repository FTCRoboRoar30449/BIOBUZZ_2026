package org.firstinspires.ftc.teamcode.robot.mechanisms;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeCycle;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeProfile;
import org.firstinspires.ftc.teamcode.robot.intake.NectarGate;
import org.firstinspires.ftc.teamcode.robot.shooter.HoodMap;
import org.firstinspires.ftc.teamcode.robot.shooter.ShooterAdapter;
import org.firstinspires.ftc.teamcode.robot.turret.TurretController;
import org.firstinspires.ftc.teamcode.robot.vision.BallDetector;
import org.firstinspires.ftc.teamcode.robot.vision.VisionController;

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
    private final ShooterAdapter shooter;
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
    public static long NECTAR_FEED_RUN_MS = IntakeProfile.NECTAR_FEED_MS;
    public static double NECTAR_BED_MM = IntakeProfile.NECTAR_BED_MM;

    public static boolean INDEX_BY_TICKS = true;
    public static long INDEX_RUN_MS = 500;
    public static long INDEX_TIMEOUT_MS = 1500;
    public static final int MAX_CONVEYOR_ROTATION = 300;
    public static double BED_POLLEN_ENGAGED    = 0.7800;
    public static double BED_POLLEN_DISENGAGED = 0.5400;
    public static double BED_NECTAR_ENGAGED    = 0.2900;
    public static double BED_NECTAR_DISENGAGED = 0.4830;

    public static long REVERSE_INTAKE_TIME_MS = 700;
    private static final long SENSOR_CLEAR_TIMEOUT_MS = 1800;
    public static double CONVEYOR_POWER = IntakeProfile.INDEXER;
    public static double INTAKE_POWER = IntakeCycle.POWER_PERCENT / 100.0;
    public static double FULL_HOLD_POWER = IntakeProfile.HOLD;
    public static double SHOOTER_REVERSE_POWER = IntakeProfile.REVERSE;
    public static long BED_ADVANCE_MS = IntakeProfile.ADVANCE_MS;
    public static double NECTAR_CONVEYOR_POWER = IntakeProfile.INDEXER;
    public static double NECTAR_REVERSE_POWER = IntakeProfile.REVERSE;
    public static long NECTAR_ADVANCE_MS = IntakeProfile.ADVANCE_MS;
    private boolean collectingNectar;
    private final IntakeProfile.ReverseHold reverseHold = new IntakeProfile.ReverseHold();
    private final IntakeCycle cycle = new IntakeCycle();
    public boolean waitingForColor() { return cycle.waiting(); }
    private boolean receiving, stagingBelt, reversingWheels;
    private long advanceUntil;
    private boolean fourthClearing;
    private String lastIntakeEvent = "No ball detected";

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
    private static final long SHOOTER_FEED_TIMEOUT_MS = 2500;
    public static long SHOOTER_RECOVER_MS = 1750;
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
    public static double pollenGatePosition = NectarGate.CLOSED;
    public static double pollenRestPosition = NectarGate.OPEN;
    public static long pollenGateTimer = NectarGate.DEFAULT_HOLD_MS;

    // Solved for the 21.5 in rim at FLOWER_COLLECT_IN, 70 deg arrival.
    public static double FLOWER_HOOD_DEG = 75.3;
    public static double FLOWER_POLLEN_RPM = 1620.0;
    public static double FLOWER_NECTAR_RPM = 1618.0;

    // turretDegToPoint aims from the robot centre; the barrels sit
    // +-AXIS_LAT off it, which is ~20 deg each way at flower range.
    public static double FLOWER_AIM_TRIM_POLLEN = 19.7;
    public static double FLOWER_AIM_TRIM_NECTAR = -19.6;

    public static double flowerAimTrim(boolean nectar) {
        return nectar ? FLOWER_AIM_TRIM_NECTAR : FLOWER_AIM_TRIM_POLLEN;
    }

    // ---- inventory ---------------------------------------------------------
    public int countNectar = 0, countPollen = 0;

    public int cellNectarIn = 0, cellPollenIn = 0;
    public static int CELL_NECTAR_VALUE = 4;
    public static int CELL_POLLEN_VALUE = 3;
    public static int CELL_TIP_THRESHOLD = 24;
    private ShooterAdapter.Target lastKnownTarget = null;

    private int lastConveyorNectar = -1, lastConveyorPollen = -1;
    private ConveyorType activeConveyor = ConveyorType.NONE;
    private int conveyorTargetPosition = -1;
    private long reverseStartMs = 0, wrongBallClearStartMs = 0;
    private boolean reversingWrongBall = false, waitingForWrongBallClear = false;
    private boolean pollenBedSeen = false, nectarBedSeen = false;
    private int pollenRetries = 0, nectarRetries = 0;
    private static final int MAX_CLEAR_RETRIES = 3;
    private long lastCountMs = 0;
    public static long COUNT_COOLDOWN_MS = 350;

    // ---- last computed plan, for telemetry --------------------------------
    private ShooterAdapter.FirePlan lastPlan = null;
    private String shotNote = "";
    private final HiveGuard hiveGuard = new HiveGuard();
    public static long HIVE_STEADY_MS = 150, HIVE_READY_MS = 80;
    private boolean hiveDriveBusy, hivePoseAvailable = true;
    private ShooterAdapter.Target hiveTarget;
    private ShooterAdapter.Target requiredHiveSide;
    public void requireHiveSide(ShooterAdapter.Target side) { requiredHiveSide = side; }
    private int volleyId;

    public void setHiveDriveState(boolean available, boolean busy) {
        hivePoseAvailable = available;
        hiveDriveBusy = busy;
    }

    private boolean hiveMoving() {
        return hiveDriveBusy || !steadyOrDisabled();
    }

    private boolean canReach(ShooterAdapter.FirePlan plan) {
        return HiveGuard.reachable(plan, TurretController.TURRET_LIMIT_DEG);
    }

    private String travelNote(ShooterAdapter.FirePlan plan) {
        double angle = plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS ? plan.sharedTurretDeg
                : plan.pollen.valid && Math.abs(plan.pollen.turretDeg) > TurretController.TURRET_LIMIT_DEG
                ? plan.pollen.turretDeg : plan.nectar.turretDeg;
        return String.format(Locale.US, "Turn chassis: need %.1f deg, limit +/-%.1f",
                angle, TurretController.TURRET_LIMIT_DEG);
    }

    private static String laneAim(ShooterAdapter.Shot s) {
        return !s.valid ? "-" : String.format(Locale.US, "%.2fin/%d/%.1fdeg/%.1fdeg",
                s.rangeIn, Math.round(s.rangeIn), s.hoodDeg, s.turretDeg);
    }

    public String hiveAimStatus() {
        if (lastPlan == null || !lastPlan.valid) return "No current plan";
        return hiveTarget + " " + lastPlan.mode + " P=" + laneAim(lastPlan.pollen)
                + " N=" + laneAim(lastPlan.nectar)
                + (lastPlan.mode == ShooterAdapter.FireMode.SIMULTANEOUS
                ? String.format(Locale.US, " shared=%.1f", lastPlan.sharedTurretDeg) : "");
    }

    private long cycleStartMs = 0;
    private long lastAimMs = 0, lastSpinMs = 0, lastFeedMs = 0, lastCycleMs = 0;

    private long lastLoopMs = 0;
    private double loopMsAvg = 0;
    private double loopMsWorst = 0;

    public MechController(RobotHardware robot, VisionController vision,
                          ShooterAdapter shooter, TurretController turret) {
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
                double dh = Math.abs(ShooterAdapter.wrap180(headingDeg - poseHeadingDeg));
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

    public void update() {
        update(ConveyorType.NONE);
    }

    private boolean holdIndexPollenBed;

    public void updateIndexIntake() {
        // INDEX holds the bed through color waits, settle pulses and belt advances.
        holdIndexPollenBed = true;
        try {
            conveyorPollen(1);
            update();
        } finally {
            holdIndexPollenBed = false;
        }
    }

    // Only the current CellShot intake loop overrides inventory-based wheel selection.
    public void updateCellShotIntake(boolean nectar) {
        update(nectar ? ConveyorType.NECTAR : ConveyorType.POLLEN);
    }

    private void update(ConveyorType benchLane) {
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
        rawPosP = robot.pollenShootingMot.getCurrentPosition();
        rawPosN = robot.nectarShootingMot.getCurrentPosition();
        rawPosMs = sampleMs;
        servicePollenCurrent(sampleMs);

        // Hive Drive commands only the explicit G1 pivot. Its L/R and tunnel
        // sensors are independent of camera tracking and automatic homing.
        turret.update();
        if (!explicitHiveShots) {
            vision.updateRaisedTarget();
            vision.serviceDashboardStream();
            serviceBallVision();
        }

        receiving = false;
        lastPlan = null;
        hiveTarget = null;
        handleMechState(this.currentState);
        serviceDeploy(nowMs);
        serviceBedDrop(nowMs);
        serviceSettlePulse(nowMs);
        serviceScoop();
        serviceIntakeProfile(System.currentTimeMillis(), benchLane);
        if (!receiving) nectarGate.rearm();
        servicePollenGate();
        stopEmptyShooters();

        serviceExitDetect();

        serviceConveyorCompletion();
        updateConveyor();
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
        if (!flowing && settleType == ConveyorType.NONE) setBedsUp();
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
        nectarGate.reset();
        robot.gatePollen.setPosition(pollenGatePosition);

        deployDone = armAlreadyDeployed;
        if (deployDone) scoopTo(FLOWER_REST);
    }

    public MechState getCurrentState() { return currentState; }

    public void setState(MechState newState) {
        if (newState == null || newState == currentState) return;
        if (matchVolley != null) {
            stopFeedConveyor();
            stopShooterMotors();
            setBedsUp();
            matchVolley = null;
        }
        if (standbyActive) {
            // Hand off to hive aim without a zero-speed pulse. Other modes own their own motors.
            if (newState != MechState.SHOOTING_HIVE) stopShooterMotors();
            standbyActive = false;
        }
        // A ball still in the gate when intake ends never sees its episode
        // close, so bank it here: auto hands off mid-pass, and cell shot's Y
        // is momentary.
        if (isIntakeState(currentState) && !isIntakeState(newState)) flushPass();
        if (isIntakeState(currentState)) {
            stopStaging();
            if (!bedDropActive && activeConveyor == ConveyorType.NONE) setBedsUp();
        }
        stopIntake();
        cycle.reset();
        advanceUntil = 0;
        collectingNectar = false;
        fourthClearing = false;
        onStateExit(currentState, newState);
        setupLane = BallToShoot.NONE;
        setupReadySince = -1;
        previousState = currentState;
        currentState = newState;
        resetIntakeTracking();
        shotPhase = ShotPhase.IDLE;
        activeShotBall = BallToShoot.NONE;
        shotsCompleted = 0;
        shotNote = "";
        preSpinning = false;
        haltFlow();
        cellTipped = false;
        pollenExits = 0; nectarExits = 0;
        pollenExitsAtArm = 0; nectarExitsAtArm = 0;
        pollenDipLow = true; nectarDipLow = true;
        rateP = 0; rateN = 0; histNP = 0; histNN = 0; pendP = false; pendN = false;
        pollenDepth = 0; nectarDepth = 0;
        lastDipMs = 0;
        resetIntakeDebounce();
        if (newState == MechState.SHOOTING_HIVE) {
            activeConveyor = ConveyorType.NONE;
            conveyorTargetPosition = -1;
            stopFeedConveyor();
        }
        if (newState == MechState.IDLE) {
            nectarGate.reset();
            stopIntake(); stopShooterMotors(); stopFeedConveyor();
            operationStatus = OperationStatus.CANCELLED;
        } else if (newState == MechState.START) {
            operationStatus = OperationStatus.NOT_STARTED;
        } else {
            operationStatus = OperationStatus.RUNNING;
            if (newState == MechState.SHOOTING_HIVE && !explicitHiveShots) vision.startHiveAprilTagPipeline();
            if (newState == MechState.INTAKE_FLOWER || newState == MechState.INTAKE_FLOWER_SHOOT_HIVE
                    || newState == MechState.INTAKE_FLOWER_SHOOT_FLOWER) vision.startFlowerCountPipeline();
        }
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
                if (!tryDriveStandby()) stopShooterMotors();
                if (activeConveyor == ConveyorType.NONE) robot.conveyorMot.setPower(0);
                break;

            case INTAKE_FIELD: {
                ShooterAdapter.Target seenCell = explicitHiveShots ? null : vision.getRaisedTarget();
                if (seenCell != null && checkCellTipped(seenCell) && TIP_STOPS_INTAKE) {
                    haltFlow();
                    releaseWheels();
                    stopIntake();
                    resetFieldReject();
                    setBedsUp();
                    break;
                }
                if (explicitHiveShots || autoShots || !FIRE_DURING_FIELD_INTAKE) {
                    haltFlow();
                    if (!tryDriveStandby() && (targetPollenTps>0 || targetNectarTps>0)) stopShooterMotors();
                } else if (canFireFromHere() && steadyOrDisabled()) {
                    serviceContinuousFire(now, true);
                } else {
                    haltFlow();
                    servicePreSpin();
                }
                if (!flowing && !stagingBelt) setBedsUp();

                serviceCollection(now);
                break;
            }

            case INTAKE_FLOWER:
            case INTAKE_FLOWER_SHOOT_HIVE:
            case INTAKE_FLOWER_SHOOT_FLOWER: {
                if (totalBalls() >= 4 && !fourthClearing) {
                    stopFlowerIntake();
                    if (now < advanceUntil && !flowing) break;
                    if (state == MechState.INTAKE_FLOWER) {
                        serviceCollection(now);
                    } else {
                        setState(state == MechState.INTAKE_FLOWER_SHOOT_HIVE
                                ? MechState.SHOOTING_HIVE : MechState.SHOOTING_FLOWER_POLLEN);
                    }
                    break;
                }
                if (fourthClearing) { serviceCollection(now); break; }
                int flowerPollen = vision.getFlowerPollenCount();
                if (flowerPollen < 0) {
                    operationStatus = OperationStatus.VISION_UNAVAILABLE;
                    flowerPollen = 1;
                }
                if (flowerPollen == 0) {
                    stopFlowerIntake();
                    if (state == MechState.INTAKE_FLOWER) {
                        operationStatus = OperationStatus.FLOWER_EMPTY;
                    } else {
                        setState(state == MechState.INTAKE_FLOWER_SHOOT_HIVE
                                ? MechState.SHOOTING_HIVE : MechState.SHOOTING_FLOWER_POLLEN);
                    }
                    break;
                }
                boolean noPose = !poseValid;
                double fRange = flowerRangeIn();
                boolean knowRange = !Double.isNaN(fRange);
                boolean atFlower = noPose || (knowRange && fRange <= FLOWER_INTAKE_IN);

                if (!noPose && (!knowRange || fRange > FLOWER_RETRACT_IN)) {
                    stopFlowerIntake();
                    if (state != MechState.INTAKE_FLOWER) {
                        serviceContinuousFire(now,
                                state == MechState.INTAKE_FLOWER_SHOOT_HIVE);
                    } else {
                        haltFlow();
                    }
                    break;
                }

                if (!atFlower) {
                    stopIntake();
                    if (state != MechState.INTAKE_FLOWER) {
                        serviceContinuousFire(now,
                                state == MechState.INTAKE_FLOWER_SHOOT_HIVE);
                    }
                    if (!flowing) setBedsUp();
                    break;
                }

                if (state != MechState.INTAKE_FLOWER) {
                    serviceContinuousFire(now, state == MechState.INTAKE_FLOWER_SHOOT_HIVE);
                }
                if (!flowing && !stagingBelt) setBedsUp();

                serviceCollection(now);
                break;
            }

            case SHOOTING_HIVE: {
                if (matchVolley != null) {
                    serviceMatchVolley(now);
                    break;
                }
                if (setupLane != BallToShoot.NONE) {
                    serviceSetupSingle(now);
                    break;
                }
                if (HIVE_CONTINUOUS) {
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

                ShooterAdapter.Target tgt = vision.getRaisedTarget();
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

                ShooterAdapter.FirePlan plan =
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
                    ShooterAdapter.Shot ps = shooter.solve(
                            ShooterAdapter.Ball.POLLEN, tgt, poseX, poseY, poseHeadingDeg);
                    ShooterAdapter.Shot ns = shooter.solve(
                            ShooterAdapter.Ball.NECTAR, tgt, poseX, poseY, poseHeadingDeg);
                    double gd = Math.hypot(shooter.goalX(tgt) - poseX,
                                           shooter.goalY(tgt) - poseY);
                    ShooterAdapter.FirePlan would =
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
                    double turretDeg = ShooterAdapter.turretDegToPoint(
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

    public static boolean FIRE_DURING_FIELD_INTAKE = false;

    private boolean inFiringPosition() {
        if (!poseValid || totalBalls() <= 0) return false;
        if (REQUIRE_HOMED && !turret.isHomed()) return false;
        ShooterAdapter.Target tgt = vision.getRaisedTarget();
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
        if (totalBalls() <= 0 || !poseValid) { releaseWheels(); return; }
        if (REQUIRE_HOMED && !turret.isHomed()) { releaseWheels(); return; }

        ShooterAdapter.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
        if (tgt == null || !shooter.inHiveZone(tgt, poseX, poseY)) {
            if (!tryDriveStandby()) releaseWheels();
            return;
        }

        ShooterAdapter.FirePlan plan = shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
        if (!hivePoseAvailable || !canReach(plan)) { releaseWheels(); return; }

        // Aim and spin only; shotPhase does not advance.
        preSpinHoldUntilMs = 0;
        standbyActive = false;
        preSpinning = true;
        ShooterAdapter.Shot s = countNectar > 0 ? plan.nectar : plan.pollen;
        double turretDeg = (plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS)
                ? plan.sharedTurretDeg : s.turretDeg;
        turret.setTurretDeg(turretDeg);
        if (countPollen > 0) {
            robot.hoodPollen.setPosition(HoodMap.pollenPos(plan.pollen.hoodDeg));
            targetPollenTps = RobotHardware.rpmToTicksPerSec(plan.pollen.rpm);
            robot.pollenShootingMot.setVelocity(targetPollenTps);
        }
        if (countNectar > 0) {
            robot.hoodNectar.setPosition(HoodMap.nectarPos(plan.nectar.hoodDeg));
            targetNectarTps = RobotHardware.rpmToTicksPerSec(plan.nectar.rpm);
            robot.nectarShootingMot.setVelocity(targetNectarTps);
        }
    }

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
                || activeConveyor != ConveyorType.NONE || bedDropActive || stagingBelt
                || reversingWheels || reverseHold.active(System.nanoTime() / 1000000L)
                || flowing || shotPhase != ShotPhase.IDLE || cellTipped
                || settleType != ConveyorType.NONE || !turret.isHomed()) return false;
        if (currentState != MechState.IDLE && !(currentState == MechState.INTAKE_FIELD
                && totalBalls() >= 4 && System.currentTimeMillis() >= advanceUntil)) return false;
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
        int since = Math.abs(robot.conveyorMot.getCurrentPosition()
                - (pollen ? beltAtCountP : beltAtCountN));
        if (since >= DIP_MIN_BELT_FRAC * per) return true;
        if (pollen) beltShortP++; else beltShortN++;
        return false;
    }

    private void markBeltCount(boolean pollen) {
        int now = robot.conveyorMot.getCurrentPosition();
        if (pollen) beltAtCountP = now; else beltAtCountN = now;
    }

    private void servicePollenCurrent(long now) {
        if (!DIP_USE_CURRENT && matchVolley==null) return;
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
            if (pollen) { rateP = 0; histNP = 0; pendP = false; pollenDepth = 0; }
            else        { rateN = 0; histNN = 0; pendN = false; nectarDepth = 0; }
            return true;
        }
        // Zero travel over a real interval means the hub returned the same
        // snapshot twice, not a stopped wheel. Treating it as rate 0 was
        // worth a full-scale phantom dip.
        if (moved == 0) {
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

        // A low sample alone cannot tell a ball from a mis-timed interval.
        // Ticks are never lost to measurement, so jitter hands them back on
        // the next sample and the two average out; a ball does not. Hold the
        // drop one loop and judge the pair.
        if (pollen ? pendP : pendN) {
            double ref = pollen ? pendRefP : pendRefN;
            double low = pollen ? pendLowP : pendLowN;
            if (pollen) pendP = false; else pendN = false;
            // Pollen must also have spiked the current. Nectar counts clean
            // on speed alone, so it is left on one channel.
            boolean amps = !pollen || ampsBackThisDip(now);
            if (ref - 0.5 * (low + actual) > DIP_CONFIRM_FRAC * thr
                    && amps && beltMovedEnough(pollen)) {
                fired = true;
                markBeltCount(pollen);
                if (pollen) { pollenExits++; pollenExitsTotal++; lastCountP = now; ampsPeakP = 0; }
                else        { nectarExits++; nectarExitsTotal++; lastCountN = now; }
            }
        } else if (drop > thr
                && since > DIP_REFRACTORY_MS
                && now - flowStartMs > DIP_START_IGNORE_MS
                && now - beltResumeMs > DIP_RESUME_IGNORE_MS) {
            if (pollen) { pendP = true; pendRefP = prev; pendLowP = actual; }
            else        { pendN = true; pendRefN = prev; pendLowN = actual; }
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
        return fired;
    }

    private long lastCountP = 0, lastCountN = 0;
    private boolean pendP = false, pendN = false;
    private double pendRefP = 0, pendRefN = 0, pendLowP = 0, pendLowN = 0;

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
            ShooterAdapter.Target tgt = vision.getRaisedTarget();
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
            ShooterAdapter.FirePlan plan =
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

            nectarOnly = countPollen <= 0 && countNectar > 0;

            if (nectarOnly) {
                turretDeg = plan.nectar.turretDeg;
                hoodDeg = plan.nectar.hoodDeg;
                rpm = plan.nectar.rpm;
            } else {
                turretDeg = (plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS)
                        ? plan.sharedTurretDeg : plan.pollen.turretDeg;
                hoodDeg = plan.pollen.hoodDeg;
                rpm = plan.pollen.rpm;
            }

            streamNectar = plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS
                    && countNectar > 0 && !nectarOnly;
            if (streamNectar) {
                robot.hoodNectar.setPosition(HoodMap.nectarPos(plan.nectar.hoodDeg));
                targetNectarTps = RobotHardware.rpmToTicksPerSec(plan.nectar.rpm);
                robot.nectarShootingMot.setVelocity(targetNectarTps);
            }
        } else {
            double[] f = shooter.flowerTargetForPosition(poseX, poseY);
            if (f == null) { haltFlow(); return; }
            // Pollen only: the entry gate requires countPollen > 0.
            turretDeg = ShooterAdapter.turretDegToPoint(
                    poseX, poseY, poseHeadingDeg, f[0], f[1]) + FLOWER_AIM_TRIM_POLLEN;
            hoodDeg = FLOWER_HOOD_DEG;
            rpm = FLOWER_POLLEN_RPM;
        }

        turret.setTurretDeg(turretDeg);
        if (nectarOnly) {
            robot.hoodNectar.setPosition(HoodMap.nectarPos(hoodDeg));
            targetNectarTps = RobotHardware.rpmToTicksPerSec(rpm);
            robot.nectarShootingMot.setVelocity(targetNectarTps);
        } else {
            robot.hoodPollen.setPosition(HoodMap.pollenPos(hoodDeg));
            targetPollenTps = RobotHardware.rpmToTicksPerSec(rpm);
            robot.pollenShootingMot.setVelocity(targetPollenTps);
        }
        operationStatus = OperationStatus.RUNNING;

        // Watch only the barrel whose bed is open. The other wheel keeps its
        // last commanded speed, so target > 0 was arming a detector on a
        // barrel that was not feeding anything.
        dipArmP = !nectarOnly;
        dipArmN = streamNectar || nectarOnly;

        conveyorPollen(nectarOnly ? 0 : 1);
        conveyorNectar((streamNectar || nectarOnly) ? 1 : 0);

        // Pausing the motor must not disarm the exit detector mid-dip.
        if ((dipArmP && !wasPollen) || (dipArmN && !wasNectar)) {
            volleyOpen = false;
            flowAnchorValid = false;
        }
        if (hive) {
            String hold = hiveGuard.hold(now, (dipArmP ? 1 : 0) | (dipArmN ? 2 : 0),
                    hiveMoving(), turret.isSettled(), shooterAtSpeed(BallToShoot.POLLEN),
                    shooterAtSpeed(BallToShoot.NECTAR), HIVE_STEADY_MS, HIVE_READY_MS);
            volleyOpen = hold == null;
            shotNote = volleyOpen ? "Feeding" : hold;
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
            // Every restart is a current surge, not just the volley's first.
            if (!flowing) beltResumeMs = System.currentTimeMillis();
            flowing = true;
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.conveyorMot.setPower(nectarOnly ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER);
        } else {
            // Waiting for the selected wheel(s) and turret.
            flowing = false;
            robot.conveyorMot.setPower(0);
            if (!flowAnchorValid) { syncExitBaseline(); return; }
        }

        countFlowByBeltTravel(hive);
        if (hive ? totalBalls() <= 0 : countPollen <= 0) haltFlow();
    }

    // Watch EXITS drift. Steady negative = dips being missed, set false.
    public static boolean COUNT_FLOW_BY_DIP = true;

    private int flowAnchorTicks = 0;
    private boolean flowAnchorValid = false;

    private boolean volleyOpen = false;
    private long flowStartMs = 0;
    private long beltResumeMs = 0;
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

    private boolean nectarOnly = false;
    private boolean streamNectar = false;

    private void haltFlow() {
        hiveGuard.reset();
        nectarOnly = false;
        volleyOpen = false;
        dipArmP = false; dipArmN = false;
        syncExitBaseline();
        flowAnchorValid = false;
        if (!flowing) return;
        flowing = false;
        robot.conveyorMot.setPower(0);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void syncExitBaseline() {
        pollenExitsAtArm = pollenExits;
        nectarExitsAtArm = nectarExits;
    }

    public boolean isFlowing() { return flowing; }
    private boolean flowing = false;

    private boolean checkCellTipped(ShooterAdapter.Target tgt) {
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

    private void issueAim(ShooterAdapter.FirePlan plan) {
        boolean pairAvailable = countNectar > 0 && countPollen > 0;
        if (plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS && pairAvailable) {
            activeShotBall = BallToShoot.BOTH;
            aimAndPrepareBoth(plan.sharedTurretDeg,
                    plan.pollen.hoodDeg, plan.pollen.rpm,
                    plan.nectar.hoodDeg, plan.nectar.rpm);
        } else {
            activeShotBall = countNectar > 0 ? BallToShoot.NECTAR : BallToShoot.POLLEN;
            ShooterAdapter.Shot s = (activeShotBall == BallToShoot.NECTAR)
                    ? plan.nectar : plan.pollen;
            double turretDeg = (plan.mode == ShooterAdapter.FireMode.SIMULTANEOUS)
                    ? plan.sharedTurretDeg : s.turretDeg;
            aimAndPrepare(activeShotBall, turretDeg, s.hoodDeg, s.rpm);
        }
    }

    private void armFromPlan(ShooterAdapter.FirePlan plan, long now) {
        issueAim(plan);
        shotPhase = ShotPhase.AIM; shotPhaseStartMs = now; cycleStartMs = now;
    }

    private void reAim() {
        if (!poseValid) return;
        ShooterAdapter.Target tgt = vision.getRaisedTarget();
        if (tgt == null) tgt = shooter.hiveTargetForPosition(poseX, poseY);
        if (tgt == null) return;
        ShooterAdapter.FirePlan plan = shooter.planForLoad(tgt, poseX, poseY, poseHeadingDeg, countPollen, countNectar);
        if (!canReach(plan)) return;
        lastPlan = plan;
        issueAim(plan);
    }

    public static boolean FIRE_ONLY_WHEN_STEADY = true;

    // Robot Setup can test a hand-loaded lane without manufacturing inventory.
    // Hive Drive and Close Park opt into fixed presets. Other modes use the solver.
    private boolean explicitHiveShots, manualScoop;
    private boolean autoShots;
    private HiveVolley matchVolley;
    void enableHiveDrive() { explicitHiveShots=true; }
    // The older routes still need normal camera updates for sweep and flower steps.
    public void enableAutoShots() {
        autoShots=true;
        stopIntake();
    }
    // Autonomous collection uses the same roller. Keep it off during preset shots.
    private void setIntakePower(double power) {
        robot.intakeMot.setPower(autoShots && matchVolley != null ? 0 : power);
    }
    private void stopIntake() { setIntakePower(0); }
    private void assistFeed() {
        setIntakePower(IntakeProfile.ASSIST);
    }
    void setManualScoop(boolean held) { manualScoop=held; }
    public boolean hasMatchVolley() { return matchVolley!=null; }
    public boolean matchFeedCompleted() {
        return matchVolley!=null && matchVolley.finished && !matchVolley.failed;
    }

    public String startMatchVolley(HiveVolley.Settings settings) {
        if ((!explicitHiveShots && !autoShots) || matchVolley!=null) return "Shot already active";
        if (autoShots && (settings==null || settings.preset!=HiveVolley.Preset.POLLEN_CLOSE
                || settings.autoPivot!=0)) return "Invalid autonomous shot";
        if (!autoShots && !deployDone) return "Arm deploying - retry when ready";
        if (bedDropActive) return "Wait for beds to return";
        if (autoShots && !turret.isHomed()) return "Turret not homed";
        // Stop staging, indexing and collection before taking the common belt.
        cancelPractice();
        if (autoShots) turret.setTurretDeg(0);
        setState(MechState.SHOOTING_HIVE);
        matchVolley=new HiveVolley(settings, settings.preset.nectar ? NECTAR_FEED_RUN_MS : FEED_RUN_MS);
        benchLog.event("HIVE "+settings+" pivot="+turret.getCommandedDeg()+" feedMs="+matchVolley.feedMs);
        return null;
    }

    private void serviceMatchVolley(long now) {
        HiveVolley v=matchVolley;
        boolean n=v.preset.nectar;
        if ((!autoShots && !deployDone) || bedDropActive || activeConveyor!=ConveyorType.NONE)
            v.stop("Belt unavailable");
        // Exits update inventory for intake. They never select or end a shot.
        if (!v.finished && flowAnchorValid) countFlowByBeltTravel(true);
        boolean settled=turret.isSettled();
        v.step(System.nanoTime()/1000000L,robot.conveyorMot.getCurrentPosition(),
                settled && shooterAtSpeed(n ? BallToShoot.NECTAR : BallToShoot.POLLEN));
        shotNote=v.note;
        if (!settled && !v.finished && v.power==0) shotNote="Waiting for pivot";
        if (v.finished) {
            haltFlow();
            stopFeedConveyor();
            stopShooterMotors();
            stopIntake();
            setBedsUp();
            operationStatus=v.failed?OperationStatus.FAILED:OperationStatus.COMPLETED;
            return;
        }

        if (n) robot.hoodNectar.setPosition(HoodMap.nectarPos(v.hood));
        else robot.hoodPollen.setPosition(HoodMap.pollenPos(v.hood));
        double speed=RobotHardware.rpmToTicksPerSec(v.rpm);
        targetPollenTps=n?0:speed;
        targetNectarTps=n?speed:0;
        robot.pollenShootingMot.setVelocity(targetPollenTps);
        robot.nectarShootingMot.setVelocity(targetNectarTps);
        conveyorPollen(n?0:1);
        conveyorNectar(n?1:0);
        nectarOnly=n;
        streamNectar=false;
        if (v.power>0 && !flowing) {
            beltResumeMs=now;
            if (!flowAnchorValid) {
                syncExitBaseline();
                flowAnchorTicks=beltAtCountP=beltAtCountN=robot.conveyorMot.getCurrentPosition();
                flowStartMs=now;
                flowAnchorValid=true;
                dipArmP=!n; dipArmN=n;
                volleyId++;
            }
        }
        flowing=v.power>0;
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.conveyorMot.setPower(v.power);
    }

    private BallToShoot setupLane = BallToShoot.NONE;
    private long setupReadySince = -1;

    boolean isSetupFeeding() { return setupLane != BallToShoot.NONE && shotPhase == ShotPhase.FEEDING; }

    public void startSetupSingle(boolean nectar) {
        setState(MechState.SHOOTING_HIVE);
        setupLane = nectar ? BallToShoot.NECTAR : BallToShoot.POLLEN;
        setupReadySince = -1;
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
            return;
        }
        boolean nectar = setupLane == BallToShoot.NECTAR;
        ShooterAdapter.Target side = vision.getRaisedTarget();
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
            ShooterAdapter.Shot shot = nectar ? lastPlan.nectar : lastPlan.pollen;
            activeShotBall = setupLane;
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
        if (setupLane == BallToShoot.NONE) return ready;
        if (!ready || !turret.isSettled()) {
            setupReadySince = -1;
            return false;
        }
        if (setupReadySince < 0) setupReadySince = now;
        return now - setupReadySince >= 120;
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
                    beginFeed(activeShotBall); shotPhase = ShotPhase.FEEDING; shotPhaseStartMs = now;
                } else if (now - shotPhaseStartMs > spinUpLimitMs()) {
                    shotNote = "Spin timeout: check RPM, wheel drag, encoder and battery";
                    stopShooterMotors(); operationStatus = OperationStatus.TIMED_OUT;
                    shotPhase = ShotPhase.IDLE;
                }
                break;
            case FEEDING:
                if (feedComplete(now)) {
                    lastFeedMs = now - shotPhaseStartMs;
                    finishFeed(activeShotBall); shotPhase = ShotPhase.RECOVER; shotPhaseStartMs = now;
                } else if (now - shotPhaseStartMs > SHOOTER_FEED_TIMEOUT_MS) {
                    stopFeedConveyor(); stopShooterMotors();
                    operationStatus = OperationStatus.TIMED_OUT; shotPhase = ShotPhase.IDLE;
                }
                break;
            case RECOVER:
                if (now - shotPhaseStartMs >= SHOOTER_RECOVER_MS) {
                    lastCycleMs = now - cycleStartMs;
                    activeShotBall = BallToShoot.NONE; shotPhase = ShotPhase.IDLE;
                }
                break;
            default:
                break;
        }
    }

    private long spinUpLimitMs() {
        boolean n=setupLane==BallToShoot.NECTAR;
        boolean near=setupLane!=BallToShoot.NONE && HiveGuard.atSpeed(n?vNectarTps:vPollenTps,
                n?targetNectarTps:targetPollenTps,.75);
        return SHOOTER_SPINUP_TIMEOUT_MS+(near?3000:0);
    }

    private void aimAndPrepare(BallToShoot ball, double turretDeg, double hoodDeg, double rpm) {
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

    private double targetPollenTps = 0, targetNectarTps = 0;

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
        if (matchVolley!=null) {
            double actual=matchVolley.preset.nectar?vNectarTps:vPollenTps;
            long required=(long)Math.ceil(matchVolley.rpm*SHOOTER_READY_TOLERANCE);
            return shotNote+" | "+Math.round(RobotHardware.ticksPerSecToRpm(actual))
                    +"/"+matchVolley.rpm+" RPM | feed at "+required+" RPM";
        }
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
        if (flowing || shotOwnsBelt()) return "feeding";
        if (matchVolley != null) return matchVolley.note;
        if (!isShootingState(currentState)) return "not shooting";
        if (REQUIRE_HOMED && !turret.isHomed()) return "turret not homed";
        if (!poseValid) return "no pose";
        if (totalBalls() <= 0) return "tunnel empty";
        if (!targetSeen) return "no CELL: pose not in a hive zone";
        if (shotNote != null && shotNote.startsWith("holding fire:")) return shotNote;
        if (FIRE_ONLY_WHEN_STEADY && !isSteadyEnoughToFire()) {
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

    private void updateConveyor() {
        // The four bed sensors are I2C, so bulk caching does not cover them.
        // Reading them when the answer is discarded cost four round trips a
        // loop in every state, driving included.
        boolean idle = reversingWrongBall || waitingForWrongBallClear || fourthEntering() || flowing || shotOwnsBelt() || hiveTarget != null
                || activeConveyor != ConveyorType.NONE
                || settleType != ConveyorType.NONE
                || !isIndexableIntake(currentState)
                || totalBalls() >= 4;

        boolean pollen = !idle && USE_TUNNEL_SENSORS
                && vision.ballCheck(robot.sensorPollenL, robot.sensorPollenR);
        if (!idle) { bedPmmL = vision.bedLastL(); bedPmmR = vision.bedLastR(); }
        boolean nectar = !idle && USE_TUNNEL_SENSORS
                && vision.ballCheck(robot.sensorNectarL, robot.sensorNectarR, NECTAR_BED_MM);
        if (!idle) { bedNmmL = vision.bedLastL(); bedNmmR = vision.bedLastR(); }

        if (idle) {
            pollenBedSeen = pollen;
            nectarBedSeen = nectar;
            return;
        }

        boolean pollenEdge = pollen && !pollenBedSeen;
        boolean nectarEdge = nectar && !nectarBedSeen;
        boolean pollenStuck = pollen && pollenBedSeen && pollenRetries < MAX_CLEAR_RETRIES;
        boolean nectarStuck = nectar && nectarBedSeen && nectarRetries < MAX_CLEAR_RETRIES;

        if (!pollen) pollenRetries = 0;
        if (!nectar) nectarRetries = 0;
        pollenBedSeen = pollen;
        nectarBedSeen = nectar;

        if (pollenEdge || pollenStuck) {
            if (pollenStuck) pollenRetries++;
            startConveyor(ConveyorType.POLLEN);
        } else if ((nectarEdge || nectarStuck) && currentState == MechState.INTAKE_FIELD) {
            if (nectarStuck) nectarRetries++;
            startConveyor(ConveyorType.NECTAR);
        }
    }

    // ---- driver-commanded bed drop ---------------------------------------
    public static long BED_DROP_MS = 2000;
    private long bedDropUntilMs = 0;
    private boolean bedDropActive = false;

    public void dropBedsMomentarily() {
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

    // ---- settle pulse on the last two balls ------------------------------
    // On top of the normal bed rules: as the 2nd-to-last and the last ball
    // of a tunnel are counted, that bed alone drops for SETTLE_DROP_MS,
    // comes back up, then the belt runs one storage pitch to seat the stack.
    public static boolean SETTLE_PULSE_ENABLED = true;
    public static long SETTLE_DROP_MS = 3000;
    private ConveyorType settleType = ConveyorType.NONE;
    private long settleUntilMs = 0;
    private boolean settleRunPending = false;

    private void armSettle(ConveyorType type, int count) {
        if (!SETTLE_PULSE_ENABLED) return;
        int cap = (type == ConveyorType.POLLEN)
                ? POLLEN_TUNNEL_CAPACITY : NECTAR_TUNNEL_CAPACITY;
        if (count != cap - 1 && count != cap) return;
        settleType = type;
        settleUntilMs = System.currentTimeMillis() + SETTLE_DROP_MS;
        settleRunPending = true;
    }

    public boolean settlePulseActive() { return settleType != ConveyorType.NONE; }

    public long settleRemainingMs() {
        return settleType == ConveyorType.NONE
                ? 0 : Math.max(0, settleUntilMs - System.currentTimeMillis());
    }

    private void serviceSettlePulse(long nowMs) {
        if (settleType == ConveyorType.NONE) return;
        if ((fourthEntering()) || totalBalls() >= 4) {
            settleType = ConveyorType.NONE;
            settleRunPending = false;
            if (!flowing && !shotOwnsBelt() && !bedDropActive) setBedsUp();
            return;
        }
        boolean pollen = settleType == ConveyorType.POLLEN;
        // Intake ended: put the bed back and drop the pulse, or a shot would
        // feed into a bed this was still holding down.
        if (!isIntakeState(currentState)) {
            if (pollen) conveyorPollen(1); else conveyorNectar(1);
            settleType = ConveyorType.NONE; settleRunPending = false;
            return;
        }
        if (nowMs < settleUntilMs) {
            // Defer rather than fight a volley that is already feeding.
            if (flowing || shotOwnsBelt()) { settleUntilMs = nowMs + SETTLE_DROP_MS; return; }
            if (pollen) conveyorPollen(0); else conveyorNectar(0);
            return;
        }
        if (pollen) conveyorPollen(1); else conveyorNectar(1);
        if (!settleRunPending) { settleType = ConveyorType.NONE; return; }
        // Wait for the belt rather than cutting a feed or an index short.
        if (flowing || shotOwnsBelt() || activeConveyor != ConveyorType.NONE) return;
        startConveyor(settleType);
        settleRunPending = false;
        settleType = ConveyorType.NONE;
    }

    // ---- driver-commanded index -----------------------------------------
    public boolean practiceIndexBusy() {
        return activeConveyor!=ConveyorType.NONE || settleType!=ConveyorType.NONE || bedDropActive;
    }

    public void cancelPractice() {
        setState(MechState.IDLE);
        settleType=ConveyorType.NONE;
        settleRunPending=false;
        bedDropActive=false;
        stopAll();
        setBedsUp();
    }

    public boolean indexPollen() { return manualIndex(ConveyorType.POLLEN); }
    public boolean indexNectar() { return manualIndex(ConveyorType.NECTAR); }

    private boolean manualIndex(ConveyorType type) {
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
        int p = holdIndexPollenBed || up1Down0 == 1 ? 1 : 0;
        if (p == lastConveyorPollen) return;
        robot.conveyorPollen.setPosition(bedPollenPos(p == 1));
        lastConveyorPollen = p;
    }

    private void setBedsUp() { conveyorNectar(1); conveyorPollen(1); }

    private final NectarGate nectarGate = new NectarGate();
    private final BenchLog benchLog = new BenchLog();
    public void startRunLog() {
        startRunLog("Teleop");
    }

    public void startRunLog(String mode) {
        benchLog.start(mode + "_" + shooter.getAlliance());
        benchLog.event("SETTINGS gateMs=" + pollenGateTimer + " cruise=" + INTAKE_POWER
                + " beltP=" + CONVEYOR_POWER
                + " beltN=" + NECTAR_CONVEYOR_POWER + " reverseMs=" + IntakeProfile.REVERSE_AFTER_INTAKE_MS
                + " scoopUp=" + FLOWER_REST + " scoopDown=" + FLOWER_SCOOP + " shakeEnd=" + FLOWER_SHAKE_END + " shakeMs=" + SCOOP_DITHER_MS);
    }

    public void logControls(com.qualcomm.robotcore.hardware.Gamepad one, com.qualcomm.robotcore.hardware.Gamepad two) {
        benchLog.controls(one, two);
    }

    public void closeRunLog() { benchLog.close(); }

    String practicePhase() { return shotPhase.name(); }

    // 0 = timed sensor control, 1 = hold gated, 2 = hold open.
    public static int GATE_FORCE = 0;

    private void servicePollenGate() {
        boolean open = isPollenGateOpen();
        robot.gatePollen.setPosition(open ? pollenRestPosition : pollenGatePosition);
        if (benchLog.due(currentState.name(), open, passOpen, countPollen, countNectar,
                receiving ? vision.intakeColL() : 0, receiving ? vision.intakeColR() : 0)) {
            benchLog.write("intake=" + robot.intakeMot.getPower() + " belt=" + robot.conveyorMot.getPower()
                    + " feeding=" + (flowing || shotOwnsBelt()) + " rpm="
                    + Math.round(RobotHardware.ticksPerSecToRpm(vPollenTps)) + "/"
                    + Math.round(RobotHardware.ticksPerSecToRpm(vNectarTps))
                    + " target=" + Math.round(RobotHardware.ticksPerSecToRpm(targetPollenTps))
                    + "/" + Math.round(RobotHardware.ticksPerSecToRpm(targetNectarTps))
                    + " standby=" + standbyActive
                    + " bedCmd=" + lastConveyorPollen + "/" + lastConveyorNectar
                    + " hoodCmd=" + robot.hoodPollen.getPosition() + "/" + robot.hoodNectar.getPosition()
                    + (matchVolley==null ? "" : " lane="+(matchVolley.preset.nectar?"N":"P")+" beltTicks="+robot.conveyorMot.getCurrentPosition()
                    +" wheelTicks="+rawPosP+"/"+rawPosN+" ampsP="+ampsP
                    +" ampsN="+robot.nectarShootingMot.getCurrent(CurrentUnit.AMPS)
                    +" preset="+matchVolley.preset+" hood="+matchVolley.hood+" feedMs="+matchVolley.feedMs)
                    + (setupLane==BallToShoot.NONE ? "" : " phase="+shotPhase+" wheelTicks="+rawPosP+"/"+rawPosN
                    +" beltTicks="+robot.conveyorMot.getCurrentPosition()+" wheelAmps="
                    +(setupLane==BallToShoot.POLLEN?robot.pollenShootingMot:robot.nectarShootingMot).getCurrent(CurrentUnit.AMPS))
                    + " loopMs=" + loopMsAvg + " worstMs=" + loopMsWorst
                    + " turretDeg=" + turret.getCommandedDeg() + " status=" + operationStatus
                    + (receiving ? " mm=" + vision.intakeDistL() + "/" + vision.intakeDistR()
                    + " fallback=" + passFallbacks : "")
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
        return nectarGate.open(System.nanoTime() / 1000000L);
    }

    // The bumpers do not touch the counts.
    public static boolean USE_INTAKE_COLOR = true;
    public static boolean USE_TUNNEL_SENSORS = true;

    // Field and flower intake share a single pass, rejection and inventory decision.
    private void serviceCollection(long now) {
        int color = intakeColor();
        if (fourthClearing) {
            // Inventory already includes this ball. Only the mechanical advance waits.
            if (cycle.active()) {
                receiving = true;
                return;
            }
            finishPass(now);
            nectarGate.rearm();
            startFinalAdvance(now);
            stopIntake();
            return;
        }
        if (reversingWrongBall && now - reverseStartMs >= REVERSE_INTAKE_TIME_MS) {
            reversingWrongBall = false;
            waitingForWrongBallClear = true;
            wrongBallClearStartMs = now;
        }
        if (waitingForWrongBallClear) {
            stopIntake();
            // Losing the hue alone does not mean the ball has left the entrance.
            if (!cycle.active()) {
                waitingForWrongBallClear = false;
                operationStatus = OperationStatus.RUNNING;
            } else if (now - wrongBallClearStartMs > SENSOR_CLEAR_TIMEOUT_MS) {
                operationStatus = OperationStatus.TIMED_OUT;
            }
            return;
        }
        if (!reversingWrongBall && !passCounted && color != 0
                && (totalBalls() >= 4 || isWrongNectar(color) || nectarTunnelFull(color))) {
            lastIntakeEvent = "Rejected " + VisionController.colorName(color);
            cancelPass();
            nectarGate.reset();
            settleType = ConveyorType.NONE;
            settleRunPending = false;
            if (activeConveyor != ConveyorType.NONE) {
                robot.conveyorMot.setPower(0);
                robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                activeConveyor = ConveyorType.NONE;
            }
            setBedsUp();
            reversingWrongBall = true;
            reverseStartMs = now;
        }
        if (reversingWrongBall) {
            setIntakePower(-IntakeProfile.ASSIST);
        } else if (totalBalls() >= 4) {
            stopIntake();
            if (now >= advanceUntil || flowing) operationStatus = OperationStatus.ROBOT_FULL;
        } else {
            collectBall(color, now);
        }
    }

    public String intakeStatus() {
        if (reversingWrongBall) return "EJECTING";
        if (waitingForWrongBallClear) return "WAIT FOR CLEAR";
        if (fourthClearing) return "SEATING FOURTH";
        if (totalBalls() >= 4) return "FULL";
        if (cycle.waiting()) return cycle.active() ? "WAIT FOR COLOR" : "UNREAD - RELEASE";
        return receiving ? "COLLECTING" : "IDLE";
    }

    public String lastIntakeEvent() { return lastIntakeEvent; }

    public String intakeSensors() {
        return vision.entranceSummary(cycle.leftArmed(), cycle.rightArmed());
    }

    private int intakeColor() {
        if (!USE_INTAKE_COLOR || !deployDone) {
            cycle.reset();
            return 0;
        }
        return vision.ballColor(robot.sensorIntakeL, robot.sensorIntakeR,
                cycle, PASS_EXIT_MARGIN_MM, this::stopIntake);
    }

    // Legacy debounce for calibration with distance episodes disabled.
    public static int COUNT_SEEN_FRAMES = 1;
    public static long COUNT_CLEAR_MS = 150;
    private int seenRun = 0, seenColor = 0;
    private long clearSinceMs = 0;
    private boolean countArmed = true;
    private boolean rearmOnNextPass = false;

    // Every edge the sensor reported, counted or not. If this climbs and
    // BALLS does not, the debounce is eating it; if neither climbs, the
    // sensor never saw the ball.
    private int intakeEdges = 0, intakeBlocked = 0;
    public int getIntakeEdges()   { return intakeEdges; }
    public int getIntakeBlocked() { return intakeBlocked; }
    public boolean isCountArmed() { return countArmed; }

    private int debounceIntake(int color) {
        long now = System.currentTimeMillis();
        if (color == 0) {
            seenRun = 0; seenColor = 0;
            if (clearSinceMs == 0) clearSinceMs = now;
            else if (now - clearSinceMs >= COUNT_CLEAR_MS
                    && (!PASS_EPISODE_ENABLED || !passOpen)) countArmed = true;
            return 0;
        }
        clearSinceMs = 0;
        if (color != seenColor) { seenColor = color; seenRun = 1; intakeEdges++; } else seenRun++;
        if (countArmed && seenRun >= COUNT_SEEN_FRAMES) {
            countArmed = false;
            return color;
        }
        if (seenRun == 1) intakeBlocked++;
        return 0;
    }

    private void resetIntakeDebounce() {
        seenRun = 0; seenColor = 0; clearSinceMs = 0; countArmed = true;
        rearmOnNextPass = false;
        intakeEdges = 0; intakeBlocked = 0;
        // The episode is stale, but the tallies are not: cell shot's Y is
        // momentary, so zeroing them here would clear the diagnostic on
        // every press.
        passOpen = false; passCounted = false;
    }

    // ---- dip episode ------------------------------------------------------
    // The colour ADC integrates over a window while the proximity channel
    // does not, so a ball at full intake speed can leave a blended read that
    // classifies as nothing while the distance still dips. An episode spans
    // one dip: any frame that classifies wins, and an episode that ended with
    // no colour at all counts as PASS_FALLBACK.
    public static boolean PASS_EPISODE_ENABLED = true;
    public static int PASS_FALLBACK = 0;
    public static long PASS_MIN_MS = 25;
    public static double PASS_EXIT_MARGIN_MM = IntakeCycle.CLEAR_MM - IntakeCycle.TRIGGER_MM;

    private boolean passOpen = false, passCounted = false;
    private long passStartMs = 0;
    private int passEpisodes = 0, passFallbacks = 0, passUnclassified = 0;

    public boolean isPassOpen()   { return passOpen; }
    public int getPassEpisodes()  { return passEpisodes; }
    public int getPassFallbacks() { return passFallbacks; }

    public int getPassUnclassified() { return passUnclassified; }
    public void resetPassTally() { passEpisodes = 0; passFallbacks = 0; passUnclassified = 0; }

    private void cancelPass() { passOpen = false; passCounted = false; fourthClearing = false; }

    // A fallback is a guess, so it never invents a ball the tunnel cannot
    // hold: a phantom count would leave the shot sequence firing at nothing.
    private boolean passFallbackAllowed(long now) {
        return PASS_EPISODE_ENABLED && passOpen && !passCounted
                && PASS_FALLBACK != 0 && countArmed
                && now - passStartMs >= PASS_MIN_MS
                && countPollen < POLLEN_TUNNEL_CAPACITY;
    }

    // Report all unclassified passes, even when the fallback is disabled or the tunnel is full.
    private boolean finishPass(long now) {
        if (passOpen && !passCounted && now - passStartMs >= PASS_MIN_MS) passUnclassified++;
        boolean fallback = passFallbackAllowed(now);
        cancelPass();
        return fallback;
    }

    // Counts an episode that intake ended before the ball cleared the gate.
    private void flushPass() {
        long now = System.currentTimeMillis();
        if (!finishPass(now)) return;
        passFallbacks++;
        countArmed = false; clearSinceMs = 0;
        rearmOnNextPass = true;
        // No armSettle here: intake is ending, and a pulse that outlived it
        // would only have to be cancelled on the next loop.
        countPollen++;
        lastCountMs = now;
    }

    // Re-arm at the next distinct distance dip, so closely spaced balls do not
    // have to provide 150ms of color=none between them. A ball seen by both
    // intake sensors remains one episode because the nearest distance stays low.
    private int countIntake(int color, long now) {
        double near = Math.min(vision.intakeDistL(), vision.intakeDistR());
        boolean startsPass = !passOpen && cycle.active() && near < VisionController.DISTANCE_INTAKE_MM;
        if (PASS_EPISODE_ENABLED && USE_INTAKE_COLOR && startsPass && rearmOnNextPass) {
            countArmed = true;
            clearSinceMs = 0;
            rearmOnNextPass = false;
        }

        if (!PASS_EPISODE_ENABLED || !USE_INTAKE_COLOR) return debounceIntake(color);
        // A single classified frame releases the roller. Count that same frame,
        // with the distance cycle providing the one-ball lockout.
        int settled = 0;
        if (cycle.active() && !passCounted && color != 0) {
            settled = color;
            passCounted = true;
            countArmed = false;
            intakeEdges++;
        }

        if (!passOpen) {
            if (startsPass) {
                passOpen = true; passStartMs = now; passCounted = settled != 0;
                passEpisodes++;
                lastIntakeEvent = "Near - waiting for color";
            }
            return settled;
        }
        if (cycle.active()) {
            return settled;
        }

        // Ball has left the gate: this is the last chance to count it.
        boolean classified = passCounted;
        if (!classified) lastIntakeEvent = "Left without color";
        if (finishPass(now)) {
            passFallbacks++;
            countArmed = false; clearSinceMs = 0;
            rearmOnNextPass = true;
            return PASS_FALLBACK;
        }
        if (classified) rearmOnNextPass = true;
        return settled;
    }
    public static final int NECTAR_TUNNEL_CAPACITY = 3;
    public static final int POLLEN_TUNNEL_CAPACITY = 4;

    private boolean nectarTunnelFull(int color) {
        return !passCounted && color == allianceTeamNectar() && countNectar >= NECTAR_TUNNEL_CAPACITY;
    }

    private boolean isWrongNectar(int color) {
        return (color == 2 || color == 3) && color != allianceTeamNectar();
    }
    private int totalBalls() { return countNectar + countPollen; }

    private static boolean isIntakeState(MechState s) {
        return s == MechState.INTAKE_FIELD || s == MechState.INTAKE_FLOWER
                || s == MechState.INTAKE_FLOWER_SHOOT_HIVE
                || s == MechState.INTAKE_FLOWER_SHOOT_FLOWER;
    }

    // Indexing is for intake only. While shooting the belt runs straight
    // through, so the two must never both own it.
    private static boolean isIndexableIntake(MechState s) {
        return s == MechState.INTAKE_FIELD || s == MechState.INTAKE_FLOWER;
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

    private boolean fourthEntering() {
        // Pass three may already be counted while it is still between L and R.
        return fourthClearing || (totalBalls() == 3 && passOpen && !passCounted);
    }

    private void collectBall(int color, long now) {
        receiving = true;
        int settled = countIntake(color, now);
        nectarGate.observe(passOpen || color != 0, settled == allianceTeamNectar(),
                System.nanoTime() / 1000000L, pollenGateTimer);
        if (settled == 0) return;
        collectingNectar = settled == allianceTeamNectar();
        if (settled == 1) {
            countPollen++;
            if (totalBalls() < 4) armSettle(ConveyorType.POLLEN, countPollen);
        } else if (settled == allianceTeamNectar()) {
            countNectar++;
            if (totalBalls() < 4) armSettle(ConveyorType.NECTAR, countNectar);
        } else return;
        lastCountMs = now;
        lastIntakeEvent = "Counted " + VisionController.colorName(settled);
        if (totalBalls() == 4 && passOpen) fourthClearing = true;
        else if (totalBalls() == 4) startFinalAdvance(now);
    }

    private void startFinalAdvance(long now) {
        if (totalBalls() == 4 && !flowing && isIndexableIntake(currentState)) {
            long advance = collectingNectar ? NECTAR_ADVANCE_MS : BED_ADVANCE_MS;
            advanceUntil = now + Math.max(0, Math.min(2000, advance));
            reverseHold.begin(System.nanoTime() / 1000000L);
        }
    }

    private void stopStaging() {
        reverseHold.cancel();
        stopStagingBelt();
        stopReverse();
    }

    private void stopStagingBelt() {
        if (stagingBelt && !flowing && !shotOwnsBelt() && activeConveyor == ConveyorType.NONE) {
            robot.conveyorMot.setPower(0);
            if (!bedDropActive && settleType == ConveyorType.NONE) setBedsUp();
        }
        stagingBelt = false;
    }

    private void stopReverse() {
        if (reversingWheels) {
            if (targetPollenTps <= 0) robot.pollenShootingMot.setVelocity(0);
            if (targetNectarTps <= 0) robot.nectarShootingMot.setVelocity(0);
        }
        reversingWheels = false;
    }

    private void serviceIntakeProfile(long now, ConveyorType benchLane) {
        if (!deployDone) return;
        boolean full = totalBalls() >= 4 && !fourthClearing;
        boolean feeding = flowing || shotOwnsBelt();
        boolean reject = reversingWrongBall || waitingForWrongBallClear;
        boolean advancing = full && now < advanceUntil;
        if (!receiving && !advancing) collectingNectar = false;
        if (feeding || !full) advanceUntil = 0;
        if (feeding && !reject) {
            assistFeed();
        } else if (full && isIntakeState(currentState) && !reject && !cellTipped) {
            setIntakePower(FULL_HOLD_POWER);
        } else if (receiving && !full) {
            setIntakePower(cycle.waiting() ? 0 : INTAKE_POWER);
        } else if (!isIntakeState(currentState)) {
            stopIntake();
        }
        if (!receiving && !reject && !full) cycle.reset();

        // Never take the belt from a shot, a driver index, or a manual bed drop.
        if (!isIndexableIntake(currentState) || feeding || reject || bedDropActive
                || activeConveyor != ConveyorType.NONE || (cellTipped && TIP_STOPS_INTAKE)
                || targetPollenTps > 0 || targetNectarTps > 0) {
            stopStaging();
            return;
        }
        boolean collecting = receiving && !full;
        if (collecting) reverseHold.cancel();
        if (!collecting && !advancing) {
            // A flower can run out before the robot is full. Only arm on the
            // falling edge, never extend the deadline on subsequent idle loops.
            if (!full && stagingBelt && reversingWheels && currentState == MechState.INTAKE_FLOWER
                    && operationStatus == OperationStatus.FLOWER_EMPTY)
                reverseHold.begin(System.nanoTime() / 1000000L);
            stopStagingBelt();
            if (!reverseHold.active(System.nanoTime() / 1000000L)) stopReverse();
            return;
        }
        boolean fourth = fourthEntering();
        if (fourth || advancing) {
            setBedsUp();
        } else if (settleType == ConveyorType.NONE) {
            conveyorPollen(0);
            conveyorNectar(1);
        }
        if (!stagingBelt) robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stagingBelt = true;
        boolean autoLane = benchLane == ConveyorType.NONE;
        boolean nectarBelt = autoLane ? collectingNectar : benchLane == ConveyorType.NECTAR;
        robot.conveyorMot.setPower(nectarBelt ? NECTAR_CONVEYOR_POWER : CONVEYOR_POWER);
        if (!collecting && !reverseHold.active(System.nanoTime() / 1000000L)) {
            stopReverse();
            return;
        }
        reversingWheels = true;
        boolean pollen = autoLane ? countPollen > 0 : benchLane == ConveyorType.POLLEN;
        boolean nectar = autoLane ? countNectar > 0 : benchLane == ConveyorType.NECTAR;
        robot.pollenShootingMot.setPower(pollen ? -SHOOTER_REVERSE_POWER : 0);
        robot.nectarShootingMot.setPower(nectar ? -NECTAR_REVERSE_POWER : 0);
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

    private void stopFlowerIntake() { stopIntake(); }
    private void stopEmptyShooters() {
        // A bench trial commands only its selected wheel, even with zero inventory.
        if (setupLane != BallToShoot.NONE || matchVolley!=null) return;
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
        reverseHold.cancel();
        reversingWheels = false;
        preSpinning = false;
        robot.nectarShootingMot.setVelocity(0);
        robot.pollenShootingMot.setVelocity(0);
        targetPollenTps = 0; targetNectarTps = 0;
    }
    private void resetFieldReject() {
        reversingWrongBall = false; waitingForWrongBallClear = false;
    }
    private void resetIntakeTracking() {
        resetFieldReject();
        pollenBedSeen = false; nectarBedSeen = false;
        pollenRetries = 0; nectarRetries = 0;
    }

    public MechState getState() { return currentState; }
    public MechState getPreviousState() { return previousState; }
    public OperationStatus getOperationStatus() { return operationStatus; }
    public boolean isOperationComplete() {
        return operationStatus != OperationStatus.RUNNING
                && operationStatus != OperationStatus.NOT_STARTED;
    }

    public void stopAll() {
        cycle.reset();
        standby.cancel();
        driveWarm = false;
        collectingNectar = false;
        nectarGate.reset();
        robot.gatePollen.setPosition(pollenGatePosition);
        advanceUntil = 0;
        stagingBelt = false;
        receiving = false;
        flowing = false;
        stopIntake(); stopShooterMotors(); robot.conveyorMot.setPower(0);
        scoopTo(FLOWER_REST);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        activeConveyor = ConveyorType.NONE; conveyorTargetPosition = -1;
        operationStatus = OperationStatus.CANCELLED;
    }

    public static boolean COMPACT_TELEMETRY = true;

    private String whyLine() {
        if (explicitHiveShots) {
            if (!autoShots && !deployDone) return "Arm deploying";
            if (bedDropActive) return "Clearing jam";
            return matchVolley==null ? "Forward" : shotNote;
        }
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
        // dipEps counts balls the distance channel saw; dipFall counts the
        // ones no frame could classify. dipFall near dipEps means colour is
        // failing at speed, not that the ball was missed.
        t("n_passOpen", passOpen ? 1 : 0);
        t("n_passEps", passEpisodes);
        t("n_passUnres", passUnclassified);
        t("n_passFall", passFallbacks);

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
        ShooterAdapter.Target seen = vision.getRaisedTarget();
        ShooterAdapter.Target guess = seen != null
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

        if (isIntakeState(currentState)) {
            t("COUNT ", "edges %d  blocked %d  %s  gate %.0fmm  fallback clear %dms",
                    intakeEdges, intakeBlocked,
                    countArmed ? "ARMED" : (rearmOnNextPass ? "NEXT DIP" : "spent"),
                    VisionController.DISTANCE_INTAKE_MM, COUNT_CLEAR_MS);
            t("PASS  ", "%s  episodes %d  fallback %d  rearm %s",
                    passOpen ? "OPEN" : "clear", passEpisodes, passFallbacks,
                    rearmOnNextPass ? "next dip" : (countArmed ? "armed" : "waiting"));
            t("SENSE ", "%s  %s", vision.intakeRaw(),
                    countArmed ? "armed" : (rearmOnNextPass ? "rearm on next dip" : "waiting"));
        }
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
        if (!autoShots && !deployDone)   alerts += "[ARM STOWED] ";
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
