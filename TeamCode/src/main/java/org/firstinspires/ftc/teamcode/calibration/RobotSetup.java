package org.firstinspires.ftc.teamcode.calibration;

import android.util.AtomicFile;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.field.Blue;
import org.firstinspires.ftc.teamcode.field.MatchState;
import org.firstinspires.ftc.teamcode.field.Red;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.robot.BallDetector;
import org.firstinspires.ftc.teamcode.robot.HoodMap;
import org.firstinspires.ftc.teamcode.robot.IntakeController;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.MechState;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;

@Config
@TeleOp(name = "Robot Setup", group = "calibration")
public class RobotSetup extends LinearOpMode {

    private enum Step {
        // ---- CHECK: is it wired, does it turn the right way ----
        DEVICES,
        DIRECTION,
        SERVO_LIMITS,

        // ---- MECH: the half of the robot that is not the turret ----
        DEPLOY,
        SCOOP,
        BEDS,
        INDEX,
        FEED,
        HOOD_POLLEN,
        HOOD_NECTAR,
        SHOOTER,
        DIP,

        // ---- SENSE: nothing here moves anything ----
        COLOR,
        BALLS,
        LIMELIGHT,
        PINPOINT,

        // ---- TURRET: one block, and it stays together ----
        DIGITAL,
        ENCODER,
        PWM_CHECK,
        LIMIT_POLARITY,
        TURRET_SIGN,
        ENCODER_SIGN,
        TURRET_ZERO,
        HOME,
        TURRET,

        // ---- GATES: needs the turret and a drivetrain ----
        RANGE,
        FIRE,
        FLOWERSHOT,
        CELLSHOT,

        DUMP
    }

    private static String section(Step s) {
        switch (s) {
            case DEVICES: case DIRECTION: case SERVO_LIMITS:
                return "CHECK";
            case DEPLOY: case SCOOP: case BEDS: case INDEX: case FEED:
            case HOOD_POLLEN: case HOOD_NECTAR: case SHOOTER: case DIP:
                return "MECH";
            case COLOR: case BALLS: case LIMELIGHT: case PINPOINT:
                return "SENSE";
            case RANGE: case FIRE: case FLOWERSHOT: case CELLSHOT:
                return "GATES";
            case DUMP:
                return "DUMP";
            default:
                return "TURRET";
        }
    }

    private RobotHardware robot;
    private VisionController vision;
    private Step step = Step.DEVICES;
    private int sel = 0;
    private String note = "";

    // ---- discovered results (the BenchCalibration half) --------------------
    private Boolean limitAtHome = null;
    private Integer turretSign = null;
    private Integer encoderSign = null;
    private Double turretZero = null;
    private Double pollenAt55 = null;
    private Double nectarAt55 = null;
    private Double encoderTicksPerRev = null;
    private Integer homeMarkTicks = null;
    private Double homeOffsetDeg = null;

    private Double servoMark = null;

    // ---- SERVO_LIMITS: one place to find every servo's mechanical stops ----
    private Servo[] servos;
    private String[] servoNames;
    private double[] servoPos;
    private Double[] servoLo, servoHi;
    private Integer turretLoTicks = null, turretHiTicks = null;
    private Double impliedTravelDeg = null;

    private TurretController turret;
    private boolean homing = false;

    // ---- live servo commands -----------------------------------------------
    private double turretPos     = TurretController.SERVO_AT_ZERO;
    private double pollenHoodPos = HoodMap.POLLEN_POS_AT_55;
    private double nectarHoodPos = HoodMap.NECTAR_POS_AT_55;

    // ---- per-step state ----------------------------------------------------
    private DcMotor[] dirMotors;
    private String[] dirNames;
    private double dirPower = 0.20;
    private int dirZero = 0;
    private boolean[] dirOpen;
    private long dirCmdMs = 0;
    private double dirCmdPower = 0;
    private boolean dirCmdActive = false;
    public static double DIR_OPEN_LOOP_MIN_POWER = 0.50;
    public static long DIR_FALLBACK_MS = 400;

    private int encZero = 0;

    private double targetRpm = 2650;
    private boolean openLoop = false;
    private double kP = RobotHardware.SHOOTER_KP, kI = RobotHardware.SHOOTER_KI,
                   kD = RobotHardware.SHOOTER_KD, kF = RobotHardware.SHOOTER_KF;
    private double vMin = 1e9, vMax = -1e9, observedMaxTps = 0;
    private long spreadResetMs = 0;

    private long deployStartMs = 0;
    private boolean deployRunning = false;
    private boolean scoopAtPickup = false;
    private int bedPattern = 0;
    private boolean feedRunning = false;
    private long feedStartMs = 0;
    private int feedStartPos = 0, feedTargetTicks = 0;
    private boolean dipSpinning = false;
    private double dipRpm = 2650;
    private boolean dipNectar = false;

    private final int[]   colLvlBall  = new int[6];
    private final int[]   colLvlEmpty = new int[6];
    private final float[] colHue = new float[6];
    private final float[] colSat = new float[6];
    private final float[] colVal = new float[6];
    private final float[] colHueEmpty = new float[6];
    private final double[] colDistMin = new double[6];
    private final double[] colDistMax = new double[6];
    private boolean colArmed = false;

    private boolean camTried = false;
    private String camError = null;
    { for (int i = 0; i < 6; i++) {
          colLvlEmpty[i] = Integer.MAX_VALUE;
          colDistMin[i] = Double.MAX_VALUE;
          colDistMax[i] = -Double.MAX_VALUE;
      } }

    private final double[][] ballLo = new double[3][3];
    private final double[][] ballHi = new double[3][3];
    private final int[] ballSamples = new int[3];
    private boolean ballArmed = false;
    { for (int t = 0; t < 3; t++) for (int c = 0; c < 3; c++) {
          ballLo[t][c] = Double.MAX_VALUE; ballHi[t][c] = -Double.MAX_VALUE; } }

    private boolean dipChain = false;
    private boolean dipCapture = false;
    private long dipCaptureMs = 0;
    private double dipBaseline = 0, dipMinSeen = 1e9;
    private Double dipMeasured = null;

    private long dipMinMs = 0;
    private Long dipRecoverMs = null;
    private boolean dipRecoverWatch = false;
    private int dipPos = 0;
    private long dipLastMs = 0;
    private double dipRate = 0, dipNoiseDrop = 0, dipBallDrop = 0;
    private double dipAmps = 0, dipAmpBase = 0, dipAmpBall = 0, dipAmpNoise = 0;
    public static double DIP_RECOVER_FRAC = 0.98;     // "back up" means within 2%
    public static long DIP_RECOVER_TIMEOUT_MS = 5000;
    public static long DIP_CAPTURE_MS = 2500;

    private int ballTypeIdx = 0;
    private int encStart = 0;
    private double posStart = 0;

    public static double SIGN_TEST_DEG = 30.0;

    public static double PWM_RAMP_PER_LOOP = 0.0030;
    private Double pwmTarget = null;

    private static double turretPosMin() {
        return TurretController.SERVO_AT_ZERO
                - TurretController.TURRET_LIMIT_DEG / TurretController.TURRET_TRAVEL_DEG;
    }
    private static double turretPosMax() {
        return TurretController.SERVO_AT_ZERO
                + TurretController.TURRET_LIMIT_DEG / TurretController.TURRET_TRAVEL_DEG;
    }

    // ---- FLOWERSHOT --------------------------------------------------------
    private int fsBall = 0;
    private boolean fsLive = false;
    private boolean fsFeeding = false;

    private DcMotorEx fsMotor() {
        return fsBall == 0 ? robot.pollenShootingMot : robot.nectarShootingMot;
    }

    private double fsRpm() {
        return fsBall == 0 ? MechController.FLOWER_POLLEN_RPM
                           : MechController.FLOWER_NECTAR_RPM;
    }

    private void fsStart() {
        if (fsLive) return;
        fsMotor().setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        csMech().beginShotLoad();
        fsLive = true;
        note = String.format(Locale.US, "%s at %.0f rpm, hood %.1f -- hold Y to feed",
                fsBall == 0 ? "pollen" : "nectar", fsRpm(),
                MechController.FLOWER_HOOD_DEG);
    }

    private void fsStop() {
        if (fsLive) csMech().cancelShotLoad();
        fsLive = false;
        fsFeed(false);
        stopShooters();
    }

    private void fsFeed(boolean on) {
        if (on == fsFeeding) return;
        fsFeeding = on;
        if (on) {
            conveyorPollenBed(fsBall == 0);
            conveyorNectarBed(fsBall == 1);
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.conveyorMot.setPower(MechController.CONVEYOR_POWER);
        } else {
            robot.conveyorMot.setPower(0);
            conveyorPollenBed(false);
            conveyorNectarBed(false);
        }
    }

    private void serviceFlowerShot() {
        if (step != Step.FLOWERSHOT) { fsFeed(false); return; }
        if (fsLive && csMech().serviceShotLoad()) return;
        fsFeed(fsLive && gamepad1.y);
        double hood = MechController.FLOWER_HOOD_DEG;
        if (fsBall == 0) {
            robot.hoodPollen.setPosition(clamp01(HoodMap.pollenPos(hood)));
        } else {
            robot.hoodNectar.setPosition(clamp01(HoodMap.nectarPos(hood)));
        }
        if (!homing) {
            turret.setTurretDeg(MechController.flowerAimTrim(fsBall == 1));
            turret.update();
        }
        if (fsLive) fsMotor().setVelocity(RobotHardware.rpmToTicksPerSec(fsRpm()));
    }

    private void drawFlowerShot() {
        double hood = MechController.FLOWER_HOOD_DEG;
        telemetry.addLine(String.format(Locale.US,
                "%s   hood %.1f (servo %.4f)   turret %+.1f",
                fsBall == 0 ? "POLLEN" : "NECTAR", hood,
                fsBall == 0 ? HoodMap.pollenPos(hood) : HoodMap.nectarPos(hood),
                MechController.flowerAimTrim(fsBall == 1)));
        double want = RobotHardware.rpmToTicksPerSec(fsRpm());
        double have = fsMotor().getVelocity();
        telemetry.addLine(String.format(Locale.US,
                "flywheel %s   %.0f of %.0f ticks/s   %s",
                !fsLive ? "stopped" : mech.isShotLoading() ? "LOADING" : "SPINNING", have, want,
                !fsLive ? "" : Math.abs(have - want) <= want * 0.02
                        ? "AT SPEED" : "spinning up"));
        telemetry.addLine("belt " + (fsLive && mech.isShotLoading() ? "REVERSING"
                : fsFeeding ? "RUNNING (hold Y)" : "stopped"));
        telemetry.addLine(String.format(Locale.US,
                "stand %.2f in from the flower centre, square to it",
                RobotHardware.FLOWER_COLLECT_IN));
        if (!turret.isHomed()) {
            telemetry.addLine("turret not homed in THIS opmode -- servo aim is");
            telemetry.addLine("still absolute, only the measured readout is junk.");
        }
        telemetry.addLine("");
        drawKnobs();
        telemetry.addLine("");
        telemetry.addLine("SHORT -> more rpm.  FLAT ARC -> more hood.");
    }

    // ---- CELLSHOT ----------------------------------------------------------
    // public static so the dashboard config panel can edit them live; the
    // knobs read and write the same fields.
    public static int csPreset = 0;
    public static int csAlliance = 0;
    public static int csBall = 0;
    public static double csYaw = 90.0;
    private boolean csLive = false;
    private int csPreviewLane = -1;
    private boolean csQueued;
    private boolean csSingleTrial, csFeedCompleted;
    private long csDeadlineMs;
    private boolean csCustomPose;
    private double csX, csY;
    // Absolute setpoints stay local to this op mode, independently for each lane.
    private final ShotPlanner.Shot[] csManual = new ShotPlanner.Shot[2];
    private ShotPlanner csShooter = null;
    private int csShooterFor = -1;
    // The match controller, rebuilt when the alliance knob moves because
    // ShotPlanner's alliance is final.
    private MechController mech = null;
    private int csMechFor = -1;

    private MechController csMech() {
        if (mech == null || csMechFor != csAlliance) {
            csMechExit();
            vision.setSetupShooter(csShooter());
            mech = new MechController(robot, vision, csShooter(), turret);
            csMechFor = csAlliance;
            csMechOn = false;
        }
        return mech;
    }
    // Six stands spread over the 15-46 in table, named by nominal pollen
    // range. Back distance is range + AXIS_FWD - setback, all in line with
    // the cell so the pollen turret sits at 0.00 and lash cannot spend.
    private static final String[] CS_NAMES =
            { "R18", "R23", "R27", "R32", "R36", "R41",
              "MATCH_AUD", "MATCH_SCO", "MEASURED" };
    private static final double[] CS_DEFAULT_YAW =
            { 90.0, 90.0, 90.0, 90.0, 90.0, 90.0, 90.0, 270.0, 90.0 };
    private static final int CS_MEASURED = 8;

    // Farthest stand keeps the 18 in robot off the wall: centre stays at
    // least 9 in from y = 0.
    private static final double[] CS_BACK_IN =
            { 22.0, 26.5, 31.0, 35.5, 40.0, 44.5 };

    // Hand corrections on top of the solved shot, recorded with the row.
    public static int csMissed = 0;
    private static final String CS_HEADER = "ball,mode,x,y,heading,hood,rpm,turret,turret_meas,"
            + "fired,missed,ticks_s,control,alliance,side";
    private final ArrayList<String> csRows = new ArrayList<>();
    private File csFile;
    private String csCommands, csContext;
    private int csPendingFired;
    private double csMeasured;
    private boolean csSampled;


    // Magazine mode empties the tunnel in one continuous burst, which is
    // the load the wheel actually sags under in a match. Capacity and the
    // timeouts come from MechController, not from here.
    public static boolean CS_GRAPH = true;
    public static boolean CS_GRAPH_SENSORS = true;
    public static boolean CS_FIELD = true;
    public static int csMode = 0;
    // Lowest flywheel velocity seen while the belt ran: the sag the volley
    // actually caused, not the recovered speed at record time.
    private double csTpsMin = 0;

    private boolean csAtSpeed(ShotPlanner.Shot s) {
        double want = RobotHardware.rpmToTicksPerSec(csRpm(s));
        return want > 0 && csMotor().getVelocity()
                >= want * MechController.SHOOTER_READY_TOLERANCE;
    }

    private ShotPlanner csShooter() {
        if (csShooter == null || csShooterFor != csAlliance) {
            csShooter = new ShotPlanner(csAlliance == 0
                    ? ShotPlanner.Alliance.RED : ShotPlanner.Alliance.BLUE);
            csShooterFor = csAlliance;
        }
        return csShooter;
    }

    private ShotPlanner.Target csTarget() {
        if (csCustomPose) {
            ShotPlanner.Target target = csShooter().hiveTargetForPosition(csX, csY);
            if (target != null) return target;
            return csY > 72 ? ShotPlanner.Target.SCORING_SIDE : ShotPlanner.Target.AUDIENCE_SIDE;
        }
        if (csPreset == CS_MEASURED) {
            ShotPlanner.Target t = csShooter()
                    .hiveTargetForPosition(MatchState.poseX, MatchState.poseY);
            return t == null ? ShotPlanner.Target.AUDIENCE_SIDE : t;
        }
        return csPreset == 7 ? ShotPlanner.Target.SCORING_SIDE
                             : ShotPlanner.Target.AUDIENCE_SIDE;
    }

    // Pose pushed in by the Odometry Push opmode, so the row carries where
    // the robot actually is, not where the stand says it should be.
    private Pose csPose() {
        if (csCustomPose) return new Pose(csX, csY, Math.toRadians(csYaw));
        if (csPreset == CS_MEASURED) {
            csYaw = MatchState.headingDeg;
            return new Pose(MatchState.poseX, MatchState.poseY,
                            Math.toRadians(csYaw));
        }
        if (csPreset < CS_BACK_IN.length) {
            // Pollen barrel in line with the cell: turret 0.00.
            ShotPlanner.Target t = csTarget();
            return new Pose(csShooter().goalX(t) - ShooterRed.AXIS_LAT,
                            csShooter().goalY(t) - CS_BACK_IN[csPreset],
                            Math.toRadians(csYaw));
        }
        if (csAlliance == 0) return csPreset == 6 ? Red.SHOOT_AUD_MID : Red.SHOOT_SCO_MID;
        return csPreset == 6 ? Blue.SHOOT_AUD_MID : Blue.SHOOT_SCO_MID;
    }

    private void csEditPose(int axis, double value) {
        Pose p = csPose();
        csX = axis == 0 ? value : p.x();
        csY = axis == 1 ? value : p.y();
        if (axis == 2) csYaw = value;
        csCustomPose = true;
    }

    private ShotPlanner.Shot csShot() {
        ShotPlanner.Shot auto = csAutoShot();
        return auto.valid && csManual[csBall] != null ? csManual[csBall] : auto;
    }

    private void csTune(int field, double value) {
        if (field == 0 && value == 0) {
            csManual[csBall] = null;
            csPreviewLane = csBall;
            note = "automatic solution";
            return;
        }
        ShotPlanner.Shot base = csShot();
        if (!base.valid) { note = "choose a valid pose first"; return; }
        double rpm = field == 1 ? value : base.rpm;
        double hood = field == 2 ? value : base.hoodDeg;
        double angle = field == 3 ? value : base.turretDeg;
        double maxHood = Math.min(HoodMap.HOOD_MAX_DEG, csBall == 0 ? HoodMap.POLLEN_MAX_DEG : HoodMap.NECTAR_MAX_DEG);
        csManual[csBall] = new ShotPlanner.Shot(true, TurretController.clampTurret(angle),
                Math.max(HoodMap.HOOD_MIN_DEG, Math.min(maxHood, hood)),
                Math.max(100, Math.min(6500, rpm)), base.rangeIn, base.bearingDeg, base.confidencePct);
        if (field == 2 || field == 3) csPreviewLane = csBall;
        note = "manual for this ball | AUTO/MANUAL LB resets";
    }

    private ShotPlanner.Shot csAutoShot() {
        Pose p = csPose();
        return csShooter().solve(
                csBall == 0 ? ShotPlanner.Ball.POLLEN : ShotPlanner.Ball.NECTAR,
                csTarget(), p.x(), p.y(), csYaw);
    }

    // Snapshot the commands at A. Only the miss count is entered after the trial.
    private void csBeginRow(ShotPlanner.Shot shot) {
        Pose pose = csPose();
        csCommands = String.format(Locale.US, "%s,%s,%.2f,%.2f,%.1f,%.1f,%.0f,%+.1f",
                csBall == 0 ? "POLLEN" : "NECTAR", csSingleTrial ? "SINGLE" : "MAGAZINE",
                pose.x(), pose.y(), csYaw, shot.hoodDeg, shot.rpm, shot.turretDeg);
        csContext = (csManual[csBall] == null ? "AUTO" : "MANUAL") + ","
                + (csAlliance == 0 ? "RED" : "BLUE") + "," + csTarget();
        csMeasured = Double.NaN;
        csSampled = false;
        csPendingFired = 0;
        csMissed = 0;
    }

    private void csRecord() {
        if (csLive || csPendingFired <= 0) { note = "finish a new feed before recording"; return; }
        if (csMissed < 0 || csMissed > csPendingFired) { note = "check missed balls"; return; }
        csRows.add(String.format(Locale.US, "%s,%+.1f,%d,%d,%s,%s", csCommands,
                csMeasured, csPendingFired, csMissed,
                !csSampled ? "" : Long.toString(Math.round(csTpsMin)),
                csContext));
        note = "recorded " + (csPendingFired - csMissed) + " of " + csPendingFired
                + " -- row " + csRows.size();
        csPendingFired = 0;
        try {
            csSaveRows();
        } catch (IOException | SecurityException e) {
            note = "CSV save failed. Rows retained in DUMP: " + e.getMessage();
        }
    }

    // One file per Robot Setup run. A failed save leaves older rows intact.
    private void csSaveRows() throws IOException {
        if (csFile == null) {
            File dir = new File(AppUtil.FIRST_FOLDER, "CellShot");
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
            csFile = new File(dir, "CellShot-" + System.currentTimeMillis() + ".csv");
        }
        AtomicFile file = new AtomicFile(csFile);
        FileOutputStream stream = file.startWrite();
        try {
            stream.write((CS_HEADER + "\n").getBytes(StandardCharsets.UTF_8));
            for (String row : csRows) stream.write((row + "\n").getBytes(StandardCharsets.UTF_8));
            file.finishWrite(stream);
        } catch (IOException | SecurityException e) {
            file.failWrite(stream);
            throw e;
        }
    }

    private DcMotorEx csMotor() {
        return csBall == 0 ? robot.pollenShootingMot : robot.nectarShootingMot;
    }

    // A hands the volley to SHOOTING_HIVE: the match code aims, waits for
    // the wheel, feeds and recovers. Nothing is commanded here.
    private void csStart() {
        csPreviewLane = -1;
        ShotPlanner.Shot s = csShot();
        if (!s.valid) {
            note = "no solution: range outside 15-46 in, or under 89%";
            return;
        }
        if (Math.abs(s.turretDeg) > TurretController.TURRET_LIMIT_DEG) {
            note = "outside turret travel - change heading"; return;
        }
        // Unknown or mixed inventory gets one bounded feed on the selected lane.
        // Continuous feeding is reserved for a counted magazine of that type.
        int selected = csBall == 0 ? csMech().countPollen : csMech().countNectar;
        int other = csBall == 0 ? csMech().countNectar : csMech().countPollen;
        csSingleTrial = csMode == 0 || selected <= 0 || other > 0;
        csBeginRow(s);
        csFeedCompleted = false;
        csDeadlineMs = System.nanoTime() / 1000000L + IntakeController.REVERSE_MS
                + (csSingleTrial ? 12000 : 20000);
        stopShooters();
        csShooter().setupTrial(csTarget(), csBall == 0 ? ShotPlanner.Ball.POLLEN : ShotPlanner.Ball.NECTAR,
                csManual[csBall]);
        csTpsMin = 0;
        csLive = true;
        csBallsAtStart = csMech().countPollen + csMech().countNectar;
        csMechEnter();
        if (csSingleTrial) csMech().startSetupSingle(csBall == 1);
        note = csSingleTrial ? "one feed on selected lane | waiting for aim and RPM"
                             : "counted magazine | waiting for aim and RPM";
    }

    // B also clears the tunnel count, so a volley that jammed does not
    // carry a phantom ball into the next row.
    private void csStop() {
        csPreviewLane = -1;
        csPendingFired = 0;
        csLive = false;
        csFeedCompleted = false;
        csQueued = false;
        csMech().cancelPractice();
        csMech().countPollen = 0;
        csMech().countNectar = 0;
        csBallsAtStart = 0;
        stopShooters();
    }

    // INDEX and CELLSHOT share the bench mechanisms and match roller cycle.
    // Y = INTAKE_FIELD, A on CELLSHOT = SHOOTING_HIVE, B = IDLE.
    private int csBallsAtStart = 0;
    private boolean csMechOn = false;
    private boolean csSavedContinuous = true;
    private boolean csSavedPreSpin = true;
    private int csSavedGateForce = 0;

    private boolean waitForYRelease;

    private void csMechEnter() {
        csMech();
        if (csMechOn) return;
        csMechOn = true;
        csSavedContinuous = MechController.HIVE_CONTINUOUS;
        csSavedPreSpin = MechController.PRE_SPIN_ENABLED;
        csSavedGateForce = MechController.GATE_FORCE;
        // Y uses reverse assist only. A starts forward spin-up.
        MechController.PRE_SPIN_ENABLED = false;
        if (step == Step.INDEX) {
            mech.initIntakePositions(true);
            return;
        }
        // The teleops and autos assume the stored zero at init; do the same
        // here, or REQUIRE_HOMED blocks SHOOTING_HIVE. This waits for the
        // servo to arrive before zeroing, which assumeHomed() does not.
        // initPositions writes the turret servo directly, so zero after it,
        // the same order Auto_Base and the teleops use.
        csMech().initPositions(true);
        if (!turret.isHomed()) {
            turret.zeroAtServoZero();
            note = "turret moving to the stored zero";
        }
        csMech().setState(MechState.IDLE);
    }

    private void csMechExit() {
        csPreviewLane = -1;
        if (!csMechOn) return;
        csMechOn = false;
        csPendingFired = 0;
        MechController.HIVE_CONTINUOUS = csSavedContinuous;
        MechController.PRE_SPIN_ENABLED = csSavedPreSpin;
        MechController.GATE_FORCE = csSavedGateForce;
        csQueued = false;
        mech.cancelPractice();
        if (csShooter != null) csShooter.setupTrial(null, null, null);
        csLive = false;
    }

    private void serviceCellShot() {
        if (!gamepad1.y) waitForYRelease = false;
        if (gamepad1.b || gamepad1.x || feedRunning || csLive) waitForYRelease = gamepad1.y;
        boolean intake = gamepad1.y && !waitForYRelease && !csQueued;
        if (step == Step.INDEX) {
            if (!intake && (!csMechOn || !mech.storageBusy())) {
                csMechExit();
                // INDEX can idle before its first Y press, without a MechController update.
                robot.hoodPollen.setPosition(HoodMap.POLLEN_INIT_POS);
                robot.hoodNectar.setPosition(HoodMap.NECTAR_INIT_POS);
                return;
            }
            csMechEnter();
            mech.setIndexIntake(intake);
            mech.update();
            return;
        }
        if (step != Step.CELLSHOT) { csMechExit(); return; }
        csMechEnter();
        if (csQueued && !mech.storageBusy()) {
            csQueued = false;
            csStart();
        }
        // MAGAZINE empties the tunnel in one continuous burst; SINGLE runs
        // the one-ball AIM/SPIN_UP/FEED/RECOVER sequence.
        MechController.HIVE_CONTINUOUS = csLive && !csSingleTrial;
        // Lock the selected route through idle, intake and shooting.
        MechController.GATE_FORCE = csBall == 1 ? 2 : 1;

        if (!csLive) csShooter().setupTrial(null, null, null);
        Pose p = csPose();
        csMech().updatePose(p.x(), p.y(), csYaw);

        if (csLive) {
            csMech().setState(MechState.SHOOTING_HIVE);
        } else if (intake) {
            csPendingFired = 0;
            csBallsAtStart = 0;
            csFeedCompleted = false;
            csMech().setState(MechState.INTAKE_FIELD);
        } else {
            csMech().setState(MechState.IDLE);
            if (csPreviewLane == csBall && !csQueued && !gamepad1.b && !mech.storageBusy()) {
                ShotPlanner.Shot preview = csShot();
                if (preview.valid)
                    mech.previewCalibrationAim(csBall == 1, preview.turretDeg, preview.hoodDeg);
            }
        }

        mech.update();

        if (csLive) {
            if (robot.conveyorMot.getPower() > 0) {
                double tps = csMotor().getVelocity();
                if (!csSampled || tps < csTpsMin) csTpsMin = tps;
                csMeasured = turret.getMeasuredDeg();
                csSampled = true;
            }
            MechController.OperationStatus status = mech.getOperationStatus();
            if (csSingleTrial && status == MechController.OperationStatus.COMPLETED) {
                csFeedCompleted = true;
                csPendingFired = 1;
                note = "feed complete | verify shot, START to record";
            } else if (status == MechController.OperationStatus.TIMED_OUT
                    || status == MechController.OperationStatus.FAILED
                    || System.nanoTime() / 1000000L >= csDeadlineMs) {
                note = "stopped: " + status + " | check aim, RPM and feed";
            } else if (!csSingleTrial && mech.countPollen + mech.countNectar <= 0) {
                csPendingFired = csBallsAtStart;
                note = "tunnel empty -- START to record";
            } else return;
            csLive = false;
            mech.setState(MechState.IDLE);
            csShooter().setupTrial(null, null, null);
        }
    }

    // The preview, dashboard and log use the same absolute setpoints as the trial.
    private double csHood(ShotPlanner.Shot s) { return s.hoodDeg; }

    private double csRpm(ShotPlanner.Shot s) { return s.rpm; }

    // What the volley will actually put out: the tunnel, not a knob.
    private int csFired() {
        if (csSingleTrial || csMode == 0) return csFeedCompleted ? 1 : 0;
        int left = csMech().countPollen + csMech().countNectar;
        // Mid or post volley: what has actually left. Before one: the load
        // sitting in the tunnel, so the row previews correctly.
        return csBallsAtStart > 0 ? csBallsAtStart - left : left;
    }

    private void drawCellShot() {
        Pose p = csPose();
        ShotPlanner.Shot s = csShot();
        // Every line below is a column of the recorded row, in CSV order.
        telemetry.addLine(String.format(Locale.US, "%s %s   %s   %s   rows %d",
                csAlliance == 0 ? "RED" : "BLUE", csCustomPose ? "CUSTOM" : CS_NAMES[csPreset],
                csBall == 0 ? "POLLEN" : "NECTAR",
                csMode == 1 ? "MAGAZINE" : "SINGLE", csRows.size()));
        telemetry.addLine(String.format(Locale.US, "x %.2f   y %.2f   heading %.1f",
                p.x(), p.y(), csYaw));
        telemetry.addLine((csManual[csBall] != null ? "MANUAL" : "AUTO") + " | " + csTarget()
                + " | measured " + Math.round(RobotHardware.ticksPerSecToRpm(csMotor().getVelocity())) + " RPM");
        if (csPreviewLane == csBall) telemetry.addLine("Angle edits move servos live | B cancels");
        if (!s.valid) {
            telemetry.addLine("");
            telemetry.addLine("NO SOLUTION from here -- move the stand");
        } else {
            telemetry.addLine(String.format(Locale.US,
                    "hood %.1f   rpm %.0f   turret %+.1f",
                    csHood(s), csRpm(s), s.turretDeg));
            double meas = turret.getMeasuredDeg();
            telemetry.addLine(turret.isZeroing()
                    ? "turret_meas --   moving to zero, hold on"
                    : Double.isNaN(meas)
                    ? "turret_meas --   set the 'zero turret_meas' knob to 1"
                    : String.format(Locale.US, "turret_meas %+.1f", meas));
            telemetry.addLine(String.format(Locale.US, "feed attempts %d   missed %d",
                    csFired(), csMissed));
            telemetry.addLine(String.format(Locale.US,
                    "tps %.0f   ticks_s(min) %.0f   want %.0f   %s",
                    csMotor().getVelocity(), csTpsMin,
                    RobotHardware.rpmToTicksPerSec(csRpm(s)),
                    !csLive ? (csMotor().getPower() < 0 ? "reverse assist" : "idle")
                            : mech.isShotLoading() ? "LOADING" : csAtSpeed(s) ? "AT SPEED" : "spinning up"));
        }
        telemetry.addLine("");
        telemetry.addLine("load P" + csMech().countPollen + " N" + csMech().countNectar
                + "/4   state " + csMech().getCurrentState()
                + "   " + csMech().getOperationStatus());
        // If edges climbs and load does not, the ball is the wrong colour;
        // if neither climbs, the sensor never saw it.
        telemetry.addData("Storage", csMech().intakeStatus() + (csQueued ? " -> shot" : ""));
        telemetry.addData("Rejected", csMech().getRejected());
        telemetry.addLine(vision.intakeRaw());
        drawIntake();
        // Why the belt is not running. "clear" means nothing is holding it.
        telemetry.addLine("BLOCKED  " + csMech().beltBlockReason());
        telemetry.addLine(csMech().getShotNote());
        telemetry.addLine("");
        drawKnobs();
        telemetry.addLine("");
        telemetry.addLine("Set missed balls, then START once per trial");
        if (csFile != null) telemetry.addLine(csFile.getPath());
    }

    // One packet: graph channels plus the field overlay. Sent after
    // telemetry.update() so it is the last packet the dashboard sees, which
    // is the only way the overlay survives.
    private void csDash() {
        if (step != Step.CELLSHOT || (!CS_GRAPH && !CS_FIELD)) return;
        ShotPlanner.Shot s = csShot();
        Pose p = csPose();
        TelemetryPacket pk = MechController.newPacket();

        if (CS_GRAPH) {
            double tps = csMotor().getVelocity();
            // The CSV row itself, so a graph cursor reads off a whole row.
            pk.put("row_manual", csManual[csBall] == null ? 0 : 1);
            pk.put("row_ball", csBall);
            pk.put("row_mode", csMode);
            pk.put("row_x", p.x());
            pk.put("row_y", p.y());
            pk.put("row_heading", csYaw);
            pk.put("row_hood", s.valid ? csHood(s) : 0);
            pk.put("row_rpm", s.valid ? csRpm(s) : 0);
            pk.put("row_turret", s.valid ? s.turretDeg : 0);
            pk.put("row_turret_meas", turret.getMeasuredDeg());
            pk.put("row_fired", csFired());
            pk.put("row_missed", csMissed);
            pk.put("row_ticks_s", csTpsMin);
            pk.put("row_count", csRows.size());

            // Spin-up: want, have, and the sag the volley caused. The gate
            // is in ticks/s, so rpm would only be the same numbers scaled.
            pk.put("tps_want", s.valid ? RobotHardware.rpmToTicksPerSec(csRpm(s)) : 0);
            pk.put("tps_have", tps);

            // row_hood is the commanded angle; these are what each hood is
            // holding, so the idle one shows too.
            pk.put("deg_hoodPollen", HoodMap.pollenDeg(robot.hoodPollen.getPosition()));
            pk.put("deg_hoodNectar", HoodMap.nectarDeg(robot.hoodNectar.getPosition()));
            pk.put("deg_hood_clamp", csBall == 0 ? HoodMap.POLLEN_MAX_DEG
                                                 : HoodMap.NECTAR_MAX_DEG);

            pk.put("deg_turret_slip", turret.getSlipDeg());
            pk.put("sv_turretTrim", turret.getServoTrim());
            pk.put("tk_turret", robot.intakeMot.getCurrentPosition());
            pk.put("tk_conveyor", robot.conveyorMot.getCurrentPosition());

            pk.put("n_pollen", csMech().countPollen);
            pk.put("n_nectar", csMech().countNectar);
            pk.put("n_flowing", csMech().isFlowing() ? 1 : 0);
            if (CS_GRAPH_SENSORS) csSensors(pk);
        }
        if (CS_FIELD) csDrawField(pk, s, p);
        FtcDashboard.getInstance().sendTelemetryPacket(pk);
    }

    // Values the controller already read this loop. Reading the sensors
    // again here cost a dozen I2C round trips a loop, and at intake speed
    // a ball is only in front of the sensor for one or two loops -- that
    // is what was eating the counts.
    private void csSensors(TelemetryPacket pk) {
        pk.put("mm_intakeL", vision.intakeDistL());
        pk.put("mm_intakeR", vision.intakeDistR());
        pk.put("mm_bedPL", csMech().bedPollenMmL());
        pk.put("mm_bedPR", csMech().bedPollenMmR());
        pk.put("mm_bedNL", csMech().bedNectarMmL());
        pk.put("mm_bedNR", csMech().bedNectarMmR());
        // 0 none, 1 pollen, 2 nectar red, 3 nectar blue -- the detection
        // and which ball it was, in one channel.
        pk.put("c_intakeL", vision.intakeColL());
        pk.put("c_intakeR", vision.intakeColR());
        // Reference lines for the four distances above.
        pk.put("mm_intakeGate", VisionController.DISTANCE_INTAKE_MM);
        pk.put("mm_intakeGateR", IntakeController.RIGHT_TRIGGER_MM);
        pk.put("mm_bedGate", VisionController.DISTANCE_BED_MM);
        // passUnres tracks misses. passFall counts those accepted as pollen.
        if (csMechOn) {
            pk.put("n_passOpen", csMech().isPassOpen() ? 1 : 0);
            pk.put("n_passEps", csMech().getPassEpisodes());
            pk.put("n_passUnres", csMech().getPassUnclassified());
            pk.put("n_rejected", csMech().getRejected());
        }
    }

    private void csDrawField(TelemetryPacket pk, ShotPlanner.Shot s, Pose p) {
        Canvas f = pk.fieldOverlay();
        MechController.drawFieldImage(f);

        // The cell being shot at.
        f.setStroke("#FFC107").setStrokeWidth(1);
        MechController.strokeFieldCircle(f,
                csShooter().goalX(csTarget()), csShooter().goalY(csTarget()), 4.0);

        MechController.drawRobotOn(f, p.x(), p.y(), csYaw, s.valid);
    }

    // ---- knob abstraction, for the steps that are just numbers -------------
    private interface Getter { double get(); }
    private interface Setter { void set(double v); }

    private static final class Knob {
        final String name, fmt, owner;
        final Getter get; final Setter set;
        final double coarse, fine, lo, hi;
        Knob(String owner, String name, String fmt, double coarse, double fine,
             double lo, double hi, Getter get, Setter set) {
            this.owner = owner; this.name = name; this.fmt = fmt;
            this.coarse = coarse; this.fine = fine; this.lo = lo; this.hi = hi;
            this.get = get; this.set = set;
        }
        void nudge(int dir, boolean fineStep) {
            double v = get.get() + dir * (fineStep ? fine : coarse);
            set.set(v < lo ? lo : (v > hi ? hi : v));
        }
        String value() { return String.format(Locale.US, fmt, get.get()); }
    }

    // Both pages edit the setup controller directly. Keep tick and shot rows first.
    private final Knob[] intakeSettings = {
            new Knob("IntakeController", "BED_DELAY_MS", "%.0f ms", 50, 5, 0, 3000,
                    () -> IntakeController.BED_DELAY_MS, v -> IntakeController.BED_DELAY_MS = (long) v),
            new Knob("IntakeController", "REVERSE_MS", "%.0f ms", 50, 5, 0, 3000,
                    () -> IntakeController.REVERSE_MS, v -> IntakeController.REVERSE_MS = (long) v),
            new Knob("IntakeController", "INDEX_TICKS", "%.0f ticks", 10, 1, 1, 1000,
                    () -> IntakeController.INDEX_TICKS, v -> IntakeController.INDEX_TICKS = (int) v),
            new Knob("IntakeController", "ROLLER_POWER", "%.2f", 0.05, 0.01, 0, 1,
                    () -> IntakeController.ROLLER_POWER, v -> IntakeController.ROLLER_POWER = v),
            new Knob("VisionController", "DISTANCE_INTAKE_MM", "%.0f mm", 5, 1, 1, 150,
                    () -> VisionController.DISTANCE_INTAKE_MM, v -> VisionController.DISTANCE_INTAKE_MM = v),
            new Knob("IntakeController", "RIGHT_TRIGGER_MM", "%.0f mm", 2, 1, 1, 100,
                    () -> IntakeController.RIGHT_TRIGGER_MM, v -> IntakeController.RIGHT_TRIGGER_MM = v),
            new Knob("IntakeController", "RIGHT_CLEAR_MM", "%.0f mm", 2, 1, 2, 150,
                    () -> IntakeController.RIGHT_CLEAR_MM, v -> IntakeController.RIGHT_CLEAR_MM = v),
            new Knob("IntakeController", "CLEAR_MM", "%.0f mm", 5, 1, 1, 150,
                    () -> IntakeController.CLEAR_MM, v -> IntakeController.CLEAR_MM = v),
            new Knob("IntakeController", "BELT_POWER", "%.2f", 0.05, 0.01, 0, 1,
                    () -> IntakeController.BELT_POWER, v -> IntakeController.BELT_POWER = v),
            new Knob("IntakeController", "SHOOTER_REVERSE", "%.2f", 0.05, 0.01, 0, 1,
                    () -> IntakeController.SHOOTER_REVERSE, v -> IntakeController.SHOOTER_REVERSE = v),
            new Knob("MechController", "pollenGateTimer", "%.0f ms", 50, 5, 0, 3000,
                    () -> MechController.pollenGateTimer, v -> MechController.pollenGateTimer = (long) v),
            new Knob("IntakeController", "REJECT_POWER", "%.2f", 0.05, 0.01, 0, 1,
                    () -> IntakeController.REJECT_POWER, v -> IntakeController.REJECT_POWER = v),
            new Knob("IntakeController", "REJECT_MS", "%.0f ms", 50, 5, 0, 3000,
                    () -> IntakeController.REJECT_MS, v -> IntakeController.REJECT_MS = (long) v),
            new Knob("IntakeController", "VOTE_MS", "%.0f ms", 25, 5, 10, 1000,
                    () -> IntakeController.VOTE_MS, v -> IntakeController.VOTE_MS = (long) v),
            new Knob("IntakeController", "BED_CLEAR_MM", "%.0f mm", 5, 1, 1, 150,
                    () -> IntakeController.BED_CLEAR_MM, v -> IntakeController.BED_CLEAR_MM = v),
            new Knob("VisionController", "DISTANCE_BED_MM", "%.0f mm", 5, 1, 1, 150,
                    () -> VisionController.DISTANCE_BED_MM, v -> VisionController.DISTANCE_BED_MM = v),
    };

    private Knob[] knobs(Step s) {
        Knob[] base = pageKnobs(s);
        if (s != Step.INDEX && s != Step.CELLSHOT) return base;
        Knob[] all = java.util.Arrays.copyOf(base, base.length + intakeSettings.length);
        System.arraycopy(intakeSettings, 0, all, base.length, intakeSettings.length);
        return all;
    }

    private Knob[] pageKnobs(Step s) {
        switch (s) {
            case DEPLOY: return new Knob[] {
                new Knob("MechController", "DEPLOY_MS", "%.0f ms", 50, 10, 0, 3000,
                        () -> MechController.DEPLOY_MS,
                        v -> MechController.DEPLOY_MS = (long) v),
                new Knob("MechController", "DEPLOY_POWER", "%.2f", 0.05, 0.01, 0, 1,
                        () -> MechController.DEPLOY_POWER,
                        v -> MechController.DEPLOY_POWER = v),
                new Knob("MechController", "DEPLOY_SCOOP_DELAY_MS", "%.0f ms", 50, 10, 0, 2000,
                        () -> MechController.DEPLOY_SCOOP_DELAY_MS,
                        v -> MechController.DEPLOY_SCOOP_DELAY_MS = (long) v),
            };
            case SCOOP: return new Knob[] {
                new Knob("MechController", "FLOWER_REST", "%.3f", 0.025, 0.005, 0, 1,
                        () -> MechController.FLOWER_REST,
                        v -> MechController.FLOWER_REST = v),
                new Knob("MechController", "FLOWER_SCOOP", "%.3f", 0.025, 0.005, 0, 1,
                        () -> MechController.FLOWER_SCOOP,
                        v -> MechController.FLOWER_SCOOP = v),
                new Knob("MechController", "pollenGatePosition", "%.3f", 0.025, 0.005, 0, 1,
                        () -> MechController.pollenGatePosition,
                        v -> MechController.pollenGatePosition = v),
                new Knob("MechController", "pollenRestPosition", "%.3f", 0.025, 0.005, 0, 1,
                        () -> MechController.pollenRestPosition,
                        v -> MechController.pollenRestPosition = v),
                new Knob("MechController", "pollenGateTimer", "%.0f ms", 250, 50, 0, 15000,
                        () -> MechController.pollenGateTimer,
                        v -> MechController.pollenGateTimer = (long) v),
                new Knob("MechController", "FLOWER_SHAKE_END", "%.3f", 0.025, 0.005, 0, 1,
                        () -> MechController.FLOWER_SHAKE_END,
                        v -> MechController.FLOWER_SHAKE_END = v),
                new Knob("MechController", "SCOOP_DITHER_MS", "%.0f ms", 20, 5, 20, 1000,
                        () -> MechController.SCOOP_DITHER_MS,
                        v -> MechController.SCOOP_DITHER_MS = (long) v),
            };
            case BEDS: return new Knob[] {
                new Knob("MechController", "BED_POLLEN_ENGAGED", "%.3f", 0.010, 0.002, 0, 1,
                        () -> MechController.BED_POLLEN_ENGAGED,
                        v -> MechController.BED_POLLEN_ENGAGED = v),
                new Knob("MechController", "BED_POLLEN_DISENGAGED", "%.3f", 0.010, 0.002, 0, 1,
                        () -> MechController.BED_POLLEN_DISENGAGED,
                        v -> MechController.BED_POLLEN_DISENGAGED = v),
                new Knob("MechController", "BED_NECTAR_ENGAGED", "%.3f", 0.010, 0.002, 0, 1,
                        () -> MechController.BED_NECTAR_ENGAGED,
                        v -> MechController.BED_NECTAR_ENGAGED = v),
                new Knob("MechController", "BED_NECTAR_DISENGAGED", "%.3f", 0.010, 0.002, 0, 1,
                        () -> MechController.BED_NECTAR_DISENGAGED,
                        v -> MechController.BED_NECTAR_DISENGAGED = v),
            };
            case INDEX: return new Knob[] {
                new Knob("MechController", "TICKS_PER_POLLEN_STORAGE", "%.0f", 10, 2, 0, 1000,
                        () -> MechController.TICKS_PER_POLLEN_STORAGE,
                        v -> MechController.TICKS_PER_POLLEN_STORAGE = (int) v),
                new Knob("MechController", "TICKS_PER_NECTAR_STORAGE", "%.0f", 10, 2, 0, 1000,
                        () -> MechController.TICKS_PER_NECTAR_STORAGE,
                        v -> MechController.TICKS_PER_NECTAR_STORAGE = (int) v),
                new Knob("here", "alliance", "%.0f  (0=RED 1=BLUE)", 1, 1, 0, 1,
                        () -> csAlliance, v -> { if (csAlliance != (int) v) {
                            csAlliance = (int) v; csManual[0] = csManual[1] = null;
                            note = "alliance changed - reload and check counts";
                        } }),
            };
            case FEED: return new Knob[] {
                new Knob("MechController", "TICKS_INDEX_POLLEN", "%.0f", 25, 5, 0, 2000,
                        () -> MechController.TICKS_INDEX_POLLEN,
                        v -> MechController.TICKS_INDEX_POLLEN = (int) v),
                new Knob("MechController", "TICKS_INDEX_NECTAR", "%.0f", 25, 5, 0, 2000,
                        () -> MechController.TICKS_INDEX_NECTAR,
                        v -> MechController.TICKS_INDEX_NECTAR = (int) v),
                new Knob("MechController", "TICKS_INDEX_BOTH", "%.0f", 25, 5, 0, 2000,
                        () -> MechController.TICKS_INDEX_BOTH,
                        v -> MechController.TICKS_INDEX_BOTH = (int) v),
                new Knob("MechController", "CONVEYOR_POWER", "%.2f", 0.05, 0.01, 0.05, 1.0,
                        () -> MechController.CONVEYOR_POWER,
                        v -> MechController.CONVEYOR_POWER = v),
                new Knob("MechController", "NECTAR_CONVEYOR_POWER", "%.2f", 0.05, 0.01, 0, 1,
                        () -> MechController.NECTAR_CONVEYOR_POWER,
                        v -> MechController.NECTAR_CONVEYOR_POWER = v),
            };
            case DIP: return new Knob[] {
                new Knob("-", "test tunnel  0=pollen 1=nectar", "%.0f", 1, 1, 0, 1,
                        () -> dipNectar ? 1 : 0, v -> dipNectar = v >= 0.5),
                new Knob("-", "dip test rpm", "%.0f rpm", 250, 25, 0, 6500,
                        () -> dipRpm, v -> dipRpm = v),
                new Knob("MechController", "DIP_DROP_POLLEN", "%.0f", 10, 2, 0, 800,
                        () -> MechController.DIP_DROP_POLLEN,
                        v -> MechController.DIP_DROP_POLLEN = v),
                new Knob("MechController", "DIP_DROP_NECTAR", "%.0f", 10, 2, 0, 800,
                        () -> MechController.DIP_DROP_NECTAR,
                        v -> MechController.DIP_DROP_NECTAR = v),
                new Knob("MechController", "DIP_REFRACTORY_MS", "%.0f ms", 25, 5, 0, 2000,
                        () -> MechController.DIP_REFRACTORY_MS,
                        v -> MechController.DIP_REFRACTORY_MS = (long) v),
                new Knob("MechController", "DIP_MIN_BELT_FRAC", "%.2f", 0.05, 0.01, 0, 1.5,
                        () -> MechController.DIP_MIN_BELT_FRAC,
                        v -> MechController.DIP_MIN_BELT_FRAC = v),
                new Knob("MechController", "DIP_CURRENT_RISE_A", "%.1f A", 0.5, 0.1, 0, 20,
                        () -> MechController.DIP_CURRENT_RISE_A,
                        v -> MechController.DIP_CURRENT_RISE_A = v),
                new Knob("MechController", "DIP_USE_CURRENT", "%.0f", 1, 1, 0, 1,
                        () -> MechController.DIP_USE_CURRENT ? 1 : 0,
                        v -> MechController.DIP_USE_CURRENT = v >= 0.5),
            };
            case TURRET: return new Knob[] {
                new Knob("TurretController", "HOME_OFFSET_DEG", "%.1f deg", 5.0, 1.0, -190, 190,
                        () -> TurretController.HOME_OFFSET_DEG,
                        v -> TurretController.HOME_OFFSET_DEG = v),
                new Knob("TurretController", "ENCODER_COUPLED", "%.0f  (0=no 1=yes)", 1, 1, 0, 1,
                        () -> TurretController.ENCODER_COUPLED ? 1 : 0,
                        v -> TurretController.ENCODER_COUPLED = v >= 0.5),
                new Knob("TurretController", "CLOSED_LOOP", "%.0f  (0=no 1=yes)", 1, 1, 0, 1,
                        () -> TurretController.CLOSED_LOOP ? 1 : 0,
                        v -> TurretController.CLOSED_LOOP = v >= 0.5),
                new Knob("TurretController", "CL_KP", "%.2f", 0.05, 0.01, 0, 2,
                        () -> TurretController.CL_KP,
                        v -> TurretController.CL_KP = v),
                new Knob("TurretController", "CL_TOL_DEG", "%.2f deg", 0.25, 0.05, 0.1, 10,
                        () -> TurretController.CL_TOL_DEG,
                        v -> TurretController.CL_TOL_DEG = v),
                new Knob("TurretController", "CL_MAX_TRIM", "%.3f", 0.010, 0.002, 0, 0.3,
                        () -> TurretController.CL_MAX_TRIM,
                        v -> TurretController.CL_MAX_TRIM = v),
                new Knob("TurretController", "SERVO_MS_PER_TURRET_DEG", "%.2f", 0.10, 0.02, 0, 20,
                        () -> TurretController.SERVO_MS_PER_TURRET_DEG,
                        v -> TurretController.SERVO_MS_PER_TURRET_DEG = v),
                new Knob("TurretController", "SETTLE_BASE_MS", "%.0f ms", 10, 5, 0, 1000,
                        () -> TurretController.SETTLE_BASE_MS,
                        v -> TurretController.SETTLE_BASE_MS = (long) v),
                new Knob("TurretController", "ARRIVED_TOLERANCE_DEG", "%.1f deg", 0.5, 0.1, 0.1, 20,
                        () -> TurretController.ARRIVED_TOLERANCE_DEG,
                        v -> TurretController.ARRIVED_TOLERANCE_DEG = v),
                new Knob("TurretController", "SLIP_TOLERANCE_DEG", "%.1f deg", 1.0, 0.5, 0.5, 45,
                        () -> TurretController.SLIP_TOLERANCE_DEG,
                        v -> TurretController.SLIP_TOLERANCE_DEG = v),
            };
            case RANGE: return new Knob[] {
                new Knob("MechController", "FLOWER_DEPLOY_IN", "%.1f in", 0.5, 0.1, 0, 36,
                        () -> MechController.FLOWER_DEPLOY_IN,
                        v -> MechController.FLOWER_DEPLOY_IN = v),
                new Knob("MechController", "FLOWER_INTAKE_IN", "%.1f in", 0.5, 0.1, 0, 36,
                        () -> MechController.FLOWER_INTAKE_IN,
                        v -> MechController.FLOWER_INTAKE_IN = v),
                new Knob("MechController", "FLOWER_RETRACT_IN", "%.1f in", 0.5, 0.1, 0, 36,
                        () -> MechController.FLOWER_RETRACT_IN,
                        v -> MechController.FLOWER_RETRACT_IN = v),
            };
            case FIRE: return new Knob[] {
                new Knob("MechController", "FIRE_ONLY_WHEN_STEADY", "%.0f  (0=no 1=yes)", 1, 1, 0, 1,
                        () -> MechController.FIRE_ONLY_WHEN_STEADY ? 1 : 0,
                        v -> MechController.FIRE_ONLY_WHEN_STEADY = v >= 0.5),
                new Knob("MechController", "SHOOTER_READY_TOLERANCE", "%.3f", 0.01, 0.002, 0.5, 1.0,
                        () -> MechController.SHOOTER_READY_TOLERANCE,
                        v -> MechController.SHOOTER_READY_TOLERANCE = v),
                new Knob("MechController", "FIRE_MAX_SPEED_IN_S", "%.1f in/s", 0.5, 0.1, 0, 60,
                        () -> MechController.FIRE_MAX_SPEED_IN_S,
                        v -> MechController.FIRE_MAX_SPEED_IN_S = v),
                new Knob("MechController", "FIRE_MAX_TURN_DEG_S", "%.1f deg/s", 2.5, 0.5, 0, 180,
                        () -> MechController.FIRE_MAX_TURN_DEG_S,
                        v -> MechController.FIRE_MAX_TURN_DEG_S = v),
                new Knob("MechController", "PRE_SPIN_RELEASE_MS", "%.0f ms", 50, 10, 0, 5000,
                        () -> MechController.PRE_SPIN_RELEASE_MS,
                        v -> MechController.PRE_SPIN_RELEASE_MS = (long) v),
                new Knob("MechController", "SHOOTER_RECOVER_MS", "%.0f ms", 25, 5, 0, 2000,
                        () -> MechController.SHOOTER_RECOVER_MS,
                        v -> MechController.SHOOTER_RECOVER_MS = (long) v),
            };
            case FLOWERSHOT: return new Knob[] {
                new Knob("MechController", "FLOWER_POLLEN_RPM", "%.0f rpm", 50, 10, 0, 6500,
                        () -> MechController.FLOWER_POLLEN_RPM,
                        v -> MechController.FLOWER_POLLEN_RPM = v),
                new Knob("MechController", "FLOWER_NECTAR_RPM", "%.0f rpm", 50, 10, 0, 6500,
                        () -> MechController.FLOWER_NECTAR_RPM,
                        v -> MechController.FLOWER_NECTAR_RPM = v),
                new Knob("MechController", "FLOWER_HOOD_DEG", "%.1f deg", 1.0, 0.5, 55, 80,
                        () -> MechController.FLOWER_HOOD_DEG,
                        v -> MechController.FLOWER_HOOD_DEG = v),
                new Knob("MechController", "FLOWER_AIM_TRIM_POLLEN", "%.1f deg", 1.0, 0.2, -45, 45,
                        () -> MechController.FLOWER_AIM_TRIM_POLLEN,
                        v -> MechController.FLOWER_AIM_TRIM_POLLEN = v),
                new Knob("MechController", "FLOWER_AIM_TRIM_NECTAR", "%.1f deg", 1.0, 0.2, -45, 45,
                        () -> MechController.FLOWER_AIM_TRIM_NECTAR,
                        v -> MechController.FLOWER_AIM_TRIM_NECTAR = v),
            };
            case CELLSHOT: return new Knob[] {
                new Knob("here", "stand", "%.0f  (0-5 stands, 6,7 match, 8 MEASURED)", 1, 1, 0, 8,
                        () -> csPreset,
                        v -> { csCustomPose = false; csPreset = (int) v; csYaw = CS_DEFAULT_YAW[csPreset]; }),
                new Knob("here", "ball", "%.0f  (0=POLLEN 1=NECTAR)", 1, 1, 0, 1,
                        () -> csBall, v -> csBall = (int) v),
                new Knob("here", "mode", "%.0f  (0=SINGLE 1=MAGAZINE)", 1, 1, 0, 1,
                        () -> csMode,
                        v -> { csMode = (int) v; csStop(); }),
                new Knob("here", "alliance", "%.0f  (0=RED 1=BLUE)", 1, 1, 0, 1,
                        () -> csAlliance, v -> { if (csAlliance != (int) v) {
                            csAlliance = (int) v; csManual[0] = csManual[1] = null;
                            note = "alliance changed - reload and check counts";
                        } }),
                new Knob("here", "center X", "%.2f in", 1, 0.25, 0, 144,
                        () -> csPose().x(), v -> csEditPose(0, v)),
                new Knob("here", "center Y", "%.2f in", 1, 0.25, 0, 144,
                        () -> csPose().y(), v -> csEditPose(1, v)),
                new Knob("here", "heading", "%.1f deg", 5, 0.5, 0, 359.5,
                        () -> csYaw, v -> csEditPose(2, v)),
                new Knob("here", "AUTO/MANUAL", "%.0f  (0=AUTO 1=MANUAL)", 1, 1, 0, 1,
                        () -> csManual[csBall] == null ? 0 : 1, v -> csTune(0, v)),
                new Knob("here", "wheel RPM", "%.0f rpm", 100, 10, 100, 6500,
                        () -> csShot().rpm, v -> csTune(1, v)),
                new Knob("here", "hood angle", "%.1f deg", 1, 0.1, HoodMap.HOOD_MIN_DEG, HoodMap.HOOD_MAX_DEG,
                        () -> csShot().hoodDeg, v -> csTune(2, v)),
                new Knob("here", "turret angle", "%+.1f deg", 2, 0.2,
                        -TurretController.TURRET_LIMIT_DEG, TurretController.TURRET_LIMIT_DEG,
                        () -> csShot().turretDeg, v -> csTune(3, v)),
                new Knob("MechController", "SHOOTER_READY_TOLERANCE", "%.2f", 0.01, 0.005, 0.70, 1.0,
                        () -> MechController.SHOOTER_READY_TOLERANCE,
                        v -> MechController.SHOOTER_READY_TOLERANCE = v),
                new Knob("here", "missed balls", "%.0f of the volley", 1, 1, 0, 6,
                        () -> csMissed, v -> csMissed = (int) v),
                // The magnetic switch is unreliable, so turret_meas gets
                // its zero from the stored turret zero instead.
                new Knob("here", "zero turret_meas", "%.0f  (RB = zero at turret 0)", 1, 1, 0, 1,
                        () -> 0.0,
                        v -> { if (v > 0.5) {
                                   turret.zeroAtServoZero();
                                   note = "turret moving to zero -- turret_meas zeroes when it settles";
                               } }),
                new Knob("ShooterRed", "hood trim (this ball)", "%+.1f deg", 1.0, 0.5, -20, 20,
                        () -> csBall == 0 ? ShooterRed.HOOD_TRIM_POLLEN
                                          : ShooterRed.HOOD_TRIM_NECTAR,
                        v -> { if (csBall == 0) ShooterRed.HOOD_TRIM_POLLEN = v;
                               else ShooterRed.HOOD_TRIM_NECTAR = v; }),
                new Knob("RobotHardware", "SHOOTER_EFF_POLLEN", "%.3f", 0.005, 0.001, 0.20, 0.60,
                        () -> RobotHardware.SHOOTER_EFF_POLLEN,
                        v -> RobotHardware.SHOOTER_EFF_POLLEN = v),
                new Knob("RobotHardware", "SHOOTER_EFF_NECTAR", "%.3f", 0.005, 0.001, 0.20, 0.60,
                        () -> RobotHardware.SHOOTER_EFF_NECTAR,
                        v -> RobotHardware.SHOOTER_EFF_NECTAR = v),
                new Knob("VisionController", "cam stream", "%.0f  (0=off 1=ON)", 1, 1, 0, 1,
                        () -> VisionController.DASHBOARD_STREAM ? 1 : 0,
                        v -> VisionController.DASHBOARD_STREAM = v >= 0.5),
                new Knob("VisionController", "cam", "%.0f  (0=C270 1=LIMELIGHT)", 1, 1, 0, 1,
                        () -> VisionController.DASHBOARD_CAM,
                        v -> VisionController.DASHBOARD_CAM = (int) v),
                new Knob("ShooterRed", "AIM_TRIM_DEG", "%+.1f deg", 1.0, 0.2, -30, 30,
                        () -> ShooterRed.AIM_TRIM_DEG,
                        v -> ShooterRed.AIM_TRIM_DEG = v),
                new Knob("ShooterRed", "AIM_SIGN", "%+.0f  (+1 = clockwise positive)", 2, 2, -1, 1,
                        () -> ShooterRed.AIM_SIGN,
                        v -> ShooterRed.AIM_SIGN = v >= 0 ? 1 : -1),
            };
            default: return new Knob[0];
        }
    }

    // ---- lifecycle ---------------------------------------------------------

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry,
                FtcDashboard.getInstance().getTelemetry());
        try {
            robot = new RobotHardware(hardwareMap, telemetry);
        } catch (Exception e) {
            telemetry.addLine("RobotHardware FAILED to construct:");
            telemetry.addLine(e.getMessage());
            telemetry.addLine("");
            telemetry.addLine("A config name does not match. Fix that before anything else.");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) { sleep(100); }
            return;
        }

        widen(robot.turretRot);
        widen(robot.hoodPollen);
        widen(robot.hoodNectar);
        widen(robot.gatePollen);

        turret = new TurretController(robot);
        vision = new VisionController(robot, new ShotPlanner(ShotPlanner.Alliance.RED));
        vision.initAprilTag();
        vision.startHiveAprilTagPipeline();

        dirMotors = new DcMotor[] { robot.intakeMot, robot.conveyorMot,
                                    robot.pollenShootingMot, robot.nectarShootingMot };
        dirNames = new String[] { "intakeMot", "conveyorMot",
                                  "pollenShootingMot", "nectarShootingMot" };
        servos = new Servo[] { robot.turretRot, robot.hoodPollen, robot.hoodNectar,
                               robot.flowerIntake, robot.conveyorPollen, robot.conveyorNectar,
                               robot.gatePollen };
        servoNames = new String[] { "turretRot", "hoodPollen", "hoodNectar",
                                    "flowerIntake", "conveyorPollen", "conveyorNectar",
                                    "gatePollen" };
        servoPos = new double[] {
                TurretController.SERVO_AT_ZERO,
                HoodMap.POLLEN_INIT_POS,
                HoodMap.NECTAR_INIT_POS,
                MechController.FLOWER_REST,
                MechController.bedPollenPos(true),
                MechController.bedNectarPos(true),
                MechController.pollenGatePosition };
        servoLo = new Double[servos.length];
        servoHi = new Double[servos.length];

        dirOpen = new boolean[dirMotors.length];
        dirOpen[0] = true;

        telemetry.addLine("ROBOT SETUP -- " + Step.values().length + " steps, dpad L/R to walk them.");
        telemetry.addLine("");
        telemetry.addLine("Robot ON BLOCKS. gamepad1 only.");
        telemetry.addLine("Nothing is saved: read DUMP (step 30) before you stop.");
        telemetry.addLine("");
        telemetry.addLine("Press START.");
        telemetry.setAutoClear(false);
        while (opModeInInit()) {
            vision.serviceDashboardStream();
            telemetry.update();
            sleep(50);
        }
        telemetry.setAutoClear(true);
        telemetry.clearAll();

        boolean pL=false,pR=false,pU=false,pD=false;
        boolean pA=false,pB=false,pX=false,pY=false,pLB=false,pRB=false,pBk=false,pSt=false;

        while (opModeIsActive()) {
            boolean l=gamepad1.dpad_left, r=gamepad1.dpad_right;
            boolean u=gamepad1.dpad_up,   d=gamepad1.dpad_down;
            boolean a=gamepad1.a, b=gamepad1.b, x=gamepad1.x, y=gamepad1.y;
            boolean lb=gamepad1.left_bumper, rb=gamepad1.right_bumper, bk=gamepad1.back;

            boolean leaving = (l && !pL) || (r && !pR);
            if (leaving) { stopEverything(); waitForYRelease = y; pwmTarget = null; }
            if (step == Step.DIRECTION && ((u && !pU) || (d && !pD))) stopDirectionMotors();

            if (l && !pL) { step = prev(step); sel = 0; note = ""; servoMark = null; resetEnc(); }
            if (r && !pR) { step = next(step); sel = 0; note = ""; servoMark = null; resetEnc(); }
            if (leaving) enterStep();
            if (step == Step.BALLS) ensureCamera();

            int n = Math.max(1, rows(step));
            if (u && !pU) sel = (sel + n - 1) % n;
            if (d && !pD) sel = (sel + 1) % n;
            if (step == Step.BEDS) bedPattern = sel % 4;

            if (pwmTarget != null && (u || d || l || r || lb || rb || y
                    || gamepad1.left_trigger > 0.5 || gamepad1.right_trigger > 0.5)) {
                pwmTarget = null;
                note = String.format(Locale.US, "HALTED at %.4f", turretPos);
            }

            if (lb && !pLB) adjust(-1, false);
            if (rb && !pRB) adjust(+1, false);
            if (gamepad1.left_trigger  > 0.5) adjust(-1, true);
            if (gamepad1.right_trigger > 0.5) adjust(+1, true);

            if (a && !pA) actionA();
            if (b && !pB) actionB();
            if (x && !pX) actionX();
            if (y && !pY) actionY();
            if (bk && !pBk) { stopEverything(); step = Step.DUMP; dumpToLog(); note = "dump written to the log"; }

            boolean st = gamepad1.start;
            if (st && !pSt && step == Step.CELLSHOT) csRecord();
            if (st && !pSt && step == Step.SERVO_LIMITS) servoSwapEnds();

            pL=l;pR=r;pU=u;pD=d;pA=a;pB=b;pX=x;pY=y;pLB=lb;pRB=rb;pBk=bk;pSt=st;

            service();
            push();
            draw();
        }
        // Cell shot overrides statics the teleops share, so restore them even
        // when the op mode is stopped from inside CELLSHOT.
        csMechExit();
        stopEverything();
        if (vision != null) vision.stopDashboardStream();
        if (vision != null) vision.stop();
    }

    private int rows(Step s) {
        switch (s) {
            case HOME:         return 3;
            case PWM_CHECK:    return 2;
            case SERVO_LIMITS: return servos.length;
            case DIRECTION: return dirMotors.length;
            case SHOOTER:   return 5;
            case COLOR:     return 6;
            case BALLS:     return 5;
            case LIMELIGHT: return 10;
            case BEDS:      return 4;
            default:        return Math.max(1, knobs(s).length);
        }
    }

    private void widen(Servo s) {
        if (s instanceof ServoImplEx) {
            ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    private int servoIdx() { return sel % servos.length; }

    private void push() {
        if (homing) return;
        switch (step) {
            case SERVO_LIMITS:
                servos[servoIdx()].setPosition(clamp01(servoPos[servoIdx()]));
                break;
            case PWM_CHECK:
            case LIMIT_POLARITY:
            case TURRET_SIGN:
            case ENCODER_SIGN:
            case TURRET_ZERO:
                robot.turretRot.setPosition(clamp01(turretPos));
                break;
            case HOOD_POLLEN:
                robot.hoodPollen.setPosition(clamp01(pollenHoodPos));
                break;
            case HOOD_NECTAR:
                robot.hoodNectar.setPosition(clamp01(nectarHoodPos));
                break;
            default: break;
        }
    }

    // Steps 22 and 23 drive the servo to turretPos every loop, and
    // turretPos is shared with the other turret steps. Re-seed it from
    // the stored zero on entry so passing through cannot move the zero.
    private void enterStep() {
        if (step == Step.ENCODER_SIGN || step == Step.TURRET_ZERO) {
            turretPos = turretZero == null ? TurretController.SERVO_AT_ZERO : turretZero;
        }
    }

    // ---- adjust ------------------------------------------------------------

    private void adjust(int dir, boolean fine) {
        if (csLive || csQueued || (csMechOn && mech.storageBusy())) {
            note = "finish storage/shot or B to stop before editing"; return;
        }
        switch (step) {
            case HOME:
                if ((sel % 3) == 0) {
                    TurretController.SEARCH_SPAN_DEG = clampR(
                            TurretController.SEARCH_SPAN_DEG + dir * (fine ? 1.0 : 10.0),
                            5.0, 190.0);
                } else if ((sel % 3) == 1) {
                    TurretController.SERVO_AT_ZERO = clampR(
                            TurretController.SERVO_AT_ZERO + dir * (fine ? 0.0020 : 0.0100),
                            0.0, 1.0);
                    robot.turretRot.setPosition(TurretController.SERVO_AT_ZERO);
                } else if (dir > 0) {
                    // No switch: take the zero from SERVO_AT_ZERO instead.
                    homing = false;
                    turret.zeroAtServoZero();
                    note = "turret moving to zero -- measured zeroes when it settles";
                }
                break;
            case SERVO_LIMITS:
                servoPos[servoIdx()] = clamp01(servoPos[servoIdx()]
                        + dir * (fine ? fineStep(servoIdx()) : coarseStep(servoIdx())));
                break;
            case PWM_CHECK:
                if ((sel % 2) == 0) {
                    TurretController.TURRET_LIMIT_DEG = clampR(
                            TurretController.TURRET_LIMIT_DEG + dir * (fine ? 1.0 : 5.0),
                            5.0, 190.0);
                } else {
                    TurretController.TURRET_TRAVEL_DEG = clampR(
                            TurretController.TURRET_TRAVEL_DEG + dir * (fine ? 5.0 : 25.0),
                            90.0, 1800.0);
                }
                break;
            case LIMIT_POLARITY:
            case TURRET_SIGN:
            case ENCODER_SIGN:
            case TURRET_ZERO:
                turretPos = clampR(turretPos + dir * (fine ? 0.0005 : 0.0100),
                                   turretPosMin(), turretPosMax());
                break;
            case HOOD_POLLEN:
                pollenHoodPos = clamp01(pollenHoodPos + dir * (fine ? 0.0005 : 0.0100));
                break;
            case HOOD_NECTAR:
                nectarHoodPos = clamp01(nectarHoodPos + dir * (fine ? 0.0005 : 0.0100));
                break;
            case DIRECTION:
                dirPower = clampR(dirPower + dir * (fine ? 0.02 : 0.10), 0.05, 1.0);
                break;
            case SHOOTER:
                switch (sel % 5) {
                    case 0: targetRpm = clampR(targetRpm + dir * (fine ? 25 : 250), 0, 6500); break;
                    case 1: kP = clampR(kP + dir * (fine ? 0.05 : 0.5), 0, 200); applyPidf(); break;
                    case 2: kI = clampR(kI + dir * (fine ? 0.005 : 0.05), 0, 50); applyPidf(); break;
                    case 3: kD = clampR(kD + dir * (fine ? 0.05 : 0.5), 0, 200); applyPidf(); break;
                    case 4: kF = clampR(kF + dir * (fine ? 0.05 : 0.5), 0, 100); applyPidf(); break;
                }
                resetSpread();
                break;
            case BALLS: {
                BallDetector.BallType[] ts = BallDetector.BallType.values();
                if ((sel % 5) == 0) { ballTypeIdx = (ballTypeIdx + dir + ts.length) % ts.length; break; }
                BallDetector.BallType bt = ts[ballTypeIdx % ts.length];
                double[] gg = BallDetector.getGate(bt);
                double st = fine ? 1 : 5;
                switch (sel % 5) {
                    case 1: gg[0] = clampR(gg[0] + dir * st, 0, 179); break;
                    case 2: gg[1] = clampR(gg[1] + dir * st, 0, 179); break;
                    case 3: gg[2] = clampR(gg[2] + dir * (fine ? 5 : 20), 0, 255); break;
                    case 4: gg[3] = clampR(gg[3] + dir * (fine ? 5 : 20), 0, 255); break;
                }
                BallDetector.setGate(bt, gg[0], gg[1], gg[2], gg[3]);
                note = String.format(Locale.US, "%s  H %.0f-%.0f  S>%.0f  V>%.0f",
                        bt, gg[0], gg[1], gg[2], gg[3]);
                break;
            }
            default: {
                Knob[] k = knobs(step);
                if (k.length == 0) return;
                k[sel % k.length].nudge(dir, fine);
                if (step == Step.BEDS) driveBeds();
                if (step == Step.SCOOP) driveScoop();
                break;
            }
        }
    }

    // ---- actions -----------------------------------------------------------

    private void actionA() {
        switch (step) {
            case DIRECTION:
                startDirection(+1);
                break;
            case BALLS:
                BallDetector.SIZE_CHECK = !BallDetector.SIZE_CHECK;
                note = BallDetector.SIZE_CHECK
                        ? "size check ON -- ball must be ON THE FLOOR"
                        : "size check OFF -- handheld balls will register";
                break;
            case SERVO_LIMITS:
                servoLo[servoIdx()] = servoPos[servoIdx()];
                if (servoIdx() == 0) turretLoTicks = robot.intakeMot.getCurrentPosition();
                note = String.format(Locale.US, "%s LOW stop = %.4f%s",
                        servoNames[servoIdx()], servoPos[servoIdx()],
                        servoIdx() == 0 ? "  (encoder " + turretLoTicks + ")" : "");
                break;
            case HOME:
                startHoming(false);
                break;
            case PWM_CHECK:
                pwmTarget = turretPosMin();
                // (placeholder-safe: PWM_CHECK keeps its own handler below)
                note = String.format(Locale.US,
                        "ramping to %.3f (-190 deg). ANY BUTTON HALTS IT.",
                        turretPosMin());
                break;
            case ENCODER:
                encZero = robot.intakeMot.getCurrentPosition();
                note = "zeroed -- now turn the turret through a known angle";
                break;
            case LIMIT_POLARITY:
                limitAtHome = robot.magneticLimitSwitch.getState();
                TurretController.LIMIT_TRIGGERED_STATE = limitAtHome;
                note = "recorded: switch reads " + limitAtHome + " AT HOME";
                break;
            case TURRET_SIGN:
                turretSign = (turretSign != null && turretSign > 0) ? -1 : +1;
                TurretController.SERVO_SIGN = turretSign;
                if (encoderSign != null && encoderToServoSign != null) applyEncoderSign();
                note = "SERVO_SIGN = " + String.format(Locale.US, "%+d", turretSign)
                     + "   (A toggles, Y re-runs the move)";
                break;
            case ENCODER_SIGN:
                note = "use Y to run the test, not A";
                break;
            case TURRET_ZERO:
                turretZero = turretPos;
                if (homeMarkTicks == null) {
                    note = String.format(Locale.US,
                            "SERVO_AT_ZERO = %.4f. For HOME_OFFSET_DEG: jog to the"
                            + " switch, press Y to mark, jog back here, press A.",
                            turretZero);
                } else {
                    homeOffsetDeg = TurretController.ENCODER_SIGN
                            * (homeMarkTicks - robot.intakeMot.getCurrentPosition())
                            * 360.0 / TurretController.ENCODER_TICKS_PER_REV;
                    TurretController.HOME_OFFSET_DEG = homeOffsetDeg;
                    note = String.format(Locale.US,
                            "SERVO_AT_ZERO = %.4f, HOME_OFFSET_DEG = %+.1f (measured)",
                            turretZero, homeOffsetDeg);
                }
                break;
            case HOOD_POLLEN:
                pollenAt55 = pollenHoodPos;
                note = String.format(Locale.US, "POLLEN_POS_AT_55 = %.4f", pollenAt55);
                break;
            case HOOD_NECTAR:
                nectarAt55 = nectarHoodPos;
                note = String.format(Locale.US, "NECTAR_POS_AT_55 = %.4f", nectarAt55);
                break;
            case DEPLOY:
                deployStartMs = System.currentTimeMillis();
                deployRunning = true;
                note = "running deploy -- watch the arm, then the scoop";
                break;
            case SCOOP:
                scoopAtPickup = false; driveScoop(); note = "at REST";
                break;
            case BEDS:
                driveBeds(); note = "commanded " + BED_NAMES[bedPattern % 4];
                break;
            case INDEX:
                if (!gamepad1.y && !gamepad1.b && !gamepad1.x && !feedRunning && !csMechOn) startIndex();
                break;
            case FEED:
                if (!gamepad1.b && !feedRunning) startFeed();
                break;
            case SHOOTER:
                openLoop = false;
                robot.pollenShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                robot.pollenShootingMot.setVelocity(RobotHardware.rpmToTicksPerSec(targetRpm));
                note = "pollen closed-loop at " + (int) targetRpm + " rpm";
                break;
            case DIP:
                dipSpinning = true;
                dipMotor().setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                dipMotor().setVelocity(RobotHardware.rpmToTicksPerSec(dipRpm));
                resetSpread();
                note = (dipNectar ? "nectar" : "pollen") + " flywheel at "
                     + (int) dipRpm + " rpm";
                break;
            case LIMELIGHT:
                vision.forcePipeline(sel % 10);
                note = "forced pipeline " + (sel % 10) + " and restarted";
                break;
            case FLOWERSHOT:
                fsStart();
                break;
            case CELLSHOT:
                if (!gamepad1.b && !gamepad1.x && !csLive) {
                    if (csMech().storageBusy()) csQueued = true;
                    else if (!gamepad1.y) csStart();
                }
                break;
            default: break;
        }
    }

    private void actionB() {
        switch (step) {
            case DIRECTION:
                startDirection(-1);
                break;
            case BALLS: {
                int ti = ballTypeIdx % 3;
                for (int ch = 0; ch < 3; ch++) {
                    ballLo[ti][ch] = Double.MAX_VALUE;
                    ballHi[ti][ch] = -Double.MAX_VALUE;
                }
                ballSamples[ti] = 0;
                note = "capture cleared for this colour";
                break;
            }
            case SERVO_LIMITS:
                servoHi[servoIdx()] = servoPos[servoIdx()];
                if (servoIdx() == 0) turretHiTicks = robot.intakeMot.getCurrentPosition();
                note = String.format(Locale.US, "%s HIGH stop = %.4f%s",
                        servoNames[servoIdx()], servoPos[servoIdx()],
                        servoIdx() == 0 ? "  (encoder " + turretHiTicks + ")" : "");
                break;
            case HOME:
                startHoming(true);
                break;
            case PWM_CHECK:
                pwmTarget = turretPosMax();
                note = String.format(Locale.US,
                        "ramping to %.3f (+190 deg). ANY BUTTON HALTS IT.",
                        turretPosMax());
                break;
            case SCOOP:
                scoopAtPickup = true; driveScoop(); note = "at SCOOP";
                break;
            case BEDS:
                bedPattern = (bedPattern + 1) % 4; sel = bedPattern; driveBeds();
                note = BED_NAMES[bedPattern];
                break;
            case INDEX:
                csMechExit();
                if (mech != null) mech.countPollen = mech.countNectar = 0;
                stopFeed(); note = "stopped and counts cleared";
                break;
            case FEED:
                stopFeed(); note = "stopped";
                break;
            case SHOOTER:
                openLoop = false;
                robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                robot.nectarShootingMot.setVelocity(RobotHardware.rpmToTicksPerSec(targetRpm));
                note = "nectar closed-loop at " + (int) targetRpm + " rpm";
                break;
            case DIP:
                stopDip(); note = "stopped";
                break;
            case FLOWERSHOT:
                fsStop(); note = "stopped";
                break;
            case CELLSHOT:
                csStop(); note = "stopped";
                break;
            case LIMIT_POLARITY: limitAtHome = null; note = "cleared"; break;
            case TURRET_SIGN:    turretSign = null;  note = "cleared"; break;
            case ENCODER_SIGN:   encoderSign = null; encoderTicksPerRev = null; note = "cleared"; break;
            case TURRET_ZERO:    turretZero = null; homeMarkTicks = null;
                                 homeOffsetDeg = null; note = "cleared"; break;
            case HOOD_POLLEN:    pollenAt55 = null;  note = "cleared"; break;
            case HOOD_NECTAR:    nectarAt55 = null;  note = "cleared"; break;
            default: break;
        }
    }

    private void actionX() {
        switch (step) {
            case LIMELIGHT:
                VisionController.DASHBOARD_STREAM = !VisionController.DASHBOARD_STREAM;
                note = "dashboard stream " + (VisionController.DASHBOARD_STREAM ? "ON" : "off");
                break;
            case DIRECTION:
                dirMotor().setPower(0);
                dirCmdActive = false;
                dirOpen[dirIdx()] = (dirIdx() == 0);
                note = "stopped, " + dirNames[dirIdx()]
                     + " re-armed " + (dirIdx() == 0 ? "open" : "closed") + " loop";
                break;
            case HOME:
                homing = false;
                note = "homing abandoned, turret held where it is";
                break;
            case PWM_CHECK:
                if (pwmTarget != null) {
                    pwmTarget = null;
                    note = String.format(Locale.US, "HALTED at %.4f", turretPos);
                } else {
                    pwmTarget = TurretController.SERVO_AT_ZERO;
                    note = "ramping back to centre";
                }
                break;
            case LIMIT_POLARITY:
            case TURRET_SIGN:
            case ENCODER_SIGN:
            case TURRET_ZERO:
                turretPos = TurretController.SERVO_AT_ZERO;
                robot.turretRot.setPosition(turretPos);
                note = "turret back to SERVO_AT_ZERO";
                break;
            case SHOOTER:
                stopShooters(); note = "stopped";
                break;
            case DIP:
                resetSpread(); resetAmps(); note = "spread and amp peaks reset";
                break;
            case COLOR:
                for (int k = 0; k < 6; k++) resetColor(k);
                note = "capture cleared, all six";
                break;
            case BALLS:
                BallDetector.FRAME_IS_BGR = !BallDetector.FRAME_IS_BGR;
                note = "reading frames as " + (BallDetector.FRAME_IS_BGR ? "BGR" : "RGB")
                     + " -- re-measure all three gates";
                break;
            case FLOWERSHOT:
                fsStop();
                fsBall = 1 - fsBall;
                note = (fsBall == 0 ? "POLLEN" : "NECTAR") + " selected -- A to spin up";
                break;
            case CELLSHOT:
                csStop();
                csBall = 1 - csBall;
                note = (csBall == 0 ? "POLLEN" : "NECTAR") + " selected -- A to spin up";
                break;
            default: note = "no X action on this step"; break;
        }
    }

    private void actionY() {
        switch (step) {
            case LIMELIGHT:
                VisionController.DASHBOARD_CAM = VisionController.DASHBOARD_CAM == 1 ? 0 : 1;
                note = "streaming " + (VisionController.DASHBOARD_CAM == 1 ? "LIMELIGHT" : "C270");
                break;
            case DIRECTION: {
                DcMotor m = dirMotor();
                m.setPower(0);
                m.setDirection(m.getDirection() == DcMotor.Direction.FORWARD
                        ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
                dirZero = m.getCurrentPosition();
                note = dirNames[dirIdx()] + " now " + m.getDirection()
                     + "  -- NOT saved, edit RobotHardware";
                break;
            }
            case ENCODER:
                runLashTest();
                break;
            case PWM_CHECK:
                runBreakawayTest();
                break;
            case COLOR:
                colArmed = !colArmed;
                note = colArmed
                        ? "capturing -- hold a ball on, then take it away"
                        : "capture paused";
                break;
            case BALLS:
                if (vision.getBallDetector() == null) {
                    camTried = false;
                    ensureCamera();
                    break;
                }
                ballArmed = !ballArmed;
                note = ballArmed
                        ? "capturing -- roll the ball across the view"
                        : "capture paused";
                break;
            case DIP:
                if (!dipSpinning) {
                    note = "spin the wheel first with A, then Y to feed a ball";
                    break;
                }
                dipBaseline = dipMotor().getVelocity();
                dipMinSeen = dipBaseline;
                dipMeasured = null;
                dipCapture = true;
                dipCaptureMs = System.currentTimeMillis();
                dipPos = dipMotor().getCurrentPosition();
                dipLastMs = dipCaptureMs;
                dipBallDrop = 0;
                dipChain = true;
                robot.conveyorMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                robot.conveyorMot.setPower(dipNectar ? MechController.NECTAR_CONVEYOR_POWER : MechController.CONVEYOR_POWER);
                robot.intakeMot.setPower(MechController.FEED_ASSIST);
                if (dipNectar) conveyorNectarBed(true); else conveyorPollenBed(true);
                note = String.format(Locale.US,
                        "intake + belt running, baseline %.0f ticks/s", dipBaseline);
                break;
            case TURRET_SIGN:
            case ENCODER_SIGN:
                runSignTest();
                break;
            case TURRET_ZERO:
                boolean atSwitch = robot.magneticLimitSwitch.getState()
                        == TurretController.LIMIT_TRIGGERED_STATE;
                if (!atSwitch) {
                    note = "switch is NOT tripped here -- jog until 'limit switch"
                         + " raw' flips, then press Y";
                    break;
                }
                homeMarkTicks = robot.intakeMot.getCurrentPosition();
                note = "switch marked at " + homeMarkTicks
                     + " ticks. Now jog to TRUE FORWARD and press A.";
                break;
            case FLOWERSHOT:
                if (!fsLive) note = "press A to spin up first";
                break;
            case INDEX:
            case CELLSHOT:
                note = "hold Y to intake, release to stop";
                break;
            case SHOOTER:
                openLoop = true;
                robot.pollenShootingMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                robot.pollenShootingMot.setPower(1.0);
                robot.nectarShootingMot.setPower(1.0);
                note = "FULL POWER free-run -- read ticks/s, then X to stop";
                break;
            case HOME:
                TurretController.SEARCH_FIRST_DIR = -TurretController.SEARCH_FIRST_DIR;
                note = "search will try " + (TurretController.SEARCH_FIRST_DIR > 0 ? "+" : "-")
                     + " first. Press A to home.";
                break;
            default:
                if (step == Step.SERVO_LIMITS && servoIdx() == 0) {
                    startHoming(false);
                    break;
                }
                if (markable(step)) {
                    double v = markableValue(step);
                    if (Double.isNaN(v)) { note = "nothing to mark here"; break; }
                    servoMark = (servoMark == null) ? v : null;
                    note = servoMark == null
                            ? "mark cleared"
                            : String.format(Locale.US,
                                "marked at %.4f -- now jog to the other stop", servoMark);
                } else {
                    note = "no Y action on this step";
                }
                break;
        }
    }

    // ---- the sign test -----------------------------------------------------
    private Integer encoderToServoSign;

    private void applyEncoderSign() {
        encoderSign = encoderToServoSign * TurretController.SERVO_SIGN;
        TurretController.ENCODER_SIGN = encoderSign;
    }

    private void runSignTest() {
        final double mag = SIGN_TEST_DEG / TurretController.TURRET_TRAVEL_DEG;
        int sdir = (turretPosMax() - turretPos) >= (turretPos - turretPosMin()) ? +1 : -1;
        final double dPos = sdir * mag;
        double sroom = sdir > 0 ? turretPosMax() - turretPos : turretPos - turretPosMin();
        if (sroom < mag) {
            note = String.format(Locale.US,
                    "only %.4f of room either side, need %.4f for a %.0f deg step. "
                    + "Jog back toward %.3f first.",
                    sroom, mag, SIGN_TEST_DEG, TurretController.SERVO_AT_ZERO);
            return;
        }

        posStart = turretPos;
        for (int i = 3; i > 0 && opModeIsActive(); i--) {
            telemetry.addLine("WATCH THE TURRET FROM ABOVE");
            telemetry.addLine("");
            telemetry.addData("raw servo step " + (sdir > 0 ? "+" : "-")
                    + (int) SIGN_TEST_DEG + " deg in", i);
            telemetry.update();
            sleep(600);
        }

        encStart = robot.intakeMot.getCurrentPosition();
        turretPos = clamp01(turretPos + dPos);
        robot.turretRot.setPosition(turretPos);
        sleep(1200);

        int dTicks = robot.intakeMot.getCurrentPosition() - encStart;
        double dDeg = dTicks * 360.0 / TurretController.ENCODER_TICKS_PER_REV;

        telemetry.addLine("HOLDING AT THE FAR END");
        telemetry.addLine("");
        telemetry.addData("ticks moved", dTicks);
        telemetry.addLine("");
        telemetry.addLine(sdir > 0
                ? "Returning in 2s. CW from above = SERVO_SIGN +1."
                : "Returning in 2s. This was a MINUS step: CW = SERVO_SIGN -1.");
        telemetry.update();
        sleep(2000);

        turretPos = posStart;
        robot.turretRot.setPosition(turretPos);

        if (Math.abs(dTicks) < 20) {
            note = "encoder barely moved (" + dTicks + " ticks). Did the TURRET move? "
                 + "If it did, the encoder is not reading: check it is in the "
                 + "encoder port matching intakeMot (E3).";
            return;
        }

        // sdir is the raw servo step. Convert it into clockwise-positive turret degrees.
        encoderToServoSign = (dTicks * sdir) > 0 ? +1 : -1;
        encoderTicksPerRev = Math.abs(dTicks) * 360.0 / SIGN_TEST_DEG;
        applyEncoderSign();

        // Same ticks read the other way: trust ENCODER_TICKS_PER_REV and the
        // servo units moved, and TURRET_TRAVEL_DEG falls out.
        impliedTravelDeg = Math.abs(dDeg) / Math.abs(dPos);

        note = String.format(Locale.US,
                "%d ticks (%.1f deg). ENCODER_SIGN=%+d, implied ticks/rev=%.0f, "
                + "implied TRAVEL=%.0f (in code %.0f). "
                + "Now press A to record SERVO_SIGN: that was a %s step, so CW = %s.",
                dTicks, encoderSign * dDeg, encoderSign, encoderTicksPerRev,
                impliedTravelDeg, TurretController.TURRET_TRAVEL_DEG,
                sdir > 0 ? "PLUS" : "MINUS",
                sdir > 0 ? "+1" : "-1");
    }

    // ---- per-loop service --------------------------------------------------

    private void service() {
        serviceHoming();
        serviceDipGate();
        if (vision != null) vision.serviceDashboardStream();
        serviceScoopStep();
        serviceFlowerShot();
        serviceCellShot();
        serviceDirectionFallback();
        servicePwmRamp();
        if (deployRunning) {
            long since = System.currentTimeMillis() - deployStartMs;
            if (since < MechController.DEPLOY_MS) {
                robot.intakeMot.setPower(MechController.DEPLOY_POWER);
            } else {
                robot.intakeMot.setPower(0);
                if (since >= MechController.DEPLOY_MS + MechController.DEPLOY_SCOOP_DELAY_MS) {
                    robot.flowerIntake.setPosition(MechController.FLOWER_REST);
                    deployRunning = false;
                    note = "deploy complete in " + since + " ms";
                }
            }
        }
        if (feedRunning && (!robot.conveyorMot.isBusy() || System.currentTimeMillis() - feedStartMs >= 2000)) {
            boolean timedOut = robot.conveyorMot.isBusy();
            stopFeed();
            if (timedOut) note = "belt timeout - stopped";
            else if (!dipCapture) {
                note = String.format(Locale.US, "feed done: %d ticks in %d ms",
                        robot.conveyorMot.getCurrentPosition() - feedStartPos,
                        System.currentTimeMillis() - feedStartMs);
            }
        }
        if (dipRecoverWatch) {
            long now = System.currentTimeMillis();
            double v = dipMotor().getVelocity();
            if (v >= dipBaseline * DIP_RECOVER_FRAC) {
                dipRecoverWatch = false;
                dipRecoverMs = now - dipMinMs;
                note = String.format(Locale.US,
                        "dip %.0f ticks/s, recovered in %d ms. SHOOTER_RECOVER_MS is %d.",
                        dipMeasured, dipRecoverMs, MechController.SHOOTER_RECOVER_MS);
            } else if (now - dipMinMs > DIP_RECOVER_TIMEOUT_MS) {
                dipRecoverWatch = false;
                note = String.format(Locale.US,
                        "did NOT recover to %.0f%% within %d ms -- still at %.0f of %.0f",
                        DIP_RECOVER_FRAC * 100, DIP_RECOVER_TIMEOUT_MS, v, dipBaseline);
            }
        }
        // Same test the detector runs: the drop from one sample to the next.
        // While idle it fills the NOISE figure, during a capture the BALL one.
        if (dipSpinning && step == Step.DIP) {
            long nowMs = System.currentTimeMillis();
            // Spin-up draws far more than a ball ever will, so nothing is
            // measured until the wheel is actually near its target.
            double tgt = RobotHardware.rpmToTicksPerSec(dipRpm);
            boolean upToSpeed = tgt > 0 && dipMotor().getVelocity() > tgt * 0.90;

            dipAmps = dipMotor().getCurrent(CurrentUnit.AMPS);
            if (upToSpeed) {
                if (dipAmpBase == 0) dipAmpBase = dipAmps;
                double over = dipAmps - dipAmpBase;
                if (dipCapture) { if (over > dipAmpBall)  dipAmpBall  = over; }
                else {
                    if (over > dipAmpNoise) dipAmpNoise = over;
                    if (over < 1.0) dipAmpBase = dipAmpBase * 0.97 + dipAmps * 0.03;
                }
            }

            // Let the interval grow rather than advancing the anchor: a tiny
            // dt invents a huge rate, and the next sample then looks like a
            // huge drop. That is where 1476 came from on a 1237 wheel.
            double dt = (nowMs - dipLastMs) / 1000.0;
            if (dt >= MechController.DIP_MIN_DT_S) {
                int pos = dipMotor().getCurrentPosition();
                int moved = Math.abs(pos - dipPos);
                dipLastMs = nowMs;
                // moved == 0 over a real interval is a repeated hub snapshot,
                // not a stopped wheel.
                if (upToSpeed && moved > 0 && dt <= MechController.DIP_MAX_DT_S) {
                    double actual = moved / dt;
                    if (dipRate > 0) {
                        double drop = dipRate - actual;
                        if (dipCapture) { if (drop > dipBallDrop) dipBallDrop = drop; }
                        else            { if (drop > dipNoiseDrop) dipNoiseDrop = drop; }
                    }
                    dipRate = actual;
                }
                dipPos = pos;
            }
        }
        if (dipCapture) {
            long nowMs = System.currentTimeMillis();
            double v = dipMotor().getVelocity();
            if (v < dipMinSeen) { dipMinSeen = v; dipMinMs = nowMs; }
            if (nowMs - dipCaptureMs > DIP_CAPTURE_MS) {
                dipCapture = false;
                dipMeasured = dipBaseline - dipMinSeen;
                dipRecoverMs = null;
                dipRecoverWatch = true;
                note = String.format(Locale.US,
                        "%s: ball drop %.0f, noise drop %.0f. Set DIP_DROP_%s %.0f.",
                        dipNectar ? "NECTAR" : "POLLEN", dipBallDrop, dipNoiseDrop,
                        dipNectar ? "NECTAR" : "POLLEN",
                        0.5 * (dipBallDrop + dipNoiseDrop));
            }
        }
        if (dipSpinning || openLoop || step == Step.SHOOTER) {
            double v = openLoop
                    ? Math.max(robot.pollenShootingMot.getVelocity(),
                               robot.nectarShootingMot.getVelocity())
                    : (step == Step.DIP ? dipMotor().getVelocity()
                                        : robot.pollenShootingMot.getVelocity());
            if (v > observedMaxTps) observedMaxTps = v;
            if (System.currentTimeMillis() - spreadResetMs > 2500) resetSpread();
            if (v < vMin) vMin = v;
            if (v > vMax) vMax = v;
        }
    }

    // ---- drawing -----------------------------------------------------------

    private void draw() {
        telemetry.addLine(String.format(Locale.US, "%d/%d  [%s]  %s",
                step.ordinal() + 1, Step.values().length, section(step), step));
        telemetry.addLine(hint(step));
        if (!note.isEmpty()) {
            telemetry.addLine("");
            telemetry.addLine("> " + note);
        }
        telemetry.addLine("");

        switch (step) {
            case DEVICES:        drawDevices();   break;
            case DIRECTION:      drawDirection(); break;
            case SERVO_LIMITS:   drawServoLimits(); break;
            case HOME:           drawHome();        break;
            case PWM_CHECK:      drawPwm();       break;
            case DIGITAL:        drawDigital();   break;
            case ENCODER:        drawEncoder();   break;
            case LIMIT_POLARITY:
            case TURRET_SIGN:
            case ENCODER_SIGN:
            case TURRET_ZERO:    drawTurretStep(); break;
            case HOOD_POLLEN:    drawHoodPollen(); break;
            case HOOD_NECTAR:    drawHoodNectar(); break;
            case SHOOTER:        drawShooter();   break;
            case COLOR:          drawColor();     break;
            case BALLS:          drawBalls();     break;
            case LIMELIGHT:      drawLimelight(); break;
            case PINPOINT:       drawPinpoint();  break;
            case FLOWERSHOT:     drawFlowerShot(); break;
            case CELLSHOT:       drawCellShot();  break;
            case DUMP:           drawDump();      break;
            default:             drawKnobs();     break;
        }

        telemetry.update();
        csDash();
    }

    private String hint(Step s) {
        switch (s) {
            case DEVICES:        return "everything resolved, or init would have failed";
            case DIRECTION:      return "A=fwd B=rev X=stop Y=flip | LB/RB power +-0.10,"
                                      + " triggers +-0.02   (MOVES MOTORS)";
            case SERVO_LIMITS:   return "A=LOW  B=HIGH  X=clear  Y=mark  START=swap"
                                      + "   (turret: Y=home)";
            case HOME:           return "dpad U/D pick row  A=home  X=abort  Y=flip side";
            case PWM_CHECK:      return "dpad U/D row  A/B sweep ends  X=halt/centre  Y=breakaway";
            case DIGITAL:        return "wave a magnet at the switch";
            case ENCODER:        return "A = zero here   Y = measure turret backlash";
            case LIMIT_POLARITY: return "jog to home, then A";
            case TURRET_SIGN:    return "Y = run the move   A = record what you saw";
            case ENCODER_SIGN:   return "Y = run the move (reads ticks automatically)";
            case TURRET_ZERO:    return "jog to dead ahead, then A";
            case HOOD_POLLEN:
            case HOOD_NECTAR:    return "jog to 55 deg then A   Y = mark/measure";
            case DEPLOY:         return "A = run the deploy sequence  (MOVES INTAKE)";
            case SCOOP:          return "A = REST   B = SCOOP + shake   Y = mark/measure";
            case BEDS:           return "A = command   B = next pattern";
            case INDEX: return "Hold Y=intake  A=manual rows 1-2  B=stop/reset";
            case FEED:           return "A = run selected row   B = stop  (MOVES BELT)";
            case SHOOTER:        return "A=pollen  B=nectar  Y=FULL POWER  X=stop";
            case DIP:            return "A=spin  B=STOP ALL  X=reset  Y=run chain + measure";
            case COLOR:          return "Y = arm (all six)   X = reset all";
            case LIMELIGHT:      return "dpad U/D pipeline  A=FORCE  X=stream on/off"
                                      + "  Y=C270/Limelight";
            case BALLS:          return "Y=capture  B=clear  X=BGR/RGB  A=size chk";
            case FLOWERSHOT:     return "A=load + spin up  X=ball  Y HOLD=belt  B=stop"
                                      + "   (SHOOTS A BALL)";
            case CELLSHOT:       return "Hold Y=intake | detection starts belt + reverse | A=queue shot"
                                      + "  B=stop+clear  X=ball  START=record";
            case DUMP:           return "paste into source -- NOTHING IS SAVED";
            default:             return "bumpers coarse   triggers fine";
        }
    }

    private void drawDevices() {
        telemetry.addLine("All 21 resolved, or init would have failed.");
        telemetry.addLine("");
        telemetry.addLine("4 motors  6 servos  6 colour  1 digital");
        telemetry.addLine("Webcam 1  limeLight  pinpoint  imu");
        telemetry.addLine("");
        telemetry.addLine("NOT checked here: LFMot RFMot LBMot RBMot.");
        telemetry.addLine("Those live in pedro/Constants.java and are only");
        telemetry.addLine("resolved once create() returns a Follower.");
    }

    private int dirIdx() { return sel % dirMotors.length; }
    private DcMotor dirMotor() { return dirMotors[dirIdx()]; }

    private void stopDirectionMotors() {
        for (DcMotor m : dirMotors) m.setPower(0);
        dirCmdActive = false;
    }

    private void startDirection(int sign) {
        int i = dirIdx();
        DcMotor m = dirMotors[i];
        DcMotor.RunMode want = dirOpen[i]
                ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER;
        if (m.getMode() != want) m.setMode(want);

        dirZero = m.getCurrentPosition();
        dirCmdPower = sign * dirPower;
        if (dirOpen[i]) {
            dirCmdPower = sign * Math.max(dirPower, DIR_OPEN_LOOP_MIN_POWER);
        }
        m.setPower(dirCmdPower);
        dirCmdMs = System.currentTimeMillis();
        dirCmdActive = true;
        note = String.format(Locale.US, "%s at %.2f  (%s)",
                sign > 0 ? "FORWARD" : "REVERSE", Math.abs(dirCmdPower),
                dirOpen[i] ? "open loop" : "closed loop");
    }

    private void serviceHoming() {
        // Zeroing from SERVO_AT_ZERO runs outside homing, so it needs
        // its own service: update() settles it and then stops.
        if (!homing) {
            if (turret.isZeroing()) {
                turret.update();
                if (!turret.isZeroing()) {
                    turretPos = clampR(TurretController.SERVO_AT_ZERO,
                                       turretPosMin(), turretPosMax());
                    note = "measured zeroed at the turret zero";
                }
            }
            return;
        }
        turret.update();

        TurretController.HomeState st = turret.getHomeState();
        if (st == TurretController.HomeState.HOMED
                || st == TurretController.HomeState.FAILED) {
            homing = false;
            double pos = TurretController.servoPositionFor(turret.getCommandedDeg());
            turretPos = clampR(pos, turretPosMin(), turretPosMax());
            if (servoPos != null) servoPos[0] = pos;
            note = turret.getHomeMessage();
        }
    }

    private void startHoming(boolean forceSearch) {
        homing = true;
        if (forceSearch) turret.beginSearch(); else turret.beginHoming();
        note = forceSearch ? "searching for the magnet..." : "homing...";
    }

    private void servicePwmRamp() {
        if (step != Step.PWM_CHECK || pwmTarget == null) return;
        double d = pwmTarget - turretPos;
        if (Math.abs(d) <= PWM_RAMP_PER_LOOP) {
            turretPos = pwmTarget;
            pwmTarget = null;
            note = String.format(Locale.US, "reached %.4f", turretPos);
            return;
        }
        turretPos = clampR(turretPos + Math.signum(d) * PWM_RAMP_PER_LOOP,
                           turretPosMin(), turretPosMax());
    }

    public static double BREAKAWAY_STEP = 0.0005;
    public static int BREAKAWAY_MAX_STEPS = 100;

    public static double LASH_STEP = 0.0005;
    public static int LASH_TICKS = 60;
    public static int LASH_MAX_STEPS = 400;
    private Double lashPos = null;

    private void runLashTest() {
        double start = clampR(TurretController.SERVO_AT_ZERO,
                              turretPosMin(), turretPosMax());
        robot.turretRot.setPosition(start);
        sleep(500);

        Double edgeA = creepToMotion(start, -1);
        if (edgeA == null) {
            note = "no encoder motion going down -- is the through-bore plugged in?";
            return;
        }
        sleep(300);
        Double edgeB = creepToMotion(edgeA, +1);
        if (edgeB == null) {
            note = "moved down but not back up -- turret may be against a stop";
            return;
        }

        lashPos = Math.abs(edgeB - edgeA);
        double leg1 = Math.abs(start - edgeA);
        double deg = TurretController.TURRET_TRAVEL_DEG;
        note = String.format(Locale.US,
                "LASH %.2f deg  leg1 %.2f  band %.4f..%.4f  %s",
                lashPos * deg, leg1 * deg,
                Math.min(edgeA, edgeB), Math.max(edgeA, edgeB),
                Math.abs(leg1 - lashPos) * deg < 3.0 ? "consistent" : "LEGS DISAGREE");
    }

    private Double creepToMotion(double from, int dir) {
        int t0 = robot.intakeMot.getCurrentPosition();
        double p = from;
        for (int n = 0; n < LASH_MAX_STEPS && opModeIsActive(); n++) {
            p = clampR(p + dir * LASH_STEP, turretPosMin(), turretPosMax());
            robot.turretRot.setPosition(p);
            sleep(30);
            if (Math.abs(robot.intakeMot.getCurrentPosition() - t0) >= LASH_TICKS) {
                return p;
            }
        }
        return null;
    }

    private void runBreakawayTest() {
        int startTicks = robot.intakeMot.getCurrentPosition();
        double p0 = turretPos;
        pwmTarget = null;

        int dir = (turretPosMax() - p0) >= (p0 - turretPosMin()) ? +1 : -1;
        double room = dir > 0 ? turretPosMax() - p0 : p0 - turretPosMin();
        double need = BREAKAWAY_STEP * BREAKAWAY_MAX_STEPS;
        if (room < need) {
            note = String.format(Locale.US,
                    "only %.4f of room either side, need %.4f. X to centre first.",
                    room, need);
            return;
        }

        for (int n = 1; n <= BREAKAWAY_MAX_STEPS && opModeIsActive(); n++) {
            turretPos = clampR(p0 + dir * n * BREAKAWAY_STEP, turretPosMin(), turretPosMax());
            robot.turretRot.setPosition(turretPos);
            sleep(120);

            int moved = Math.abs(robot.intakeMot.getCurrentPosition() - startTicks);
            telemetry.addLine("BREAKAWAY TEST -- creeping the command up");
            telemetry.addLine("");
            telemetry.addData("step", "%d of %d", n, BREAKAWAY_MAX_STEPS);
            telemetry.addData("command delta", "%+.4f  (%.1f deg)",
                    turretPos - p0,
                    Math.abs(turretPos - p0) * TurretController.TURRET_TRAVEL_DEG);
            telemetry.addData("encoder moved", "%d ticks   (need >20)", moved);
            telemetry.update();

            if (moved > 20) {
                double d = turretPos - p0;
                note = String.format(Locale.US,
                        "BROKE AWAY at %+.4f of command = %.1f deg of turret."
                        + " Under 1 deg is healthy; 5+ means it cannot aim.",
                        d, Math.abs(d) * TurretController.TURRET_TRAVEL_DEG);
                return;
            }
        }
        note = String.format(Locale.US,
                "no movement within %.4f (%.0f deg). Not stiction -- the turret"
                + " is jammed, or the servo is not driving this load at all.",
                BREAKAWAY_STEP * BREAKAWAY_MAX_STEPS,
                BREAKAWAY_STEP * BREAKAWAY_MAX_STEPS * TurretController.TURRET_TRAVEL_DEG);
    }

    private void serviceDirectionFallback() {
        if (step != Step.DIRECTION || !dirCmdActive) return;
        int i = dirIdx();
        if (dirOpen[i]) return;
        if (System.currentTimeMillis() - dirCmdMs < DIR_FALLBACK_MS) return;
        DcMotor m = dirMotors[i];
        if (Math.abs(m.getCurrentPosition() - dirZero) >= 10) return;

        dirOpen[i] = true;
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        double p = dirCmdPower >= 0
                ? Math.max(dirCmdPower, DIR_OPEN_LOOP_MIN_POWER)
                : Math.min(dirCmdPower, -DIR_OPEN_LOOP_MIN_POWER);
        m.setPower(p);
        dirCmdPower = p;
        note = dirNames[i] + ": nothing moved in " + DIR_FALLBACK_MS
             + "ms, now OPEN LOOP at " + String.format(Locale.US, "%.2f", Math.abs(p))
             + ". Dead encoder OR stalled motor -- turn it BY HAND:"
             + " delta moves = encoder fine, so the motor is not driving.";
    }

    private void drawDirection() {
        for (int i = 0; i < dirMotors.length; i++) {
            telemetry.addLine((i == dirIdx() ? "> " : "  ")
                    + String.format(Locale.US, "%-18s %-8s %s", dirNames[i],
                            dirMotors[i].getDirection(),
                            dirOpen[i] ? "open" : "closed"));
        }
        telemetry.addLine("");
        telemetry.addData("power", "%.2f  %s   [LB/RB 0.10, triggers 0.02, 0.05..1.00]",
                dirPower,
                dirOpen[dirIdx()] ? "= duty cycle" : "= fraction of max SPEED");
        if (dirOpen[dirIdx()] && dirPower < DIR_OPEN_LOOP_MIN_POWER) {
            telemetry.addData("note", "open loop floors at %.2f, so %.2f will not move it",
                    DIR_OPEN_LOOP_MIN_POWER, dirPower);
        }
        telemetry.addData("encoder delta", dirMotor().getCurrentPosition() - dirZero);
        if (dirIdx() == 0) {
            telemetry.addLine("  intakeMot's port reads the TURRET encoder, so");
            telemetry.addLine("  it runs open loop and delta stays 0. Expected.");
        }
        telemetry.addLine("");
        telemetry.addLine("Forward means: intake pulls IN, conveyor moves");
        telemetry.addLine("TOWARD the shooter, flywheels throw FORWARD.");
        telemetry.addLine("Y is live only -- edit RobotHardware to keep it.");
    }

    public static double TURRET_COARSE_STEP = 0.0300;
    public static double TURRET_FINE_STEP   = 0.0100;

    public static double FINE_STEP_DEG   = 0.01;
    public static double COARSE_STEP_DEG = 1.0;

    private double coarseStep(int i) { return stepFor(i, COARSE_STEP_DEG, 0.0100); }
    private double fineStep(int i)   { return stepFor(i, FINE_STEP_DEG,   0.0020); }

    private double stepFor(int i, double deg, double fallbackPos) {
        double dpu = servoDegPerUnit(i);
        return dpu > 0 ? deg / dpu : fallbackPos;
    }

    private void servoSwapEnds() {
        int i = servoIdx();
        if (servoLo[i] == null || servoHi[i] == null) {
            note = "record both ends first: A = LOW, B = HIGH";
            return;
        }
        boolean toHigh = Math.abs(servoPos[i] - servoLo[i])
                       < Math.abs(servoPos[i] - servoHi[i]);
        servoPos[i] = toHigh ? servoHi[i] : servoLo[i];
        double dpu = servoDegPerUnit(i);
        double span = Math.abs(servoHi[i] - servoLo[i]);
        note = String.format(Locale.US, "%s -> %s %.4f  (%.4f%s)",
                servoNames[i], toHigh ? "HIGH" : "LOW", servoPos[i], span,
                dpu > 0 ? String.format(Locale.US, " = %.1f deg", span * dpu) : "");
    }

    private double servoDeg(int i, double pos) {
        switch (i) {
            case 0: return TurretController.SERVO_SIGN
                    * (pos - TurretController.SERVO_AT_ZERO)
                    * TurretController.TURRET_TRAVEL_DEG;
            case 1: return HoodMap.pollenDeg(pos);
            case 2: return HoodMap.nectarDeg(pos);
            default: return Double.NaN;
        }
    }

    private double servoDegPerUnit(int i) {
        switch (i) {
            case 0: return TurretController.TURRET_TRAVEL_DEG;
            case 1: return 1.0 / HoodMap.POLLEN_POS_PER_DEG;
            case 2: return 1.0 / HoodMap.NECTAR_POS_PER_DEG;
            case 4:
            case 5:
            case 6: return MechController.MAX_CONVEYOR_ROTATION;
            default: return 0;
        }
    }

    private void drawServoLimits() {
        int i = servoIdx();
        for (int k = 0; k < servos.length; k++) {
            double d = servoDeg(k, servoPos[k]);
            String deg = Double.isNaN(d) ? "" : String.format(Locale.US, " %7.2f deg", d);
            telemetry.addLine(String.format(Locale.US, "%s%-15s %.4f [%s..%s]%s",
                    (k == i ? "> " : "  "), servoNames[k], servoPos[k],
                    servoLo[k] == null ? "  -  " : String.format(Locale.US, "%.3f", servoLo[k]),
                    servoHi[k] == null ? "  -  " : String.format(Locale.US, "%.3f", servoHi[k]),
                    deg));
        }
        telemetry.addLine("");
        double dpuNow = servoDegPerUnit(i);
        if (dpuNow > 0) {
            telemetry.addData("step", "bumpers %.2f deg (%.5f)   triggers %.2f deg (%.6f)",
                    COARSE_STEP_DEG, coarseStep(i), FINE_STEP_DEG, fineStep(i));
        } else {
            telemetry.addData("step", "bumpers %.4f   triggers %.4f   (no ratio)",
                    coarseStep(i), fineStep(i));
        }
        if (i == 0) {
            int now = robot.intakeMot.getCurrentPosition();
            telemetry.addData("turret encoder", "%d ticks", now);
            if (turretLoTicks != null && turretHiTicks != null) {
                double deg = Math.abs(turretHiTicks - turretLoTicks)
                        * 360.0 / TurretController.ENCODER_TICKS_PER_REV;
                telemetry.addData("MEASURED span", "%.1f deg   (%d .. %d)",
                        deg, turretLoTicks, turretHiTicks);
                telemetry.addData("vs TURRET_LIMIT_DEG", "%.0f deg of travel allowed",
                        2 * TurretController.TURRET_LIMIT_DEG);
                // Measured degrees over measured servo units. Does not use
                // TURRET_TRAVEL_DEG, so it can be used to correct it.
                if (servoLo[0] != null && servoHi[0] != null) {
                    double units = Math.abs(servoHi[0] - servoLo[0]);
                    if (units > 1e-6) {
                        double implied = deg / units;
                        telemetry.addData("implied TRAVEL", "%.0f deg/unit   (in code %.0f)%s",
                                implied, TurretController.TURRET_TRAVEL_DEG,
                                Math.abs(implied - TurretController.TURRET_TRAVEL_DEG) > 25
                                        ? "   !! aim scale is wrong" : "");
                    }
                }
            } else {
                telemetry.addLine("  A and B record the ENCODER too -- that span");
                telemetry.addLine("  is the one that repeats. Approach each stop");
                telemetry.addLine("  from the SAME side and let it settle first.");
            }
        }

        double dpu = servoDegPerUnit(i);
        if (servoLo[i] != null && servoHi[i] != null) {
            double span = Math.abs(servoHi[i] - servoLo[i]);
            if (dpu > 0) {
                telemetry.addData("span", "%.4f  =  %.1f deg", span, span * dpu);
            } else {
                telemetry.addData("span", "%.4f  (no ratio known)", span);
            }
        }
        if (servoMark != null) {
            double d = servoPos[i] - servoMark;
            if (dpu > 0) {
                telemetry.addData("gap from mark", "%+.4f  =  %+.1f deg", d, d * dpu);
            } else {
                telemetry.addData("gap from mark", "%+.4f", d);
            }
        }
        telemetry.addLine("");
        telemetry.addLine("CREEP up on each stop and STOP when it binds.");
        telemetry.addLine("A buzzing servo at rest is held against a stop.");
        telemetry.addLine("A records the LOW end, B the HIGH end.");
        telemetry.addLine("");
        telemetry.addLine("These limits are REFERENCE, not applied -- they");
        telemetry.addLine("tell you the room each later step has to work in.");
    }

    private void drawHome() {
        telemetry.addData("state", turret.getHomeState());
        telemetry.addData("message", turret.getHomeMessage());
        telemetry.addLine("");
        telemetry.addData("limit switch raw", robot.magneticLimitSwitch.getState()
                + (turret.isAtHomeSwitch() ? "   AT HOME" : ""));
        telemetry.addData("commanded deg", "%.1f", turret.getCommandedDeg());
        double hm = turret.getMeasuredDeg();
        telemetry.addData("measured deg", turret.isZeroing() ? "moving to zero..."
                : Double.isNaN(hm) ? "-- no zero yet: row 3, RB"
                : String.format(Locale.US, "%.1f", hm));
        telemetry.addData("encoder ticks", turret.getRawEncoderTicks());
        telemetry.addLine("");
        telemetry.addData("SERVO_AT_ZERO", "%.4f", TurretController.SERVO_AT_ZERO);
        telemetry.addData("SERVO_SIGN", "%+d", TurretController.SERVO_SIGN);
        telemetry.addData("LIMIT_TRIGGERED_STATE", TurretController.LIMIT_TRIGGERED_STATE);
        telemetry.addData("HOME_OFFSET_DEG", "%.1f", TurretController.HOME_OFFSET_DEG);
        telemetry.addLine("");
        telemetry.addLine(((sel % 3) == 0 ? "> " : "  ")
                + String.format(Locale.US, "SEARCH_SPAN_DEG   %.0f", TurretController.SEARCH_SPAN_DEG));
        telemetry.addLine(((sel % 3) == 1 ? "> " : "  ")
                + String.format(Locale.US, "start pos         %.4f  (where the sweep begins)",
                        TurretController.SERVO_AT_ZERO));
        telemetry.addLine(((sel % 3) == 2 ? "> " : "  ")
                + "zero measured     RB = call SERVO_AT_ZERO zero (no switch)");
        telemetry.addData("SEARCH_FIRST_DIR", "%+d   (Y flips it)",
                TurretController.SEARCH_FIRST_DIR);
        telemetry.addLine("");
        telemetry.addLine("A commands 0 and checks the switch; if it is not");
        telemetry.addLine("there it sweeps outward looking for the magnet and");
        telemetry.addLine("ADOPTS what it finds as the new SERVO_AT_ZERO.");
        telemetry.addLine("");
        telemetry.addLine("HOMED and pointing the wrong way = HOME_OFFSET_DEG,");
        telemetry.addLine("measured on step 10. FAILED = switch polarity, or");
        telemetry.addLine("the magnet is outside SEARCH_SPAN_DEG of zero.");
    }

    private void drawPwm() {
        telemetry.addLine("Does turretRot have its full 5 turns of PWM?");
        telemetry.addLine("");
        telemetry.addData("commanded", "%.4f", turretPos);
        telemetry.addLine("");
        telemetry.addLine(((sel % 2) == 0 ? "> " : "  ")
                + String.format(Locale.US, "TURRET_LIMIT_DEG   %.0f   (half the usable travel)",
                        TurretController.TURRET_LIMIT_DEG));
        telemetry.addLine(((sel % 2) == 1 ? "> " : "  ")
                + String.format(Locale.US, "TURRET_TRAVEL_DEG  %.0f   (deg per 1.0 of servo)",
                        TurretController.TURRET_TRAVEL_DEG));
        telemetry.addLine("");
        telemetry.addData("band", "%.3f .. %.3f  -> %.0f deg of sweep",
                turretPosMin(), turretPosMax(),
                2 * TurretController.TURRET_LIMIT_DEG);
        telemetry.addLine("A to B should move the turret by that figure.");
        telemetry.addLine("If it moves HALF, halve TURRET_TRAVEL_DEG.");
        telemetry.addLine("");
        telemetry.addData("ramping to", pwmTarget == null
                ? "-- idle --" : String.format(Locale.US, "%.4f", pwmTarget));
        telemetry.addLine("");
        telemetry.addLine("ANY BUTTON HALTS IT. X halts without moving further.");
        telemetry.addLine("Then dpad to jog it back out by hand.");
        telemetry.addLine("");
        telemetry.addLine("A then B sweeps the full TURRET band, not the full");
        telemetry.addLine("servo band -- 0.0/1.0 would be +/-450 deg into a stop.");
        telemetry.addLine("");
        telemetry.addLine("Turret should sweep 380 deg total. If it falls well");
        telemetry.addLine("short, the PWM range is not widened and every turret");
        telemetry.addLine("angle below will be wrong.");
    }

    private void drawDigital() {
        telemetry.addData("magneticLimitSwitch", robot.magneticLimitSwitch.getState());
        telemetry.addLine("");
        telemetry.addLine("Reading WITH the magnet = LIMIT_TRIGGERED_STATE.");
        telemetry.addLine("Record it on the next step.");
    }

    private int encMin = Integer.MAX_VALUE, encMax = Integer.MIN_VALUE;

    private void resetEnc() { encMin = Integer.MAX_VALUE; encMax = Integer.MIN_VALUE; }

    private void drawEncoder() {
        int raw = robot.intakeMot.getCurrentPosition();
        int delta = raw - encZero;
        if (raw < encMin) encMin = raw;
        if (raw > encMax) encMax = raw;
        telemetry.addLine("Through Bore reads via the intakeMot port (E3),");
        telemetry.addLine("so its encoder lead must be in ENCODER port E3.");
        telemetry.addLine("");
        telemetry.addData("raw ticks", raw);
        telemetry.addData("since zero", delta);
        telemetry.addData("implied turret deg", "%.1f",
                delta * 360.0 / TurretController.ENCODER_TICKS_PER_REV);
        telemetry.addLine("");
        int seen = (encMax >= encMin) ? (encMax - encMin) : 0;
        telemetry.addData("EVER MOVED", seen == 0
                ? "NO -- not once since this page opened"
                : String.format(Locale.US, "yes, %d ticks  (%.1f deg)",
                        seen, seen * 360.0 / TurretController.ENCODER_TICKS_PER_REV));
        telemetry.addLine("");
        telemetry.addLine("Raw 0 proves NOTHING: init resets this encoder, so a");
        telemetry.addLine("healthy stationary one also reads 0. Movement is the");
        telemetry.addLine("only test, and ONE TICK is enough.");
        telemetry.addLine("");
        telemetry.addLine("Turn the turret any amount -- by hand if it is free,");
        telemetry.addLine("or jog it on step 3 and come back. Still NO after real");
        telemetry.addLine("movement = the through-bore is not in ENCODER port E3.");
        telemetry.addLine("");
        telemetry.addLine("On the TURRET axis 1:1 -- one revolution is 8192.");
    }

    private void drawTurretStep() {
        telemetry.addData("turret servo pos", "%.4f", turretPos);
        telemetry.addData("turret deg (+CW)", "%.1f",
                TurretController.SERVO_SIGN * (turretPos - (turretZero == null ? TurretController.SERVO_AT_ZERO : turretZero))
                        * TurretController.TURRET_TRAVEL_DEG);
        telemetry.addData("limit switch raw", robot.magneticLimitSwitch.getState()
                + (robot.magneticLimitSwitch.getState() == TurretController.LIMIT_TRIGGERED_STATE
                        ? "   AT SWITCH" : ""));
        telemetry.addData("encoder ticks", robot.intakeMot.getCurrentPosition());

        if (step == Step.TURRET_ZERO) {
            telemetry.addLine("");
            if (homeMarkTicks == null) {
                telemetry.addLine("HOME_OFFSET_DEG, measured in two presses:");
                telemetry.addLine("  1. jog until 'limit switch raw' flips, press Y");
                telemetry.addLine("  2. jog to TRUE FORWARD, press A");
            } else {
                double deg = TurretController.ENCODER_SIGN
                        * (homeMarkTicks - robot.intakeMot.getCurrentPosition())
                        * 360.0 / TurretController.ENCODER_TICKS_PER_REV;
                telemetry.addData("switch is", "%+.1f deg from here", deg);
                telemetry.addLine("Jog until the turret points TRUE FORWARD,");
                telemetry.addLine("then press A to record that figure.");
            }
        }

        telemetry.addLine("");
        telemetry.addLine("dpad U/D = 0.45 deg   bumpers = 9 deg");
        telemetry.addLine("The turret does NOT back-drive. Jog it, never force it.");
        telemetry.addLine("");
        results();
    }

    private void drawHoodPollen() {
        double far = pollenHoodPos + HoodMap.POLLEN_SIGN * 25.0 * HoodMap.POLLEN_POS_PER_DEG;
        telemetry.addData("pollen hood pos", "%.4f", pollenHoodPos);
        telemetry.addData("if this is 55 deg, 80 deg is", "%.4f  %s",
                far, (far >= 0 && far <= 1) ? "OK" : "OUT OF RANGE");
        telemetry.addData("sweep needs", "%.4f  (sign %+d)",
                25.0 * HoodMap.POLLEN_POS_PER_DEG, HoodMap.POLLEN_SIGN);
        drawLimitGuard(1, "at 55 deg", pollenHoodPos);
        drawLimitGuard(1, "at 80 deg", far);
        drawMark(Step.HOOD_POLLEN);
        telemetry.addLine("");
        results();
    }

    private void drawHoodNectar() {
        double far = nectarHoodPos + HoodMap.NECTAR_SIGN * 25.0 * HoodMap.NECTAR_POS_PER_DEG;
        telemetry.addData("nectar hood pos", "%.4f", nectarHoodPos);
        telemetry.addData("if this is 55 deg, 80 deg is", "%.4f  %s",
                far, (far >= 0 && far <= 1) ? "OK" : "OUT OF RANGE");
        telemetry.addData("sweep needs", "%.4f  (sign %+d)",
                25.0 * HoodMap.NECTAR_POS_PER_DEG, HoodMap.NECTAR_SIGN);
        drawLimitGuard(2, "at 55 deg", nectarHoodPos);
        drawLimitGuard(2, "at 80 deg", far);
        drawMark(Step.HOOD_NECTAR);
        telemetry.addLine("");
        results();
    }

    private double markableValue(Step s) {
        switch (s) {
            case HOOD_POLLEN: return pollenHoodPos;
            case HOOD_NECTAR: return nectarHoodPos;
            default: {
                Knob[] k = knobs(s);
                return k.length == 0 ? Double.NaN : k[sel % k.length].get.get();
            }
        }
    }

    private double degPerUnit(Step s) {
        switch (s) {
            case HOOD_POLLEN: return 1.0 / HoodMap.POLLEN_POS_PER_DEG;
            case HOOD_NECTAR: return 1.0 / HoodMap.NECTAR_POS_PER_DEG;
            default:          return 0;
        }
    }

    private boolean markable(Step s) {
        return s == Step.HOOD_POLLEN || s == Step.HOOD_NECTAR || s == Step.SCOOP;
    }

    private void drawMark(Step s) {
        if (!markable(s)) return;
        double now = markableValue(s);
        telemetry.addLine("");
        if (servoMark == null) {
            telemetry.addLine("Y marks a reference here. Jog to the other stop");
            telemetry.addLine("and the gap is shown live, in units and degrees.");
            return;
        }
        double d = now - servoMark;
        double dpu = degPerUnit(s);
        if (dpu > 0) {
            telemetry.addData("gap from mark", "%+.4f   =  %+.1f deg", d, d * dpu);
        } else {
            telemetry.addData("gap from mark", "%+.4f   (no ratio known)", d);
        }
        telemetry.addData("mark was at", "%.4f", servoMark);
    }

    private String limitWarn(int idx, double v) {
        if (idx < 0 || idx >= servos.length) return "";
        Double lo = servoLo[idx], hi = servoHi[idx];
        if (lo == null || hi == null) return "";
        double a = Math.min(lo, hi), b = Math.max(lo, hi);
        if (v < a) return String.format(Locale.US, "  !! %.4f past the LOW stop %.4f", v, a);
        if (v > b) return String.format(Locale.US, "  !! %.4f past the HIGH stop %.4f", v, b);
        double margin = Math.min(v - a, b - v);
        if (margin < 0.010) return String.format(Locale.US, "  (only %.4f from a stop)", margin);
        return "";
    }

    private void drawLimitGuard(int idx, String label, double v) {
        if (servoLo[idx] == null || servoHi[idx] == null) {
            telemetry.addLine("  " + label + ": no limits recorded on step 3");
            return;
        }
        telemetry.addData(label, "%.4f  in [%.4f .. %.4f]%s", v,
                Math.min(servoLo[idx], servoHi[idx]),
                Math.max(servoLo[idx], servoHi[idx]),
                limitWarn(idx, v));
    }

    private void results() {
        telemetry.addLine("results so far:");
        telemetry.addLine("  LIMIT_TRIGGERED_STATE = " + show(limitAtHome));
        telemetry.addLine("  SERVO_SIGN            = " + show(turretSign));
        telemetry.addLine("  ENCODER_SIGN          = " + show(encoderSign));
        telemetry.addLine("  ticks/rev measured    = " + show(encoderTicksPerRev));
        telemetry.addLine("  SERVO_AT_ZERO         = " + show(turretZero));
        telemetry.addLine("  HOME_OFFSET_DEG       = " + show(homeOffsetDeg));
        telemetry.addLine("  POLLEN_POS_AT_55      = " + show(pollenAt55));
        telemetry.addLine("  NECTAR_POS_AT_55      = " + show(nectarAt55));
    }

    private void drawIntake() {
        telemetry.addData("Commands", "intake %.0f%% belt %.0f%% gate %s",
                robot.intakeMot.getPower() * 100, robot.conveyorMot.getPower() * 100,
                mech != null && mech.isPollenGateOpen() ? "OPEN" : "closed");
    }

    private void drawKnobs() {
        Knob[] k = knobs(step);
        int first = 0, end = k.length;
        if (step == Step.INDEX || step == Step.CELLSHOT) {
            if (mech != null && mech.waitingForColor()) telemetry.addLine("Waiting for color | release Y to cancel");
            first = Math.max(0, Math.min(sel - 2, k.length - 6));
            end = Math.min(first + 6, k.length);
            String hint = step == Step.INDEX
                    ? "Auto rows 4-6 | LB/RB coarse, LT/RT fine"
                    : "power 0-1 | pollenGateTimer = nectar hold";
            telemetry.addData("Row", "%d/%d  %s", sel + 1, k.length, hint);
        }
        for (int i = first; i < end; i++) {
            telemetry.addLine(String.format(Locale.US, "%s%-24s %s",
                    (i == sel % Math.max(1, k.length) ? "> " : "  "), k[i].name, k[i].value()));
        }
        telemetry.addLine("");
        live(step);
        drawMark(step);
    }

    private void live(Step s) {
        switch (s) {
            case BEDS:
                for (int i = 0; i < BED_NAMES.length; i++) {
                    telemetry.addLine((i == (bedPattern % 4) ? "> " : "  ") + BED_NAMES[i]);
                }
                telemetry.addLine("");
                telemetry.addData("pollen eng/dis", "%.3f / %.3f",
                        MechController.bedPollenPos(true), MechController.bedPollenPos(false));
                telemetry.addData("nectar eng/dis", "%.3f / %.3f",
                        MechController.bedNectarPos(true), MechController.bedNectarPos(false));
                telemetry.addData("travel each", "%.3f / %.3f",
                        Math.abs(MechController.bedPollenPos(true) - MechController.bedPollenPos(false)),
                        Math.abs(MechController.bedNectarPos(true) - MechController.bedNectarPos(false)));
                drawLimitGuard(4, "pollen engaged", MechController.bedPollenPos(true));
                drawLimitGuard(4, "pollen disengd", MechController.bedPollenPos(false));
                drawLimitGuard(5, "nectar engaged", MechController.bedNectarPos(true));
                drawLimitGuard(5, "nectar disengd", MechController.bedNectarPos(false));
                telemetry.addLine("Each bed has its OWN two positions now, so the");
                telemetry.addLine("travels need not match -- they are 0.190 and");
                telemetry.addLine("0.070 on this robot. What matters is that each");
                telemetry.addLine("bed REACHES both of its own positions.");
                break;
            case SCOOP: {
                drawLimitGuard(3, "FLOWER_REST ", MechController.FLOWER_REST);
                drawLimitGuard(3, "FLOWER_SCOOP", MechController.FLOWER_SCOOP);
                drawLimitGuard(3, "FLOWER_SHAKE_END", MechController.FLOWER_SHAKE_END);
                telemetry.addData("servo mode", scoopAtPickup ? "SCOOP" : "REST");
                telemetry.addData("shake", "%.3f <-> %.3f every %d ms",
                        MechController.FLOWER_SCOOP, MechController.FLOWER_SHAKE_END,
                        MechController.SCOOP_DITHER_MS);
                telemetry.addLine("Creep out, STOP when the scoop hits its stop.");
                telemetry.addLine("A buzzing servo at rest is held against a stop.");
                break;
            }
            case INDEX:
                telemetry.addData("Hood commands", "P %.4f | N %.4f",
                        robot.hoodPollen.getPosition(), robot.hoodNectar.getPosition());
                telemetry.addData("Load", "P%d N%d | belt %d ticks",
                        mech == null ? 0 : mech.countPollen, mech == null ? 0 : mech.countNectar,
                        robot.conveyorMot.getCurrentPosition());
                if (mech != null) telemetry.addData("Storage", mech.intakeStatus());
                drawIntake();
                telemetry.addLine(vision.intakeRaw());
                break;
            case FEED:
                telemetry.addData("conveyor", robot.conveyorMot.getCurrentPosition());
                telemetry.addData("isBusy", robot.conveyorMot.isBusy());
                telemetry.addLine("A runs the SELECTED row's distance.");
                telemetry.addLine("Right value = exactly one ball leaves.");
                telemetry.addLine("isBusy must clear inside ~1s, or every shot");
                telemetry.addLine("times out instead of completing.");
                break;
            case DIP: {
                double tps = dipMotor().getVelocity();
                double target = RobotHardware.rpmToTicksPerSec(dipRpm);
                double spread = (vMax >= vMin) ? (vMax - vMin) : 0;
                telemetry.addData(dipNectar ? "nectar" : "pollen",
                        "%.0f ticks/s  of  %.0f", tps, target);
                telemetry.addData("spread (2.5s)", "%.0f   [%.0f .. %.0f]", spread, vMin, vMax);
                telemetry.addData("amps", "%.2f A   base %.2f   ball peak +%.2f   noise peak +%.2f",
                        dipAmps, dipAmpBase, dipAmpBall, dipAmpNoise);
                if (dipAmpBall > 0 || dipAmpNoise > 0) {
                    telemetry.addData("-> DIP_CURRENT_RISE_A", "%.1f   (now %.1f)%s",
                            0.5 * (dipAmpBall + dipAmpNoise),
                            MechController.DIP_CURRENT_RISE_A,
                            dipAmpBall <= dipAmpNoise ? "   !! ball is not above noise" : "");
                }
                telemetry.addLine("");
                if (dipCapture) {
                    telemetry.addData("MEASURING", "low %.0f of %.0f   drop %.0f",
                            dipMinSeen, dipBaseline, dipBallDrop);
                } else if (dipRecoverWatch) {
                    telemetry.addData("RECOVERING", "%.0f of %.0f, need %.0f",
                            dipMotor().getVelocity(), dipBaseline,
                            dipBaseline * DIP_RECOVER_FRAC);
                } else if (dipMeasured != null) {
                    telemetry.addData("ball measured", "%.0f ticks/s  (%.1f%% of target)",
                            dipMeasured, 100.0 * dipMeasured / Math.max(1, target));
                    double nowDrop = dipNectar ? MechController.DIP_DROP_NECTAR
                                               : MechController.DIP_DROP_POLLEN;
                    telemetry.addData("DROP", "ball %.0f   noise %.0f   -> set DIP_DROP_%s %.0f   (now %.0f)",
                            dipBallDrop, dipNoiseDrop, dipNectar ? "NECTAR" : "POLLEN",
                            0.5 * (dipBallDrop + dipNoiseDrop), nowDrop);
                    if (dipBallDrop <= dipNoiseDrop) {
                        telemetry.addLine("!! ball drop is not above the noise drop");
                    }
                    if (dipRecoverMs != null) {
                        telemetry.addData("recovered in", "%d ms   vs SHOOTER_RECOVER_MS %d",
                                dipRecoverMs, MechController.SHOOTER_RECOVER_MS);
                        telemetry.addLine(dipRecoverMs > MechController.SHOOTER_RECOVER_MS
                                ? "  !! RECOVER_MS TOO SHORT -- later balls fly short"
                                : "  RECOVER_MS has enough margin");
                    }
                } else {
                    telemetry.addLine("Y runs intake + belt and measures the dip.");
                    telemetry.addLine("Spin with A first. B stops the chain.");
                }
                telemetry.addData("chain", dipChain
                        ? "intake + belt RUNNING -- B to stop"
                        : "stopped");
                if (dipChain && !dipCapture) {
                    telemetry.addLine("Y again for another reading, belt keeps running.");
                }
                break;
            }
            case TURRET:
                telemetry.addData("home switch", robot.magneticLimitSwitch.getState());
                telemetry.addData("turret encoder", robot.intakeMot.getCurrentPosition());
                telemetry.addData("commanded / measured", "%.1f / %.1f deg",
                        turret.getCommandedDeg(), turret.getMeasuredDeg());
                telemetry.addData("slip", "%.1f deg", turret.getSlipDeg());
                telemetry.addData("servo trim", "%+.4f%s", turret.getServoTrim(),
                        turret.isTrimSaturated() ? "   SATURATED" : "");
                telemetry.addLine("");
                telemetry.addLine("ENCODER_COUPLED stays 0 until the encoder");
                telemetry.addLine("actually turns with the turret.");
                telemetry.addLine("");
                telemetry.addLine("CLOSED_LOOP trims the command until the ENCODER");
                telemetry.addLine("agrees -- it corrects slip and deadband, which");
                telemetry.addLine("an open loop cannot even see. Needs both signs");
                telemetry.addLine("correct first: a wrong ENCODER_SIGN drives the");
                telemetry.addLine("wrong way and shows SATURATED.");
                telemetry.addLine("");
                telemetry.addLine("Watch slip go to 0 after a move. If it grows,");
                telemetry.addLine("flip ENCODER_SIGN on step 9.");
                break;
            case DEPLOY:
                telemetry.addLine("A runs the real sequence once.");
                telemetry.addLine("deployDone latches on a TIMER, so the arm");
                telemetry.addLine("clearing proves nothing -- listen for it.");
                break;
            case RANGE:
                telemetry.addLine("INTAKE <= DEPLOY < RETRACT, or bands overlap.");
                telemetry.addLine("Built around FLOWER_COLLECT_IN = 14.535 in,");
                telemetry.addLine("measured robot CENTRE to flower centre.");
                if (MechController.FLOWER_INTAKE_IN > MechController.FLOWER_DEPLOY_IN
                        || MechController.FLOWER_DEPLOY_IN >= MechController.FLOWER_RETRACT_IN) {
                    telemetry.addLine("!! ORDER IS WRONG -- scoop behaviour undefined");
                }
                break;
            case FLOWERSHOT:
                telemetry.addLine("Setpoints for SHOOTING_FLOWER_POLLEN/NECTAR.");
                telemetry.addLine("Fixed values, no range table -- you are");
                telemetry.addLine("standing at the flower you shoot into.");
                telemetry.addLine("Rim 21.5 in, opening 4.0 in facing straight up.");
                telemetry.addLine("Pollen 2.8 in leaves 0.6 in of radial room,");
                telemetry.addLine("nectar 3.6 in leaves 0.2 in -- expect to place");
                telemetry.addLine("nectar rather than shoot it.");
                break;
            case FIRE:
                telemetry.addLine("FIRE_ONLY_WHEN_STEADY holds fire until the");
                telemetry.addLine("robot settles. Leave it 1 for the first");
                telemetry.addLine("session; raise the thresholds only once shots");
                telemetry.addLine("land reliably from a stop.");
                break;
            default: break;
        }
    }

    private void drawShooter() {
        double pTps = robot.pollenShootingMot.getVelocity();
        double nTps = robot.nectarShootingMot.getVelocity();
        String[] lbl = { "target rpm", "P", "I", "D", "F" };
        double[] val = { targetRpm, kP, kI, kD, kF };
        for (int i = 0; i < lbl.length; i++) {
            telemetry.addLine(String.format(Locale.US, "%s%-10s %.2f",
                    (i == sel % 5 ? "> " : "  "), lbl[i], val[i]));
        }
        telemetry.addLine("");
        telemetry.addData("pollen", "%.0f ticks/s = %.0f rpm", pTps,
                RobotHardware.ticksPerSecToRpm(pTps));
        telemetry.addData("nectar", "%.0f ticks/s = %.0f rpm", nTps,
                RobotHardware.ticksPerSecToRpm(nTps));
        telemetry.addData("commanded", "%.0f ticks/s",
                RobotHardware.rpmToTicksPerSec(targetRpm));
        telemetry.addLine("");
        telemetry.addData("spread (2s)", "%.0f ticks/s   [%.0f .. %.0f]  %s",
                (vMax - vMin), vMin, vMax,
                (vMax - vMin) < 30 ? "steady" : (vMax - vMin) > 100 ? "HUNTING" : "");
        if (openLoop) {
            telemetry.addLine("");
            telemetry.addData("free-run max", "%.0f ticks/s  (~2800 = 28 cpr)", observedMaxTps);
            if (observedMaxTps > 100) {
                telemetry.addData("suggested", "F %.2f   P %.2f   I 0.1xP   D 0",
                        32767.0 / observedMaxTps, 0.1 * 32767.0 / observedMaxTps);
            }
            telemetry.addLine("Note the BATTERY VOLTAGE: free speed scales with");
            telemetry.addLine("it, and an F from a flat pack over-drives a good one.");
        }
    }

    private long lastColorLog;
    private void drawColor() {
        RevColorSensorV3[] s = { robot.sensorIntakeL, robot.sensorIntakeR,
                                 robot.sensorPollenL, robot.sensorPollenR,
                                 robot.sensorNectarL, robot.sensorNectarR };
        String[] n = { "intakeL", "intakeR", "pollenL", "pollenR", "nectarL", "nectarR" };
        int i = sel % s.length;

        telemetry.addLine("Y = arm once, then walk a ball to all THREE");
        telemetry.addLine("locations in turn. Captures all six. X = reset.");
        telemetry.addLine("");
        telemetry.addLine("> " + n[i] + (colArmed ? "   [CAPTURING]" : ""));

        double dist = s[i].getDistance(DistanceUnit.MM);
        int r = s[i].red(), g = s[i].green(), bl = s[i].blue();
        int max = Math.max(r, Math.max(g, bl));
        float[] hsv = new float[3];
        if (max > 0) {
            android.graphics.Color.RGBToHSV(r * 255 / max, g * 255 / max, bl * 255 / max, hsv);
        }

        int level = r + g + bl;
        if (colArmed) {
            for (int k = 0; k < s.length; k++) captureColor(s[k], k);
        }

        // Rows 0,1 are the intake pair on the ramp; 2..5 are the bed sensors.
        double gate = i == 0 ? VisionController.DISTANCE_INTAKE_MM
                            : i == 1 ? IntakeController.RIGHT_TRIGGER_MM
                            : VisionController.DISTANCE_BED_MM;
        boolean present = Double.isFinite(dist) && dist >= 0 && dist < gate;
        long now = System.nanoTime() / 1000000L;
        if (i < 2 && now - lastColorLog >= 250) {
            lastColorLog = now;
            android.util.Log.i("RoboRoar", "COLOR " + n[i] + " rawMm=" + dist
                    + " threshold=" + gate + " rgb=" + r + "/" + g + "/" + bl);
        }
        int verdict = present ? VisionController.classify(hsv[0], hsv[1], hsv[2]) : 0;

        telemetry.addData("distance", "%.1f mm   %s   (gate %.0f)",
                dist, present ? "BALL" : "empty", gate);
        telemetry.addData("level", "%d", level);
        telemetry.addData("hsv", "%.0f / %.2f / %.2f  -> %s",
                hsv[0], hsv[1], hsv[2], VisionController.colorName(verdict));
        telemetry.addData("rgb + alpha", "%d / %d / %d   a %d", r, g, bl, s[i].alpha());
        telemetry.addLine("");

        if (colLvlBall[i] > 0) {
            double swing = (colDistMax[i] <= -Double.MAX_VALUE ? 0 : colDistMax[i])
                         - (colDistMin[i] >= Double.MAX_VALUE ? 0 : colDistMin[i]);
            telemetry.addData("dist seen", "%.1f .. %.1f   swing %.1f mm",
                    colDistMin[i] >= Double.MAX_VALUE ? 0 : colDistMin[i],
                    colDistMax[i] <= -Double.MAX_VALUE ? 0 : colDistMax[i], swing);
            telemetry.addData("ball", "level %d   H %.0f  S %.2f  V %.2f",
                    colLvlBall[i], colHue[i], colSat[i], colVal[i]);
            telemetry.addData("empty", "level %d", colLvlEmpty[i]);
            if (swing < 5) {
                telemetry.addLine("distance never moved -- check this sensor's");
                telemetry.addLine("cable and its config port before anything else.");
            }
        } else {
            telemetry.addLine("nothing captured yet -- press Y");
        }

        telemetry.addLine("");
        for (int k = 0; k < s.length; k++) {
            if (colLvlBall[k] <= 0) continue;
            double swing = (colDistMax[k] <= -Double.MAX_VALUE ? 0 : colDistMax[k])
                         - (colDistMin[k] >= Double.MAX_VALUE ? 0 : colDistMin[k]);
            telemetry.addLine(String.format(Locale.US, "%-8s swing %5.1fmm  lvl %5d%s",
                    n[k], swing, colLvlBall[k],
                    swing < 5 ? "  NOT WIRED?" : ""));
        }
    }

    private void ensureCamera() {
        if (vision.getBallDetector() != null || camTried) return;
        camTried = true;
        try {
            vision.initAprilTag();
            camError = null;
            note = "camera starting -- a few seconds before frames arrive";
        } catch (Exception e) {
            camError = e.getClass().getSimpleName()
                    + (e.getMessage() == null ? "" : ": " + e.getMessage());
            note = "camera FAILED -- Y to retry";
        }
    }

    private void captureColor(RevColorSensorV3 sensor, int k) {
        double d = sensor.getDistance(DistanceUnit.MM);
        if (!Double.isNaN(d) && !Double.isInfinite(d)) {
            if (d < colDistMin[k]) colDistMin[k] = d;
            if (d > colDistMax[k]) colDistMax[k] = d;
        }
        int r = sensor.red(), g = sensor.green(), b = sensor.blue();
        int level = r + g + b;
        int max = Math.max(r, Math.max(g, b));
        float[] hsv = new float[3];
        if (max > 0) {
            android.graphics.Color.RGBToHSV(r * 255 / max, g * 255 / max, b * 255 / max, hsv);
        }
        if (level > colLvlBall[k]) {
            colLvlBall[k] = level;
            colHue[k] = hsv[0]; colSat[k] = hsv[1]; colVal[k] = hsv[2];
        }
        if (level < colLvlEmpty[k]) {
            colLvlEmpty[k] = level;
            colHueEmpty[k] = hsv[0];
        }
    }

    private void resetColor(int i) {
        colLvlBall[i] = 0;
        colLvlEmpty[i] = Integer.MAX_VALUE;
        colHue[i] = 0; colSat[i] = 0; colVal[i] = 0;
        colHueEmpty[i] = 0;
        colDistMin[i] = Double.MAX_VALUE;
        colDistMax[i] = -Double.MAX_VALUE;
    }

    private void drawBalls() {
        BallDetector bd = vision.getBallDetector();
        if (bd == null) {
            if (camError != null) {
                telemetry.addLine("CAMERA FAILED TO START");
                telemetry.addLine(camError);
                telemetry.addLine("");
                telemetry.addLine("Check Webcam 1 is on USB 2 and named");
                telemetry.addLine("\"Webcam 1\" in the config.  Y = retry");
            } else {
                telemetry.addLine("starting camera...  Y = retry");
            }
            return;
        }

        BallDetector.BallType[] types = BallDetector.BallType.values();
        BallDetector.BallType t = types[ballTypeIdx % types.length];
        double[] g = BallDetector.getGate(t);
        double[] c = bd.getCentreHsv();
        double[] raw = bd.getCentreRaw();

        telemetry.addData("centre HSV", "H %.0f  S %.0f  V %.0f", c[0], c[1], c[2]);
        telemetry.addData("centre raw", "%.0f/%.0f/%.0f  as %s%s",
                raw[0], raw[1], raw[2],
                BallDetector.FRAME_IS_BGR ? "BGR" : "RGB",
                (raw[0] + raw[1] + raw[2] > 30 && raw[2] > raw[0] + 40)
                        ? "   !! looks SWAPPED, X to flip" : "");
        int ti = ballTypeIdx % 3;
        if (ballArmed && c[2] > 40) {
            for (int ch = 0; ch < 3; ch++) {
                if (c[ch] < ballLo[ti][ch]) ballLo[ti][ch] = c[ch];
                if (c[ch] > ballHi[ti][ch]) ballHi[ti][ch] = c[ch];
            }
            ballSamples[ti]++;
        }

        telemetry.addLine("");
        String[] lbl = { "colour", "H low", "H high", "S min", "V min" };
        double[] val = { ballTypeIdx, g[0], g[1], g[2], g[3] };
        for (int i = 0; i < lbl.length; i++) {
            String v = (i == 0) ? t.toString() : String.format(Locale.US, "%.0f", val[i]);
            telemetry.addLine((i == sel % 5 ? "> " : "  ") + String.format("%-7s %s", lbl[i], v));
        }
        telemetry.addLine("");

        if (ballSamples[ti] > 0) {
            telemetry.addData("measured", "H %.0f-%.0f  S %.0f-%.0f  V %.0f-%.0f  (%d)",
                    ballLo[ti][0], ballHi[ti][0], ballLo[ti][1], ballHi[ti][1],
                    ballLo[ti][2], ballHi[ti][2], ballSamples[ti]);
            telemetry.addData("suggest", "H %.0f-%.0f  S>%.0f  V>%.0f",
                    Math.max(0, ballLo[ti][0] - 8), Math.min(179, ballHi[ti][0] + 8),
                    Math.max(0, ballLo[ti][1] * 0.6), Math.max(0, ballLo[ti][2] * 0.6));
            if (ballHi[ti][0] - ballLo[ti][0] > 40) {
                telemetry.addLine(t == BallDetector.BallType.NECTAR_RED
                        ? "wraps 0/179 -- set RED1 and RED2 by hand"
                        : "hue spread >40 -- background is in the patch");
            }
        } else if (ballArmed) {
            telemetry.addLine("armed -- hold the ball over the centre");
        } else {
            telemetry.addLine("Y = capture range   B = clear this colour");
        }
        telemetry.addLine("");
        List<BallDetector.Detection> ds = bd.getDetections();
        int p = 0, r = 0, b = 0;
        for (BallDetector.Detection d : ds) {
            if (d.type == BallDetector.BallType.POLLEN) p++;
            else if (d.type == BallDetector.BallType.NECTAR_RED) r++; else b++;
        }
        telemetry.addData("seen", "pollen %d   red %d   blue %d%s", p, r, b,
                BallDetector.SIZE_CHECK ? "" : "   [size chk OFF]");
        telemetry.addLine("died (found: area circ horiz size -> kept)");
        for (BallDetector.BallType bt : BallDetector.BallType.values()) {
            telemetry.addLine("  " + bt + " " + bd.rejectsFor(bt).line());
        }
        if (ds.isEmpty() && BallDetector.SIZE_CHECK) {
            telemetry.addLine("nothing seen -- if the ball is in your HAND");
            telemetry.addLine("press A, the size check assumes it is on the floor");
        }
        if (!ds.isEmpty()) {
            BallDetector.Detection nd = ds.get(0);
            telemetry.addData("nearest", "%s  %.1f in  %+.1f deg  %.0f px",
                    nd.type, nd.rangeIn, nd.bearingDeg, nd.areaPx);
            double exp = bd.expectedAreaPx(nd.type, nd.rangeIn, nd.bearingDeg);
            telemetry.addData("size", "expect %.0f px   ratio %.2f  (keep %.2f-%.2f)",
                    exp, exp > 0 ? nd.areaPx / exp : 0,
                    BallDetector.SIZE_TOL_LO, BallDetector.SIZE_TOL_HI);
        } else {
            telemetry.addLine("nearest  none");
        }
        telemetry.addData("fov", "H %.1f  V %.1f deg", bd.hfovDeg(), bd.vfovDeg());
    }

    private void drawLimelight() {
        LLResult res = robot.limeLight.getLatestResult();
        telemetry.addData("index to force", sel % 10);
        telemetry.addData("dash stream", "%s   showing %s   (X on/off, Y swap)",
                VisionController.DASHBOARD_STREAM ? "ON" : "off",
                VisionController.DASHBOARD_CAM == 1 ? "LIMELIGHT" : "C270");
        telemetry.addLine("");
        telemetry.addData("connected", vision.isLimelightConnected());
        telemetry.addData("last update", "%.2f s ago", vision.limelightAgeSec());
        telemetry.addData("commanded pipeline", vision.getCurrentPipeline());
        if (res == null) {
            telemetry.addLine("NO RESULT -- the Limelight is not responding.");
            telemetry.addLine("  config name exactly 'limeLight', and its USB 3");
            telemetry.addLine("  lead seated. C270 shares the bus on USB 2, so");
            telemetry.addLine("  a hub or power problem takes out both.");
            return;
        }
        telemetry.addData("running pipeline", res.getPipelineIndex());
        telemetry.addData("valid / tx / ty", "%s  %.1f / %.1f   (not used)",
                res.isValid(), res.getTx(), res.getTy());
        List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            telemetry.addLine("RESULT but NO FIDUCIALS -- check the pipeline is");
            telemetry.addLine("APRILTAG 36h11 and the ID filter is open.");
        } else {
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult f : tags) ids.append(f.getFiducialId()).append(" ");
            telemetry.addData("tag ids", ids.toString());
        }
        telemetry.addLine("");
        telemetry.addData("filtered target", "%s   (%d ours in view)",
                vision.getRaisedTarget(), vision.getVisibleTagCount());
        telemetry.addLine("RED 30-33 scoring / 34-37 audience");
        telemetry.addLine("BLUE 42-45 scoring / 38-41 audience");
    }

    private void drawPinpoint() {
        robot.pinpoint.update();

        telemetry.addLine("Spin each pod by hand: raw counts must move.");
        telemetry.addLine("");
        telemetry.addData("device status", robot.pinpoint.getDeviceStatus());
        telemetry.addData("raw pod X / Y", "%d / %d",
                robot.pinpoint.getEncoderX(), robot.pinpoint.getEncoderY());
        telemetry.addData("heading  pp / imu", "%.1f / %.1f deg",
                robot.pinpoint.getHeading(AngleUnit.DEGREES),
                robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.addLine("");
        robot.addPinpointTelemetry(telemetry);
        telemetry.addLine("");
        telemetry.addLine("Offsets, resolution and directions go in");
        telemetry.addLine("pedro/Constants.java -- not dumped here.");
    }

    private void drawDump() {
        telemetry.addLine("NOTHING IS SAVED. Paste these into source.");
        telemetry.addLine("'back' also writes them to the log.");
        telemetry.addLine("");
        for (String s : dumpLines()) telemetry.addLine(s);
    }

    // ---- helpers -----------------------------------------------------------

    private static final String[] BED_NAMES = {
            "BOTH DISENGAGED", "BOTH ENGAGED", "POLLEN engaged", "NECTAR engaged" };

    private void driveBeds() {
        boolean p, nn;
        switch (bedPattern % 4) {
            case 1:  p = true;  nn = true;  break;
            case 2:  p = true;  nn = false; break;
            case 3:  p = false; nn = true;  break;
            default: p = false; nn = false; break;
        }
        robot.conveyorPollen.setPosition(MechController.bedPollenPos(p));
        robot.conveyorNectar.setPosition(MechController.bedNectarPos(nn));
    }

    private void driveScoop() {
        robot.flowerIntake.setPosition(scoopAtPickup
                ? MechController.scoopDitherPos() : MechController.FLOWER_REST);
    }

    // Held down, the scoop must be re-written every loop or the dither
    // is a single step the servo never gets told to repeat.
    private void serviceScoopStep() {
        if (step == Step.SCOOP && scoopAtPickup) driveScoop();
    }

    private void startFeed() {
        switch (sel) {
            case 0: runBelt(MechController.TICKS_INDEX_POLLEN, false); break;
            case 1: runBelt(MechController.TICKS_INDEX_NECTAR, true); break;
            case 2: runBelt(MechController.TICKS_INDEX_BOTH, false); break;
            default: note = "select a tick distance"; break;
        }
    }

    private void startIndex() {
        if (sel > 1) { note = "A runs manual rows 1-2 only. Hold Y for automatic indexing."; return; }
        csMechExit();
        if (sel == 0) runBelt(MechController.TICKS_PER_POLLEN_STORAGE, false);
        else runBelt(MechController.TICKS_PER_NECTAR_STORAGE, true);
    }

    private void runBelt(int ticks, boolean nectar) {
        double power = nectar ? MechController.NECTAR_CONVEYOR_POWER : MechController.CONVEYOR_POWER;
        if (power <= 0) { note = "belt power is zero"; return; }
        if (ticks <= 0) { note = "that distance is 0 -- nothing to run"; return; }
        feedTargetTicks = ticks;
        feedStartPos = robot.conveyorMot.getCurrentPosition();
        robot.conveyorMot.setTargetPosition(feedStartPos + feedTargetTicks);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.conveyorMot.setPower(power);
        feedStartMs = System.currentTimeMillis();
        feedRunning = true;
        note = "running " + feedTargetTicks + " ticks";
    }

    private void stopFeed() {
        robot.conveyorMot.setPower(0);
        robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        feedRunning = false;
    }

    private DcMotorEx dipMotor() {
        return dipNectar ? robot.nectarShootingMot : robot.pollenShootingMot;
    }

    private void conveyorPollenBed(boolean engaged) {
        robot.conveyorPollen.setPosition(MechController.bedPollenPos(engaged));
    }

    private void conveyorNectarBed(boolean engaged) {
        robot.conveyorNectar.setPosition(MechController.bedNectarPos(engaged));
    }

    private void stopDip() {
        dipMotor().setVelocity(0);
        dipMotor().setPower(0);
        dipSpinning = false;
        dipCapture = false;
        if (dipChain) {
            dipChain = false;
            robot.intakeMot.setPower(0);
            robot.conveyorMot.setPower(0);
            robot.conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void stopShooters() {
        robot.pollenShootingMot.setPower(0);
        robot.nectarShootingMot.setPower(0);
        robot.pollenShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.pollenShootingMot.setVelocity(0);
        robot.nectarShootingMot.setVelocity(0);
        openLoop = false;
    }

    private void stopEverything() {
        csLive = false;
        csMechExit();
        if (fsLive) fsStop();
        robot.intakeMot.setPower(0);
        deployRunning = false;
        stopDirectionMotors();
        stopFeed();
        stopDip();
        stopShooters();
    }

    private void applyPidf() {
        robot.pollenShootingMot.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        robot.nectarShootingMot.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        note = String.format(Locale.US, "PIDF %.2f / %.2f / %.2f / %.2f", kP, kI, kD, kF);
    }

    // Gate shut for pollen, open for nectar, so the dip test runs the same
    // tunnel geometry the match does.
    private void serviceDipGate() {
        if (step != Step.DIP) return;
        robot.gatePollen.setPosition(clamp01(dipNectar
                ? MechController.pollenRestPosition
                : MechController.pollenGatePosition));
    }

    private void resetSpread() {
        vMin = 1e9; vMax = -1e9; spreadResetMs = System.currentTimeMillis();
    }

    // NOT folded into resetSpread: that one re-runs every 2.5 s on its own,
    // and these peaks have to survive a whole hand-fed ball.
    private void resetAmps() {
        dipAmpBase = 0; dipAmpBall = 0; dipAmpNoise = 0;
    }

    // ---- dump --------------------------------------------------------------

    private String[] dumpLines() {
        ArrayList<String> out = new ArrayList<>();
        out.add("// --- MechController ---");
        for (Step p : new Step[] { Step.DEPLOY, Step.SCOOP, Step.BEDS, Step.INDEX,
                                   Step.FEED, Step.RANGE, Step.FLOWERSHOT,
                                   Step.FIRE, Step.DIP }) {
            for (Knob k : knobs(p)) {
                if (!k.owner.equals("MechController") && !k.owner.equals("IntakeController") && !k.owner.equals("VisionController")) continue;
                if (p == Step.FEED && k.name.endsWith("CONVEYOR_POWER")) continue;
                if (k.name.equals("FIRE_ONLY_WHEN_STEADY")) continue;   // printed below
                out.add(String.format(Locale.US, "%s = %s;", k.name, bare(k)));
            }
        }
        out.add("FIRE_ONLY_WHEN_STEADY = " + MechController.FIRE_ONLY_WHEN_STEADY + ";");
        out.add("// --- from CELLSHOT ---");
        out.add("ShooterRed.AIM_SIGN = " + ShooterRed.AIM_SIGN + ";");
        out.add(String.format(Locale.US, "ShooterRed.AIM_TRIM_DEG = %.1f;",
                ShooterRed.AIM_TRIM_DEG));
        out.add(String.format(Locale.US, "HOOD_TRIM_POLLEN = %.1f;  HOOD_TRIM_NECTAR = %.1f;",
                ShooterRed.HOOD_TRIM_POLLEN, ShooterRed.HOOD_TRIM_NECTAR));
        if (!csRows.isEmpty()) {
            out.add("// " + CS_HEADER);
            out.addAll(csRows);
        }
        out.add(String.format(Locale.US, "SHOOTER_EFF_POLLEN = %.3f;",
                RobotHardware.SHOOTER_EFF_POLLEN));
        out.add(String.format(Locale.US, "SHOOTER_EFF_NECTAR = %.3f;",
                RobotHardware.SHOOTER_EFF_NECTAR));
        out.add("// --- TurretController ---");
        for (Knob k : knobs(Step.TURRET)) {
            if (k.name.equals("ENCODER_COUPLED")) {
                out.add("ENCODER_COUPLED = " + TurretController.ENCODER_COUPLED + ";");
            } else if (k.name.equals("CLOSED_LOOP")) {
                out.add("CLOSED_LOOP = " + TurretController.CLOSED_LOOP + ";");
            } else {
                out.add(String.format(Locale.US, "%s = %s;", k.name, bare(k)));
            }
        }
        out.add(String.format(Locale.US, "TURRET_LIMIT_DEG = %.1f;  TURRET_TRAVEL_DEG = %.1f;",
                TurretController.TURRET_LIMIT_DEG, TurretController.TURRET_TRAVEL_DEG));
        out.add("SEARCH_SPAN_DEG = " + (int) TurretController.SEARCH_SPAN_DEG
                + ";  SEARCH_FIRST_DIR = " + TurretController.SEARCH_FIRST_DIR + ";");
        out.add("SERVO_AT_ZERO = " + show(turretZero) + ";");
        out.add("HOME_OFFSET_DEG = " + show(homeOffsetDeg) + ";");
        out.add("SERVO_SIGN = " + show(turretSign) + ";");
        out.add("ENCODER_SIGN = " + show(encoderSign) + ";");
        out.add("LIMIT_TRIGGERED_STATE = " + show(limitAtHome) + ";");
        out.add("ENCODER_TICKS_PER_REV = " + show(encoderTicksPerRev) + ";");
        out.add("// --- HoodMap ---");
        out.add("POLLEN_POS_AT_55 = " + show(pollenAt55) + ";");
        out.add("NECTAR_POS_AT_55 = " + show(nectarAt55) + ";");
        out.add("// --- RobotHardware (shooter PIDF, step 19) ---");
        out.add(String.format(Locale.US,
                "SHOOTER_KP = %.2f; SHOOTER_KI = %.2f; SHOOTER_KD = %.2f; SHOOTER_KF = %.2f;",
                kP, kI, kD, kF));
        out.add("// --- BallDetector HSV gates (step 26) ---");
        for (BallDetector.BallType t : BallDetector.BallType.values()) {
            double[] g = BallDetector.getGate(t);
            out.add(String.format(Locale.US, "// %s  H %.0f-%.0f  S>%.0f  V>%.0f",
                    t, g[0], g[1], g[2], g[3]));
        }
        out.add("FRAME_IS_BGR = " + BallDetector.FRAME_IS_BGR + ";");
        out.add("// --- not dumped: motor directions (edit RobotHardware),");
        out.add("//     Pinpoint offsets (pedro/Constants), ShooterRed/Blue");
        out.add("//     efficiency (ShooterCalibration).");
        return out.toArray(new String[0]);
    }

    private String bare(Knob k) {
        double v = k.get.get();
        boolean isInt = k.fmt.startsWith("%.0f");
        return isInt ? String.valueOf((long) v) : String.format(Locale.US, "%.4f", v);
    }

    private void dumpToLog() {
        for (String s : dumpLines()) android.util.Log.i("RobotSetup", s);
    }

    private static String show(Object o) {
        if (o == null) return "<not set>";
        if (o instanceof Double) return String.format(Locale.US, "%.4f", (Double) o);
        if (o instanceof Integer) return String.format(Locale.US, "%+d", (Integer) o);
        return o.toString();
    }

    private static double clamp01(double v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }
    private static double clampR(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }
    private static Step next(Step s) { Step[] v = Step.values(); return v[(s.ordinal()+1)%v.length]; }
    private static Step prev(Step s) { Step[] v = Step.values(); return v[(s.ordinal()+v.length-1)%v.length]; }
}
