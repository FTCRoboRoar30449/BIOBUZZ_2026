package org.firstinspires.ftc.teamcode.field;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.HoodMap;
import org.firstinspires.ftc.teamcode.robot.MechController;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.TurretController;
import org.firstinspires.ftc.teamcode.robot.VisionController;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "BioBuzz Shooter Calibration", group = "calibration")
public class ShooterCalibration extends LinearOpMode {

    // ---- CONFIG: set these to match your robot ---------------------------
    public static String POLLEN_MOTOR = "pollenShootingMot";
    public static String NECTAR_MOTOR = "nectarShootingMot";
    public static String POLLEN_HOOD  = "hoodPollen";
    public static String NECTAR_HOOD  = "hoodNectar";
    public static String CONVEYOR_MOTOR = "conveyorMot";
    public static String TURRET_SERVO   = "turretRot";
    public static String POLLEN_BED     = "conveyorPollen";
    public static String NECTAR_BED     = "conveyorNectar";
    public static String INTAKE_MOTOR   = "intakeMot";
    public static String GATE_SERVO     = "gatePollen";
    public static String INTAKE_SENSOR_L = "sensorIntakeL";
    public static String INTAKE_SENSOR_R = "sensorIntakeR";

    // A full tunnel, so the volley sags the wheel the way a match does.
    public static int MAG_POLLEN = 4;
    public static int MAG_NECTAR = 3;
    public static long MAG_FEED_MAX_MS = 9000;

    public static long FEED_SETTLE_MS = 150;
    // A is hold-to-run: counted strokes do not clear the tunnel. Releasing A
    public static long FEED_MAX_MS = 3000;

    public static boolean MEASURE_FROM_BUMPER = true;
    public static double BUMPER_FWD_IN = RobotHardware.BUMPER_FWD_IN;

    private static double exitFwdOfCentreIn(boolean nectar, double hoodDeg) {
        return ShooterRed.AXIS_FWD - ShooterRed.setbackIn(
                nectar ? ShooterRed.Ball.NECTAR : ShooterRed.Ball.POLLEN, hoodDeg);
    }

    private static double bumperToExitIn(boolean nectar, double hoodDeg) {
        return BUMPER_FWD_IN - exitFwdOfCentreIn(nectar, hoodDeg);
    }

    private static double toFlightIn(double measured, boolean nectar, double hoodDeg) {
        return MEASURE_FROM_BUMPER ? measured + bumperToExitIn(nectar, hoodDeg) : measured;
    }

    public static double TICKS_PER_REV   = RobotHardware.SHOOTER_TICKS_PER_REV;
    public static double VELOCITY_PIDF_P = RobotHardware.SHOOTER_KP;
    public static double VELOCITY_PIDF_I = RobotHardware.SHOOTER_KI;
    public static double VELOCITY_PIDF_D = RobotHardware.SHOOTER_KD;
    public static double VELOCITY_PIDF_F = RobotHardware.SHOOTER_KF;

    // ---- physical constants (must match the shooter classes) -------------
    public static final double WHEEL_DIA_M = RobotHardware.SHOOTER_WHEEL_DIA_M;
    public static final double AIR_DENSITY = 1.225;
    public static final double G           = 9.81;
    public static final double DT          = 0.0015;
    public static final double IN_PER_M    = 39.3700787;

    private static double ballDiaM(boolean nectar)  { return (nectar ? 3.6 : 2.8) / IN_PER_M; }
    private static double ballMassKg(boolean nectar){ return nectar ? 0.042 : 0.026; }

    private static double exitHeightIn(boolean nectar, double hoodDeg) {
        double a55 = nectar ? 16.89 : 16.26;
        double a80 = nectar ? 15.62 : 15.15;
        return a55 + (hoodDeg - 55.0) * (a80 - a55) / 25.0;
    }

    // ---- a recorded shot --------------------------------------------------
    private static class Sample {
        final boolean nectar;
        final double hoodDeg, rpm, measuredIn;
        Sample(boolean n, double h, double r, double m) {
            nectar = n; hoodDeg = h; rpm = r; measuredIn = m;
        }
    }

    private final List<Sample> samples = new ArrayList<Sample>();

    // ---- UI state ---------------------------------------------------------
    private int field = 0;
    private boolean nectar = false;
    private double hoodDeg = 70.0;
    private double targetRpm = 3813.0;
    private double measuredIn = 0.0;
    private double cd = 0.55;
    private boolean spinning = false;
    private boolean feeding = false;
    private long feedStartMs = 0;
    private String fitResult = "(not run)";

    private DcMotorEx pollenMotor, nectarMotor;
    private Servo pollenHood, nectarHood;
    private DcMotorEx conveyorMotor;
    private Servo pollenBed, nectarBed;
    private Servo turretServo;
    private DcMotorEx intakeMotor;
    private Servo gateServo;

    // Single: one hand-fed ball, the old behaviour. Magazine: load a full
    // tunnel then empty it in one volley, which is what a match does and
    // what the wheel sags under.
    private boolean magazine = false;
    private boolean intaking = false;
    private boolean armed = false;
    private long armedMs = 0;

    public static long SPINUP_MAX_MS = 4000;

    private boolean atSpeed() {
        double now = actualRpm();
        return targetRpm > 0 && Double.isFinite(now)
                && now >= targetRpm * MechController.SHOOTER_READY_TOLERANCE;
    }

    private RevColorSensorV3 senseL, senseR;
    private int loaded = 0, lastColour = 0;
    private int seenRun = 0, seenColour = 0;
    private long clearSinceMs = 0;
    private boolean countArmed = true;

    private int magLimit() { return nectar ? MAG_NECTAR : MAG_POLLEN; }

    private static String colourName(int c) {
        switch (c) {
            case 1:  return "POLLEN";
            case 2:  return "NECTAR_RED";
            case 3:  return "NECTAR_BLUE";
            default: return "nothing";
        }
    }

    private void resetCount() {
        loaded = 0; seenRun = 0; seenColour = 0;
        clearSinceMs = 0; countArmed = true;
    }

    private boolean wanted(int c) {
        return nectar ? (c == 2 || c == 3) : c == 1;
    }

    // Same two-sided debounce the match uses: one frame to count, a clear
    // run in milliseconds to re-arm, so loop rate does not change the count.
    private void serviceCount() {
        int l = VisionController.colourOf(senseL);
        int r = VisionController.colourOf(senseR);
        int c = l != 0 ? l : r;
        lastColour = c;

        long now = System.currentTimeMillis();
        if (c == 0) {
            seenRun = 0; seenColour = 0;
            if (clearSinceMs == 0) clearSinceMs = now;
            else if (now - clearSinceMs >= MechController.COUNT_CLEAR_MS) countArmed = true;
            return;
        }
        clearSinceMs = 0;
        if (c != seenColour) { seenColour = c; seenRun = 1; } else seenRun++;
        if (countArmed && seenRun >= MechController.COUNT_SEEN_FRAMES) {
            countArmed = false;
            if (wanted(c) && loaded < magLimit()) loaded++;
        }
    }

    @Override
    public void runOpMode() {
        pollenMotor = tryMotor(POLLEN_MOTOR);
        nectarMotor = tryMotor(NECTAR_MOTOR);
        pollenHood  = tryServo(POLLEN_HOOD);
        nectarHood  = tryServo(NECTAR_HOOD);
        turretServo = tryServo(TURRET_SERVO);
        if (turretServo != null) {
            turretServo.setPosition(TurretController.SERVO_AT_ZERO);
        }
        conveyorMotor = tryMotor(CONVEYOR_MOTOR);
        if (conveyorMotor != null) conveyorMotor.setDirection(RobotHardware.CONVEYOR_DIR);
        pollenBed   = tryServo(POLLEN_BED);
        nectarBed   = tryServo(NECTAR_BED);
        intakeMotor = tryMotor(INTAKE_MOTOR);
        senseL = trySensor(INTAKE_SENSOR_L);
        senseR = trySensor(INTAKE_SENSOR_R);
        gateServo   = tryServo(GATE_SERVO);
        if (intakeMotor != null) {
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("BioBuzz shooter calibration");
        telemetry.addLine(pollenMotor == null
                ? "ERROR: missing motor: " + POLLEN_MOTOR
                : "Pollen motor found: " + POLLEN_MOTOR);
        telemetry.addLine(nectarMotor == null
                ? "ERROR: missing motor: " + NECTAR_MOTOR
                : "Nectar motor found: " + NECTAR_MOTOR);
        telemetry.addLine(pollenHood == null
                ? "WARNING: missing servo: " + POLLEN_HOOD
                : "Pollen hood found: " + POLLEN_HOOD);
        telemetry.addLine(nectarHood == null
                ? "WARNING: missing servo: " + NECTAR_HOOD
                : "Nectar hood found: " + NECTAR_HOOD);
        telemetry.addLine(conveyorMotor == null || pollenBed == null || nectarBed == null
                ? "WARNING: no conveyor/beds -- A will not feed, hand-feed instead"
                : "Feed ready: " + CONVEYOR_MOTOR);

        configureShooterMotor(pollenMotor);
        configureShooterMotor(nectarMotor);
        telemetry.update();

        waitForStart();

        boolean pUp=false, pDown=false, pLeft=false, pRight=false;
        boolean pA=false, pB=false, pX=false, pY=false, pRB=false, pBack=false, pLB=false;
        boolean pStart=false;

        while (opModeIsActive()) {
            boolean up=gamepad1.dpad_up, down=gamepad1.dpad_down;
            boolean left=gamepad1.dpad_left, right=gamepad1.dpad_right;
            boolean a=gamepad1.a, b=gamepad1.b, x=gamepad1.x, y=gamepad1.y;
            boolean rb=gamepad1.right_bumper, back=gamepad1.back;
            boolean lb=gamepad1.left_bumper;

            if (up && !pUp)     field = (field + 4) % 5;
            if (down && !pDown) field = (field + 1) % 5;
            boolean coarse = gamepad1.left_trigger > 0.5 || gamepad1.right_trigger > 0.5;
            if (left && !pLeft)   adjust(-1, coarse);
            if (right && !pRight) adjust(+1, coarse);

            if (rb && !pRB) { spinning = !spinning; applyFlywheel(); }
            if (gamepad1.start && !pStart) {
                magazine = !magazine;
                fitResult = magazine
                        ? "MAGAZINE: LSB intake, hold A to empty the tunnel"
                        : "SINGLE: one hand-fed ball per A";
            }

            // Gate shut for pollen, open for nectar, for both intake and
            // shooting, so the tunnel matches the ball being measured.
            serviceGate();

            if (magazine) serviceCount();
            boolean full = loaded >= magLimit();
            boolean lsb = gamepad1.left_stick_button;
            runIntake(magazine && lsb && !full);

            // A arms the shot: spin up if needed, then feed the moment the
            // wheel arrives. No separate RB press, and never a feed into a
            // wheel that has not reached speed.
            if (a && !pA && !feeding) {
                armed = true;
                armedMs = System.currentTimeMillis();
                if (!spinning) { spinning = true; applyFlywheel(); }
            }
            if (!a) armed = false;
            if (armed && !feeding) {
                if (atSpeed()) {
                    armed = false;
                    beginFire();
                } else if (System.currentTimeMillis() - armedMs > SPINUP_MAX_MS) {
                    armed = false;
                    fitResult = "spin-up timed out -- wheel never reached "
                            + fmt(targetRpm) + " rpm";
                }
            }
            long feedCap = magazine ? MAG_FEED_MAX_MS : FEED_MAX_MS;
            if (feeding && (!a || System.currentTimeMillis() - feedStartMs > feedCap)) {
                endFire(a);
            }
            if (b && !pB && measuredIn > 0) {
                DcMotorEx selectedMotor = activeMotor();
                double measuredRpm = actualRpm();
                if (selectedMotor == null) {
                    fitResult = "Cannot record: selected shooter motor is missing";
                } else if (!Double.isFinite(measuredRpm) || measuredRpm < 0.0) {
                    fitResult = "Cannot record: encoder RPM is invalid";
                } else {
                    double flightIn = toFlightIn(measuredIn, nectar, hoodDeg);
                    samples.add(new Sample(nectar, hoodDeg, measuredRpm, flightIn));
                    fitResult = String.format(Locale.US,
                            "rec %.0f rpm   %.1f in from bumper -> %.1f flight",
                            measuredRpm, measuredIn, flightIn);
                }
            }
            if (x && !pX && !samples.isEmpty()) samples.remove(samples.size() - 1);
            if (y && !pY) fitResult = runFit();
            if (lb && !pLB) runCdDiagnostic();
            if (back && !pBack) dumpCsv();

            pUp=up; pDown=down; pLeft=left; pRight=right;
            pA=a; pB=b; pX=x; pY=y; pRB=rb; pBack=back; pLB=lb;
            pStart=gamepad1.start;

            applyHood();
            draw();
        }
        runIntake(false);
        stopFeed();
        stopFlywheel();
    }

    // ---- UI ---------------------------------------------------------------

    private void adjust(int dir, boolean coarse) {
        switch (field) {
            case 0:
                nectar = !nectar;
                targetRpm = nectar ? 3123.0 : 3813.0;
                hoodDeg   = nectar ? 75.0   : 70.0;
                resetCount();
                break;
            case 1: hoodDeg = clamp(hoodDeg + 5.0 * dir, 55.0, 80.0); break;
            case 2: targetRpm = clamp(targetRpm + (coarse ? 100.0 : 25.0) * dir, 0.0, 6000.0);
                if (spinning) applyFlywheel(); break;
            case 3: measuredIn = clamp(measuredIn + (coarse ? 10.0 : 1.0) * dir, 0.0, 400.0); break;
            case 4: cd = clamp(cd + 0.01 * dir, 0.30, 0.90); break;
        }
    }

    private void draw() {
        telemetry.addLine(sel(0) + "ball      : " + (nectar ? "NECTAR" : "POLLEN"));
        telemetry.addLine(sel(1) + "hood      : " + fmt(hoodDeg) + " deg"
                + "   exit " + fmt(exitHeightIn(nectar, hoodDeg)) + " in");
        double rpmNow = actualRpm();
        telemetry.addLine(sel(2) + "rpm target: " + fmt(targetRpm)
                + "   actual " + (Double.isFinite(rpmNow) ? fmt(rpmNow) : "NO ENCODER"));
        telemetry.addLine(sel(3) + "distance  : " + fmt(measuredIn) + " in"
                + (MEASURE_FROM_BUMPER
                   ? "  from BUMPER  (flight " + fmt(toFlightIn(measuredIn, nectar, hoodDeg)) + ")"
                   : "  from EXIT point"));
        telemetry.addLine(sel(4) + "Cd (pinned): " + String.format(Locale.US, "%.2f", cd));
        telemetry.addLine("");
        telemetry.addLine("flywheel " + (spinning ? (atSpeed() ? "AT SPEED" : "spinning up") : "stopped")
                + (armed ? "   ARMED, will fire at speed" : "")
                + (feeding ? "   BELT RUNNING" : "")
                + "   samples " + samples.size());
        telemetry.addLine("mode " + (magazine
                ? "MAGAZINE  " + loaded + "/" + magLimit()
                  + (loaded >= magLimit() ? "  FULL, A to fire"
                     : intaking ? "  INTAKE RUNNING" : "  LSB = intake")
                : "SINGLE") + "   (START swaps)");
        if (magazine) {
            telemetry.addLine("sensors " + (senseL == null && senseR == null
                    ? "MISSING -- count will not move"
                    : "see " + colourName(lastColour)));
        }
        telemetry.addLine("gate " + (gateServo == null ? "missing"
                : nectar ? "REST, nectar may pass" : "SHUT, pollen tunnel"));
        telemetry.addLine("fit: " + fitResult);
        telemetry.addLine("");
        telemetry.addLine(turretServo == null
                ? "TURRET NOT FOUND -- check it points straight before firing"
                : "turret parked at zero: the ball goes straight ahead");
        telemetry.addLine("dpad up/dn pick  L/R change  trigger = coarse");
        telemetry.addLine("A HOLD = spin up then fire at speed   RB = spin only");
        telemetry.addLine("B record  X undo  Y fit  LB Cd-sweep  back CSV");
        telemetry.addLine("START single/magazine   LSB HOLD to intake");
        telemetry.update();
    }

    private String sel(int i) { return (field == i) ? "> " : "  "; }
    private static String fmt(double v) { return String.format(Locale.US, "%.1f", v); }
    private static double clamp(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    // ---- hardware ---------------------------------------------------------

    private DcMotorEx tryMotor(String name) {
        try { return hardwareMap.get(DcMotorEx.class, name); } catch (Exception e) { return null; }
    }
    private RevColorSensorV3 trySensor(String name) {
        try { return hardwareMap.get(RevColorSensorV3.class, name); }
        catch (Exception e) { return null; }
    }

    private Servo tryServo(String name) {
        try { return hardwareMap.get(Servo.class, name); } catch (Exception e) { return null; }
    }

    private DcMotorEx activeMotor() { return nectar ? nectarMotor : pollenMotor; }
    private Servo activeHood()      { return nectar ? nectarHood  : pollenHood;  }

    private void configureShooterMotor(DcMotorEx motor) {
        if (motor == null) return;
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setVelocityPIDFCoefficients(
                VELOCITY_PIDF_P, VELOCITY_PIDF_I,
                VELOCITY_PIDF_D, VELOCITY_PIDF_F);
    }

    private double actualRpm() {
        DcMotorEx m = activeMotor();
        if (m == null || TICKS_PER_REV <= 0.0) return Double.NaN;
        return m.getVelocity() / TICKS_PER_REV * 60.0;
    }

    private void applyFlywheel() {
        DcMotorEx m = activeMotor();
        if (m == null) return;
        m.setVelocity(spinning ? targetRpm * TICKS_PER_REV / 60.0 : 0.0);
    }

    private void stopFlywheel() {
        spinning = false;
        if (pollenMotor != null) pollenMotor.setVelocity(0);
        if (nectarMotor != null) nectarMotor.setVelocity(0);
        stopFeed();
    }

    private void applyHood() {
        Servo s = activeHood();
        if (s == null) return;
        s.setPosition(nectar ? HoodMap.nectarPos(hoodDeg) : HoodMap.pollenPos(hoodDeg));
    }

    private void beginFire() {
        if (conveyorMotor == null || pollenBed == null || nectarBed == null) {
            fitResult = "no conveyor/beds in config -- hand-feed the ball";
            return;
        }
        if (!spinning) {
            fitResult = "wheel not spinning -- feeding a stopped wheel jams it";
            return;
        }

        pollenBed.setPosition(MechController.bedPollenPos(!nectar));
        nectarBed.setPosition(MechController.bedNectarPos(nectar));
        sleep(FEED_SETTLE_MS);

        conveyorMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        conveyorMotor.setPower(MechController.CONVEYOR_POWER);
        feeding = true;
        feedStartMs = System.currentTimeMillis();
        fitResult = "feeding " + (nectar ? "NECTAR" : "POLLEN") + " -- release A to stop";
    }

    private void endFire(boolean hitLimit) {
        long ran = System.currentTimeMillis() - feedStartMs;
        feeding = false;
        stopFeed();
        restBeds();
        fitResult = (hitLimit ? "FEED STOPPED at the limit -- jammed?"
                              : "fed " + (magazine ? loaded + " " : "")
                                + (nectar ? "NECTAR" : "POLLEN"))
                + String.format(Locale.US, " (%d ms)", ran);
        if (magazine) resetCount();
    }

    private void serviceGate() {
        if (gateServo == null) return;
        gateServo.setPosition(nectar
                ? MechController.pollenRestPosition
                : MechController.pollenGatePosition);
    }

    private void runIntake(boolean on) {
        if (intakeMotor == null || on == intaking) return;
        intaking = on;
        intakeMotor.setPower(on ? MechController.INTAKE_POWER : 0);
        if (on) {
            // Beds open so a ball can reach its tunnel while loading.
            if (pollenBed != null) pollenBed.setPosition(MechController.bedPollenPos(!nectar));
            if (nectarBed != null) nectarBed.setPosition(MechController.bedNectarPos(nectar));
        }
    }

    private void stopFeed() {
        if (conveyorMotor == null) return;
        conveyorMotor.setPower(0);
        conveyorMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void restBeds() {
        if (pollenBed != null) pollenBed.setPosition(MechController.bedPollenPos(true));
        if (nectarBed != null) nectarBed.setPosition(MechController.bedNectarPos(true));
    }

    // ---- ballistics -------------------------------------------------------

    public static double flightDistanceIn(double v0, double hoodDeg, double exitHIn,
                                          double diaM, double massKg, double cd) {
        double th = Math.toRadians(hoodDeg);
        double k  = 0.5 * AIR_DENSITY * cd * Math.PI * Math.pow(diaM / 2.0, 2) / massKg;
        double x = 0.0, z = exitHIn / IN_PER_M;
        double vx = v0 * Math.cos(th), vz = v0 * Math.sin(th);
        double px = 0.0, pz = z;
        for (int i = 0; i < 20000; i++) {
            double sp = Math.hypot(vx, vz);
            vx += -k * sp * vx * DT;
            vz += (-G - k * sp * vz) * DT;
            px = x; pz = z;
            x += vx * DT; z += vz * DT;
            if (z <= 0.0) {
                double f = (pz == z) ? 0.0 : pz / (pz - z);
                return (px + f * (x - px)) * IN_PER_M;
            }
        }
        return -1;
    }

    public static double exitSpeed(double rpm, double efficiency) {
        return Math.PI * WHEEL_DIA_M * rpm * efficiency / 60.0;
    }

    // ---- the fit ----------------------------------------------------------

    private double sse(double eff, double cd) {
        double err = 0.0;
        for (int i = 0; i < samples.size(); i++) {
            Sample s = samples.get(i);
            double v = exitSpeed(s.rpm, eff);
            double d = flightDistanceIn(v, s.hoodDeg,
                    exitHeightIn(s.nectar, s.hoodDeg),
                    ballDiaM(s.nectar), ballMassKg(s.nectar), cd);
            if (d < 0) return Double.MAX_VALUE;
            double r = d - s.measuredIn;
            err += r * r;
        }
        return err;
    }

    public double[] fitEfficiency(double cd) {
        double bE = 0.2, bErr = Double.MAX_VALUE;
        for (double e = 0.20; e <= 1.00 + 1e-9; e += 0.01) {
            double err = sse(e, cd);
            if (err < bErr) { bErr = err; bE = e; }
        }
        double lo = Math.max(0.10, bE - 0.015), hi = bE + 0.015;
        for (double e = lo; e <= hi + 1e-9; e += 0.0005) {
            double err = sse(e, cd);
            if (err < bErr) { bErr = err; bE = e; }
        }
        return new double[] { bE, bErr };
    }

    private String runFit() {
        if (samples.size() < 3) return "need at least 3 samples";
        double[] f = fitEfficiency(cd);
        double rms = Math.sqrt(f[1] / samples.size());
        return String.format(Locale.US, "eff %.3f at Cd %.2f   rms %.2f in  (n=%d)",
                f[0], cd, rms, samples.size());
    }

    private void runCdDiagnostic() {
        if (samples.size() < 3) { fitResult = "need at least 3 samples"; return; }
        telemetry.clearAll();
        telemetry.addLine("Cd sweep -- efficiency re-fitted at each Cd");
        telemetry.addLine("   Cd     eff     rms(in)");
        double best = Double.MAX_VALUE, worst = 0, bestCd = 0.55;
        StringBuilder sb = new StringBuilder();
        for (double c = 0.35; c <= 0.90 + 1e-9; c += 0.05) {
            double[] f = fitEfficiency(c);
            double rms = Math.sqrt(f[1] / samples.size());
            if (rms < best) { best = rms; bestCd = c; }
            if (rms > worst) worst = rms;
            sb.append(String.format(Locale.US, "  %.2f   %.3f   %.2f\n", c, f[0], rms));
            telemetry.addLine(String.format(Locale.US, "  %.2f   %.3f   %.2f", c, f[0], rms));
            telemetry.update();
            if (!opModeIsActive()) return;
        }
        double spread = worst - best;
        telemetry.addLine("");
        telemetry.addLine(String.format(Locale.US,
                "rms spread %.2f in -> Cd is %s", spread,
                spread < 1.0 ? "NOT identifiable; keep 0.55" : "weakly identifiable"));
        telemetry.update();
        fitResult = String.format(Locale.US, "Cd sweep: best %.2f, rms spread %.2f in",
                bestCd, spread);
        sleep(6000);
    }

    private void dumpCsv() {
        telemetry.clearAll();
        telemetry.addLine("ball,hoodDeg,rpm,measuredIn");
        for (int i = 0; i < samples.size(); i++) {
            Sample s = samples.get(i);
            telemetry.addLine(String.format(Locale.US, "%s,%.0f,%.0f,%.1f",
                    s.nectar ? "NECTAR" : "POLLEN", s.hoodDeg, s.rpm, s.measuredIn));
        }
        telemetry.update();
        sleep(4000);
    }
}
