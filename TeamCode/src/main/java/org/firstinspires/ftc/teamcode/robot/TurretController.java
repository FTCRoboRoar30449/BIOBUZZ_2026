package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class TurretController {

    // ---- mechanism, fixed ------------------------------------------------
    public static final double SERVO_TRAVEL_DEG  = 1800.0;
    public static final double SERVO_PER_TURRET  = 2.0;

    public static double TURRET_TRAVEL_DEG = 745.0;

    public static double TURRET_LIMIT_DEG = 105.0;

    public static double ENCODER_TICKS_PER_REV = 8192.0;

    // Midpoint of the backlash extremes 0.3907 / 0.3960 measured 6 Dec.
    public static double SERVO_AT_ZERO = 0.39335;

    // Viewed from above, increasing servo position turns CW. Raw E3 ticks rise CCW.
    public static int SERVO_SIGN = +1;

    public static int ENCODER_SIGN = -1;
    public static boolean LIMIT_TRIGGERED_STATE = false;

    // ---- tuning ----------------------------------------------------------
    public static int SEARCH_FIRST_DIR = +1;

    public static boolean AUTO_SEARCH_ON_INIT = false;
    public static double SEARCH_SPAN_DEG = 85.0;
    public static double SEARCH_STEP_DEG = 0.5;
    public static long SEARCH_STEP_MS = 40;
    public static long VERIFY_SETTLE_MS = 700;
    public static double SLIP_TOLERANCE_DEG = 6.0;

    public enum HomeState { NOT_HOMED, VERIFYING, NEEDS_SEARCH, SEARCHING, HOMED, FAILED }

    private final RobotHardware robot;
    private final Servo servo;
    private final DigitalChannel limit;

    private HomeState homeState = HomeState.NOT_HOMED;
    private double commandedDeg = 0.0;
    private int encoderZeroTicks = 0;
    private boolean encoderZeroed = false;
    private boolean verifyForCalibration;
    private boolean fixedStation;
    private boolean tunedHive;

    // Use the calibration scale and encoder gate only on tuned Red shots.
    void setTunedHive(boolean enabled, boolean nectar) {
        if (fixedStation) return;
        if (enabled != tunedHive) {
            tunedHive = enabled;
            clearVolleyAim();
            moveStartMs = System.currentTimeMillis();
            servoTrim = 0;
        }
        nectarTrial = enabled && nectar;
    }
    // Check-1797965019281, steps 5-8. Both 0.0200 servo moves measured
    // 16.79 degrees at E3. The old direction offsets split zero by 4.61 deg.
    private static final double STATION_DEG_PER_SERVO_UNIT = 840.0;
    private double stationTrimDeg;
    // Retain an already acquired fixed-volley aim over a few encoder ticks.
    // The reference never follows the shaft and is not a new encoder zero.
    // Five E3 ticks settle at 0.21973 deg. A sixth tick can pause the belt
    // during recoil but must settle back before feeding again.
    private static final double VOLLEY_DRIFT_DEG = .22;
    private static final double VOLLEY_RECOIL_DEG = .27;
    private double volleyReferenceDeg = Double.NaN;
    private int stationTrimCount;
    private double firstTrimError;
    private double driftSample;
    private long driftSince = -1;

    public void useFixedStationMap() {
        requireCalibrationFeedback();
        fixedStation = true;
    }

    /** Instance-only. Shot Route requires a real reading at the feed gate. */
    public void requireCalibrationFeedback() { verifyForCalibration = true; }
    // Turret angle the encoder was zeroed at: HOME_OFFSET_DEG when the
    // switch set it, 0 when the stored servo zero did.
    private double encoderZeroDeg = 0.0;

    // Zeroing from the servo zero instead of the magnetic switch: drive
    // to SERVO_AT_ZERO, wait for the encoder to go quiet, call that 0.
    public static long ZERO_SETTLE_MS = 400;
    public static int ZERO_SETTLE_TICKS = 3;
    private boolean zeroSettling = false;
    private long zeroQuietMs = 0;
    private int zeroLastTicks = 0;

    private long phaseStartMs = 0;
    private double searchOffsetDeg = 0.0;
    private int searchStep = 0;
    private long lastStepMs = 0;

    public TurretController(RobotHardware robot) {
        this.robot = robot;
        this.servo = robot.turretRot;
        this.limit = robot.magneticLimitSwitch;

        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    // ---- aiming ----------------------------------------------------------

    public static double HOME_OFFSET_DEG = 0.0;

    public static double servoPositionFor(double turretDeg) {
        double d = clampTurret(turretDeg);
        double pos = SERVO_AT_ZERO + SERVO_SIGN * d / TURRET_TRAVEL_DEG;
        return pos < 0 ? 0 : (pos > 1 ? 1 : pos);
    }

    public static double turretDegFor(double servoPos) {
        return SERVO_SIGN * (servoPos - SERVO_AT_ZERO) * TURRET_TRAVEL_DEG;
    }

    public static double clampTurret(double deg) {
        return deg < -TURRET_LIMIT_DEG ? -TURRET_LIMIT_DEG
             : (deg > TURRET_LIMIT_DEG ? TURRET_LIMIT_DEG : deg);
    }

    public static long SETTLE_BASE_MS = 120;
    public static double SERVO_MS_PER_TURRET_DEG = 3.40;
    private static final double DEFAULT_ARRIVAL_DEG = 2.0;
    public static double ARRIVED_TOLERANCE_DEG = DEFAULT_ARRIVAL_DEG;
    private boolean nectarTrial;

    public void setNectarTrial(boolean enabled) {
        nectarTrial = fixedStation && enabled;
    }

    public double arrivalToleranceDeg() {
        // Nectar session 1797990467281 shifted from 1.979 to 2.023 degrees
        // in one E3 tick. Keep explicit tuning overrides and other lanes intact.
        return nectarTrial && ARRIVED_TOLERANCE_DEG == DEFAULT_ARRIVAL_DEG
                ? 2.10 : ARRIVED_TOLERANCE_DEG;
    }

    public static boolean ENCODER_COUPLED = false;

    // ---- closed loop on the through-bore ----------------------------------
    public static boolean CLOSED_LOOP = false;
    public static double CL_KP        = 0.35;
    public static double CL_TOL_DEG   = 0.75;
    public static double CL_MAX_TRIM  = 0.080;

    private double servoTrim = 0.0;
    private boolean clSaturated = false;

    private long moveStartMs = 0;
    private double lastMoveDeg = 0;

    public void setTurretDeg(double turretDeg) {
        double next = clampTurret(turretDeg);
        double delta = Math.abs(next - commandedDeg);
        if (next != commandedDeg) clearVolleyAim();
        if (delta > 0.25) {
            stationTrimDeg = 0;
            stationTrimCount = 0;
            driftSince = -1;
            lashDir = next > commandedDeg ? +1 : -1;
            lastMoveDeg = delta;
            moveStartMs = System.currentTimeMillis();
            servoTrim = 0.0;
            clSaturated = false;
        }
        commandedDeg = next;
        writeServo();
    }

    public static boolean LASH_COMPENSATE = true;
    // 0.3960 - 0.3907 of servo travel x TURRET_TRAVEL_DEG, measured 6 Dec.
    public static double LASH_DEG = 3.95;
    private int lashDir = +1;

    public int getLashDir() { return lashDir; }

    // A 2 deg follow-up after a stuck first trim moved E3 by 5.23 deg
    // on 1797979529389. Use a smaller step, then allow one backoff only
    // after a measured crossing. Never change the aim or encoder zero.
    public boolean correctStationDrift(long now, boolean eligible) {
        if (!eligible || !fixedStation || !isHomed() || !encoderZeroed || zeroSettling
                || Math.abs(commandedDeg) < 2 || stationTrimCount >= 3 || now - moveStartMs < settleTimeMs()) {
            driftSince = -1;
            return false;
        }
        double measured = getMeasuredDeg(), error = measured - commandedDeg;
        if (!Double.isFinite(error) || Math.abs(measured) > 105
                || Math.abs(error) <= arrivalToleranceDeg() || Math.abs(error) > 3.5) {
            driftSince = -1;
            return false;
        }
        if (driftSince < 0 || now < driftSince || now - driftSince > 600 || Math.abs(error - driftSample) > .25) {
            driftSample = error;
            driftSince = now;
            return false;
        }
        if (now - driftSince < 300) return false;
        double trim;
        if (stationTrimCount == 0) {
            trim = -Math.copySign(Math.min(2.5, Math.abs(error)), error);
        } else if (stationTrimCount == 1) {
            if (error * firstTrimError <= 0 || Math.abs(error) > Math.abs(firstTrimError) + .25)
                return false;
            trim = stationTrimDeg - Math.copySign(1.0, error);
        } else {
            // Only unwind the applied offset. Never cross the original
            // servo command or keep stepping if the encoder is stuck.
            if (error * firstTrimError >= 0) return false;
            double unwind = Math.min(Math.abs(stationTrimDeg), Math.min(2.5, Math.abs(error)));
            trim = stationTrimDeg - Math.copySign(unwind, stationTrimDeg);
        }
        if (Math.abs(commandedDeg + trim) > Math.min(105, TURRET_LIMIT_DEG)) return false;
        if (stationTrimCount == 0) firstTrimError = error;
        stationTrimCount++;
        stationTrimDeg = trim;
        driftSince = -1;
        moveStartMs = now;
        writeServo();
        return true;
    }

    private void writeServo() {
        if (fixedStation || tunedHive) {
            // INIT and both approaches to zero must use exactly the same pulse.
            // Keep this local fit independent of match lash and closed-loop trims.
            double angle = Math.max(-105, Math.min(105, commandedDeg + stationTrimDeg));
            double pos = SERVO_AT_ZERO + SERVO_SIGN * angle / STATION_DEG_PER_SERVO_UNIT;
            servo.setPosition(Math.max(0, Math.min(1, pos)));
            return;
        }
        double eff = commandedDeg;
        if (LASH_COMPENSATE) {
            eff = clampTurret(commandedDeg + lashDir * LASH_DEG / 2.0);
        }
        double pos = servoPositionFor(eff) + servoTrim;
        if (verifyForCalibration || tunedHive) {
            double a = servoPositionFor(-105), b = servoPositionFor(105);
            pos = Math.max(Math.min(a, b), Math.min(Math.max(a, b), pos));
        }
        servo.setPosition(pos < 0 ? 0 : (pos > 1 ? 1 : pos));
    }

    private void serviceClosedLoop() {
        if (fixedStation || tunedHive || !CLOSED_LOOP || !ENCODER_COUPLED || !encoderZeroed) return;
        if (homeState != HomeState.HOMED) return;

        double m = getMeasuredDeg();
        if (Double.isNaN(m)) return;

        double err = commandedDeg - m;
        if (Math.abs(err) <= CL_TOL_DEG) return;

        servoTrim += SERVO_SIGN * CL_KP * err / TURRET_TRAVEL_DEG;
        if (servoTrim >  CL_MAX_TRIM) { servoTrim =  CL_MAX_TRIM; clSaturated = true; }
        else if (servoTrim < -CL_MAX_TRIM) { servoTrim = -CL_MAX_TRIM; clSaturated = true; }
        else clSaturated = false;

        writeServo();
    }

    public double getServoTrim() { return servoTrim; }
    public boolean isTrimSaturated() { return clSaturated; }

    public long settleTimeMs() {
        long normal = SETTLE_BASE_MS + (long) (lastMoveDeg * SERVO_MS_PER_TURRET_DEG);
        // During the measured 15-degree steps the shaft was still moving at 250 ms.
        return (fixedStation || tunedHive) ? Math.max(750, normal) : normal;
    }

    public boolean isSettled() {
        return isSettled(System.currentTimeMillis());
    }

    public double getVolleyReferenceDeg() { return volleyReferenceDeg; }

    void clearVolleyAim() { volleyReferenceDeg = Double.NaN; }

    private boolean withinVolleyAim(double measured, double driftLimit) {
        return fixedStation && isHomed() && !zeroSettling
                && Math.abs(measured) <= Math.min(105, TURRET_LIMIT_DEG)
                && Math.abs(measured - commandedDeg) <= Math.min(2.0, ARRIVED_TOLERANCE_DEG) + .20
                && Math.abs(measured - volleyReferenceDeg) <= driftLimit;
    }

    void checkVolleyRecoil() {
        if (Double.isFinite(volleyReferenceDeg) && !withinVolleyAim(getMeasuredDeg(), VOLLEY_RECOIL_DEG))
            clearVolleyAim();
    }

    void captureVolleyAim(long now) {
        clearVolleyAim();
        if (fixedStation && isHomed() && isSettled(now)) volleyReferenceDeg = getMeasuredDeg();
    }

    boolean isSettled(long now) {
        if (now - moveStartMs < settleTimeMs()) return false;
        if (verifyForCalibration || tunedHive) {
            double measured = getMeasuredDeg();
            if (zeroSettling || !Double.isFinite(measured) || Math.abs(measured) > 105) return false;
            double error = Math.abs(measured - commandedDeg);
            if (error <= arrivalToleranceDeg()) return true;
            return withinVolleyAim(measured, VOLLEY_DRIFT_DEG);
        }
        if (CLOSED_LOOP && ENCODER_COUPLED && encoderZeroed) {
            double s = getSlipDeg();
            return Double.isNaN(s) || Math.abs(s) <= ARRIVED_TOLERANCE_DEG;
        }
        if (!ENCODER_COUPLED) return true;
        double slip = getSlipDeg();
        if (Double.isNaN(slip)) return true;
        return Math.abs(slip) <= ARRIVED_TOLERANCE_DEG;
    }

    String diagnostic(long now, double measured) {
        return " cmd=" + commandedDeg + " enc=" + measured + " err=" + (measured-commandedDeg)
                + " tol=" + arrivalToleranceDeg() + " settleLeftMs=" + Math.max(0, settleTimeMs()-(now-moveStartMs))
                + " settled=" + isSettled(now) + " home=" + homeState + " zeroing=" + zeroSettling
                + " zeroTicks=" + encoderZeroTicks + " zeroDeg=" + encoderZeroDeg + " tuned=" + tunedHive
                + " servo=" + servo.getPosition() + " lash=" + lashDir + " trimDeg=" + stationTrimDeg
                + " servoTrim=" + servoTrim + " saturated=" + clSaturated + " ref=" + volleyReferenceDeg;
    }

    public double getCommandedDeg() { return commandedDeg; }

    public double getMeasuredDeg() {
        if (!encoderZeroed) return Double.NaN;
        int ticks = robot.intakeMot.getCurrentPosition() - encoderZeroTicks;
        return ENCODER_SIGN * ticks * 360.0 / ENCODER_TICKS_PER_REV
                + encoderZeroDeg;
    }

    public int getRawEncoderTicks() { return robot.intakeMot.getCurrentPosition(); }

    public double getSlipDeg() {
        double m = getMeasuredDeg();
        return Double.isNaN(m) ? Double.NaN : m - commandedDeg;
    }

    public boolean isSlipping() {
        double s = getSlipDeg();
        return !Double.isNaN(s) && Math.abs(s) > SLIP_TOLERANCE_DEG;
    }

    public boolean isAtHomeSwitch() { return limit.getState() == LIMIT_TRIGGERED_STATE; }

    // ---- homing ----------------------------------------------------------

    public void beginHoming() {
        homeState = HomeState.VERIFYING;
        phaseStartMs = System.currentTimeMillis();
        searchOffsetDeg = 0.0;
        searchStep = 0;
        setTurretDeg(0.0);
        zeroEncoderHere();
    }

    // Match code: trust the stored zero. Only RobotSetup writes it.

    public void assumeHomed() {
        homeState = HomeState.HOMED;
        phaseStartMs = System.currentTimeMillis();
        searchOffsetDeg = 0.0;
        searchStep = 0;
        setTurretDeg(0.0);
        zeroEncoderHere();
    }

    public void beginSearch() {
        homeState = HomeState.SEARCHING;
        phaseStartMs = System.currentTimeMillis();
        lastStepMs = 0;
        searchOffsetDeg = 0.0;
        searchStep = 0;
    }

    public void update() {
        long now = System.currentTimeMillis();
        if (zeroSettling) {
            int t = robot.intakeMot.getCurrentPosition();
            if (Math.abs(t - zeroLastTicks) > ZERO_SETTLE_TICKS) {
                zeroLastTicks = t;
                zeroQuietMs = now;
            } else if (now - zeroQuietMs >= ZERO_SETTLE_MS) {
                zeroSettling = false;
                commandedDeg = 0.0;
                zeroEncoderHere(0.0);
            }
            return;
        }
        switch (homeState) {
            case VERIFYING:
                if (now - phaseStartMs < VERIFY_SETTLE_MS) break;
                if (isAtHomeSwitch()) {
                    adoptHomeAt(servoPositionFor(0.0));
                } else {
                    homeState = HomeState.NEEDS_SEARCH;
                    if (AUTO_SEARCH_ON_INIT) beginSearch();
                }
                break;

            case SEARCHING: {
                if (now - lastStepMs < SEARCH_STEP_MS) break;
                lastStepMs = now;

                if (isAtHomeSwitch()) {
                    adoptHomeAt(servoPositionFor(searchOffsetDeg));
                    break;
                }

                searchStep++;
                int ring = (searchStep + 1) / 2;
                int side = (searchStep % 2 == 1)
                        ? (SEARCH_FIRST_DIR >= 0 ? +1 : -1)
                        : (SEARCH_FIRST_DIR >= 0 ? -1 : +1);
                searchOffsetDeg = side * ring * SEARCH_STEP_DEG;
                if (Math.abs(searchOffsetDeg) > SEARCH_SPAN_DEG) {
                    homeState = HomeState.FAILED;
                    break;
                }
                servo.setPosition(servoPositionFor(searchOffsetDeg));
                break;
            }

            default:
                break;
        }
        serviceClosedLoop();
    }

    private void adoptHomeAt(double servoPosAtSwitch) {
        SERVO_AT_ZERO = servoPosAtSwitch
                - SERVO_SIGN * HOME_OFFSET_DEG / TURRET_TRAVEL_DEG;
        commandedDeg = HOME_OFFSET_DEG;
        zeroEncoderHere(HOME_OFFSET_DEG);
        homeState = HomeState.HOMED;
    }

    private void zeroEncoderHere() { zeroEncoderHere(0.0); }

    private void zeroEncoderHere(double atDeg) {
        clearVolleyAim();
        encoderZeroTicks = robot.intakeMot.getCurrentPosition();
        encoderZeroDeg = atDeg;
        encoderZeroed = true;
    }

    // Set turret_meas 0 at the stored turret zero. No switch involved:
    // the servo goes to SERVO_AT_ZERO and the encoder is zeroed only
    // once it has stopped moving, so the reference is where it lands.
    /** Establish the same physical zero used when collecting the Red measurements. */
    public void zeroForRedMap() {
        tunedHive = true;
        try { zeroAtServoZero(); } finally { tunedHive = false; }
    }

    public void zeroAtServoZero() {
        clearVolleyAim();
        stationTrimDeg = 0;
        stationTrimCount = 0;
        driftSince = -1;
        homeState = HomeState.HOMED;
        phaseStartMs = System.currentTimeMillis();
        searchOffsetDeg = 0.0;
        searchStep = 0;
        encoderZeroed = false;
        servoTrim = 0.0;
        setTurretDeg(0.0);
        zeroSettling = true;
        zeroQuietMs = System.currentTimeMillis();
        zeroLastTicks = robot.intakeMot.getCurrentPosition();
    }

    public boolean isZeroing() { return zeroSettling; }

    public HomeState getHomeState() { return homeState; }
    public boolean isHomed() { return homeState == HomeState.HOMED; }

    public String getHomeMessage() {
        switch (homeState) {
            case NOT_HOMED:    return "turret not homed - call beginHoming()";
            case VERIFYING:    return "turret moving to forward, confirming...";
            case NEEDS_SEARCH: return "turret NOT at home - park it forward, or press RB to search";
            case SEARCHING:    return String.format("searching %+.1f deg...", searchOffsetDeg);
            case HOMED:        return "turret homed";
            case FAILED:       return "HOME FAILED - check switch polarity and SERVO_AT_ZERO";
        }
        return "";
    }

    public void addTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry t) {
        t.addData("Turret home", getHomeMessage());
        t.addData("Turret cmd (deg)", "%.1f", commandedDeg);
        double m = getMeasuredDeg();
        t.addData("Turret enc (deg)", Double.isNaN(m) ? "not zeroed" : String.format("%.1f", m));
        double s = getSlipDeg();
        t.addData("Turret slip (deg)", Double.isNaN(s) ? "-" : String.format("%.1f%s",
                s, !ENCODER_COUPLED ? "  (ignored, encoder not coupled)"
                   : (isSlipping() ? "  <-- SLIP" : "")));
        t.addData("Turret settled", isSettled());
        t.addData("Turret servo pos", "%.4f", servoPositionFor(commandedDeg));
        t.addData("Home switch", isAtHomeSwitch() ? "AT HOME" : "off");
    }
}
