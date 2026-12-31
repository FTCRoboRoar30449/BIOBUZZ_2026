package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DcMotor;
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

    private final DcMotor encoder;
    private final Servo servo;
    private final DigitalChannel limit;
    private EncoderlessTurretAim encoderless;

    /** Select only before initialization; practice/calibration retain feedback. */
    public void useEncoderlessCompetition() {
        if(homeState!=HomeState.NOT_HOMED || verifyForCalibration || fixedStation)
            throw new IllegalStateException("Select encoderless mode before homing");
        encoderless=new EncoderlessTurretAim();
    }
    public boolean encoderlessCompetition() {return encoderless!=null;}
    double angleForPlanCheck() {return encoderless!=null?encoderless.goal():getMeasuredDeg();}
    private void writeEncoderless() {
        servo.setPosition(Math.max(0,Math.min(1,SERVO_AT_ZERO
                +SERVO_SIGN*encoderless.pulse()/STATION_DEG_PER_SERVO_UNIT)));
    }

    private HomeState homeState = HomeState.NOT_HOMED;
    private double commandedDeg = 0.0;
    private int encoderZeroTicks = 0;
    private boolean encoderZeroed = false;
    private boolean verifyForCalibration;
    private boolean fixedStation;
    private boolean tunedHive;
    // Adaptive practice only. Take up backlash in the same clockwise direction
    // as the measured inverse map, then require real quiet encoder feedback.
    private boolean preparedEnabled,preparedProfile,preparing,preparationBlocked,pendingPreparedMotion;
    private double prePulse,quietEncoder,preparedGoal;
    private long prepareStarted,preparedQuietSince=-1;
    private double prepareQuietEncoder;
    private long prepareQuietSince;
    private boolean preparedFeedStarted,preparedStable;
    private static final long PREPARED_SAMPLE_MAX_GAP_MS=220;
    static boolean preparedSampleFresh(long now,long last) {
        return last>=0 && now>=last && now-last<=PREPARED_SAMPLE_MAX_GAP_MS;
    }
    private final long[] preparedTimes=new long[128];
    private final double[] preparedReadings=new double[128];
    private int preparedHead,preparedSamples;
    private boolean preparedZero;
    private int zeroPhase;
    private long zeroMoveStarted;

    // Use the calibration scale and encoder gate only on tuned Red shots.
    void setTunedHive(boolean enabled, boolean nectar) {
        if(encoderless!=null)return;
        if (fixedStation) return;
        if (enabled != tunedHive) {
            tunedHive = enabled;
            cancelPreparedAim();
            // Never carry a practice pulse correction into another attempt,
            // even when the next requested angle is identical.
            practiceOffsetDeg = Double.NaN;
            stationTrimDeg = 0;
            stationTrimCount = 0;
            driftSince = -1;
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
    private double practiceOffsetDeg = Double.NaN;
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
    public void requireCalibrationFeedback() {
        if(encoderless!=null)throw new IllegalStateException("Calibration needs encoder feedback");
        verifyForCalibration = true;
    }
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
        this(robot.turretRot,robot.intakeMot,robot.magneticLimitSwitch);
    }

    TurretController(Servo servo,DcMotor encoder,DigitalChannel limit) {
        this.encoder=encoder;
        this.servo=servo;
        this.limit=limit;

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
        setTurretDeg(turretDeg, false);
    }

    // Latch the approach once. Recomputing direction on every sample would
    // reverse the correction whenever the shaft crosses the target.
    void setPracticePollenDeg(double turretDeg) {
        setTurretDeg(turretDeg, tunedHive && !fixedStation && !nectarTrial && isHomed()
                && encoderZeroed && !zeroSettling);
    }

    void cancelPreparedAim() {
        preparing=preparedProfile=preparationBlocked=pendingPreparedMotion=false;
        preparedFeedStarted=false;
        clearPreparedStability();
        preparedQuietSince=-1;
    }

    boolean isPreparingPracticeAim() {return preparing;}
    boolean isWaitingPreparedMotion() {return pendingPreparedMotion;}
    boolean finalCommandWaitElapsed(long now) {
        return !preparing && !pendingPreparedMotion && !preparationBlocked && now-moveStartMs>=settleTimeMs();
    }

    void resetPreparedAcquisition() {
        if(preparedProfile) {preparedFeedStarted=false;clearPreparedStability();}
    }

    boolean needsPreparedPracticeAim(double goal) {
        if(encoderless!=null)return false;
        return preparedEnabled && tunedHive && !fixedStation
                && Double.isFinite(PreparedTurretAim.pulse(clampTurret(goal)))
                && (!preparedProfile || Math.abs(clampTurret(goal)-preparedGoal)>.25);
    }

    void setPreparedPracticeDeg(double goal,boolean allowPreparation) {
        setPreparedPracticeDeg(goal,allowPreparation,false,System.currentTimeMillis());
    }

    void setPreparedPracticeDeg(double goal,boolean allowPreparation,long now) {
        setPreparedPracticeDeg(goal,allowPreparation,false,now);
    }

    static boolean trackPreparedShift(boolean tracking,boolean prepared,double oldGoal,double next) {
        return tracking && prepared && Double.isFinite(oldGoal) && Double.isFinite(next)
                && Math.abs(next-oldGoal)<=2.0;
    }

    void setPreparedPracticeDeg(double goal,boolean allowPreparation,boolean trackMotion,long now) {
        if(encoderless!=null) {
            encoderless.command(goal,now);commandedDeg=encoderless.goal();writeEncoderless();return;
        }
        if (preparedEnabled && zeroSettling) return;
        double next=clampTurret(goal),pulse=nectarTrial
                ? PreparedTurretAim.nectarPulse(next) : PreparedTurretAim.adaptivePulse(next);
        if(!preparedEnabled || !tunedHive || fixedStation || !isHomed() || !encoderZeroed
                || zeroSettling || !Double.isFinite(pulse)) {
            if(nectarTrial)setTurretDeg(next);else setPracticePollenDeg(next);
            return;
        }
        boolean change=needsPreparedPracticeAim(next);
        // During an armed moving trial the pose changes every loop. Repeating
        // the ten-degree backlash approach on each small target change drove
        // the turret back across zero and prevented any feed. Keep the first
        // preparation, then follow bounded live targets with the same map.
        // The encoder stability, aim overlap and speed gates still own feed.
        if(change && trackPreparedShift(trackMotion,preparedProfile,preparedGoal,next)
                && allowPreparation) {
            preparedGoal=commandedDeg=next;
            practiceOffsetDeg=pulse-next;
            if(preparing) prePulse=clampTurret(pulse-10);
            writeServo();
            return;
        }
        // A caller must stop feeding before requesting the preparation move.
        if((change || pendingPreparedMotion) && !allowPreparation) {preparationBlocked=true;return;}
        preparationBlocked=false;
        preparedProfile=true;
        if(change) {
            preparedGoal=next;
            preparedFeedStarted=false;
            clearPreparedStability();
            clearVolleyAim();stationTrimDeg=0;stationTrimCount=0;driftSince=-1;
            pendingPreparedMotion=false;
            lastMoveDeg=Math.abs(next-commandedDeg);moveStartMs=now;
            quietEncoder=getMeasuredDeg();preparedQuietSince=moveStartMs;
            prepareQuietEncoder=quietEncoder;prepareQuietSince=moveStartMs;
            preparing=allowPreparation;
            prepareStarted=moveStartMs;
            prePulse=clampTurret(pulse-10);
        }
        if(pendingPreparedMotion) {
            pendingPreparedMotion=false;
            prepareStarted=moveStartMs=now;
            quietEncoder=prepareQuietEncoder=getMeasuredDeg();
            preparedQuietSince=prepareQuietSince=now;
        }
        commandedDeg=next;practiceOffsetDeg=pulse-next;
        writeServo();
    }

    private void servicePreparedAim(long now) {
        if(!preparedProfile || pendingPreparedMotion)return;
        double measured=getMeasuredDeg();
        if(!Double.isFinite(measured) || Math.abs(measured-quietEncoder)>.09) {
            preparedQuietSince=now;quietEncoder=measured;
        }
        if(preparedQuietSince<0)preparedQuietSince=now;
        if(!Double.isFinite(measured) || Math.abs(measured-prepareQuietEncoder)>.30) {
            prepareQuietSince=now;prepareQuietEncoder=measured;
        }
        if(preparing && now-prepareStarted>=900 && now-prepareQuietSince>=200) {
            preparing=false;moveStartMs=now;lastMoveDeg=10;preparedQuietSince=now;
            clearPreparedStability();
            writeServo();
        }
        if (!preparing) observePreparedStability(now,measured);
    }

    private void clearPreparedStability() {
        preparedSamples=preparedHead=0;
        preparedStable=false;
    }

    private void observePreparedStability(long now,double measured) {
        if (!Double.isFinite(measured)) {clearPreparedStability();return;}
        if (preparedSamples>0) {
            long last=preparedTimes[(preparedHead+preparedSamples-1)%preparedTimes.length];
            if(now==last)return;
            if(!preparedSampleFresh(now,last))clearPreparedStability();
        }
        if(preparedSamples==preparedTimes.length) {
            preparedHead=(preparedHead+1)%preparedTimes.length;preparedSamples--;
        }
        int at=(preparedHead+preparedSamples)%preparedTimes.length;
        preparedTimes[at]=now;preparedReadings[at]=measured;preparedSamples++;
        while(preparedSamples>1 && preparedTimes[(preparedHead+1)%preparedTimes.length]<=now-500) {
            preparedHead=(preparedHead+1)%preparedTimes.length;preparedSamples--;
        }
        double min=measured,max=measured;
        for(int i=0;i<preparedSamples;i++) {
            double value=preparedReadings[(preparedHead+i)%preparedTimes.length];
            min=Math.min(min,value);max=Math.max(max,value);
        }
        preparedStable=preparedSamples>=4 && now-preparedTimes[preparedHead]>=500 && max-min<=.30;
    }

    private double preparedAimTolerance() {
        // Use the validated lane tolerance, leaving one encoder tick of
        // acquisition headroom. A separate1.5deg gate rejected stable loaded
        // positions that already met the2.0/2.1deg firing requirement.
        return preparedProfile && !preparedFeedStarted
                ? Math.max(0,arrivalToleranceDeg()-360.0/ENCODER_TICKS_PER_REV) : arrivalToleranceDeg();
    }

    void markPreparedFeed(long now) {
        if(preparedProfile && isSettled(now))preparedFeedStarted=true;
    }

    private boolean preparedQuiet(long now) {
        long last=preparedSamples==0 ? -1 : preparedTimes[(preparedHead+preparedSamples-1)%preparedTimes.length];
        return !preparationBlocked && (!preparedProfile
                || (!preparing && preparedSampleFresh(now,last)
                    && (preparedFeedStarted || (preparedStable
                        && preparedQuietSince>=0 && now-preparedQuietSince>=150))));
    }

    double getPracticeOffsetDeg() { return practiceOffsetDeg; }

    private double pulseOffset() {
        return Double.isFinite(practiceOffsetDeg) ? practiceOffsetDeg : 0;
    }

    private void setTurretDeg(double turretDeg, boolean practice) {
        if(encoderless!=null) {
            encoderless.command(turretDeg,System.currentTimeMillis());
            commandedDeg=encoderless.goal();writeEncoderless();return;
        }
        cancelPreparedAim();
        double next = clampTurret(turretDeg);
        double delta = Math.abs(next - commandedDeg);
        boolean change = practice != Double.isFinite(practiceOffsetDeg);
        if (next != commandedDeg || change) clearVolleyAim();
        if (delta > 0.25 || change) {
            practiceOffsetDeg = Double.NaN;
            if (practice) {
                double from = getMeasuredDeg();
                // An already aligned repeat is not a direction reversal.
                if (Math.abs(next-from) > DEFAULT_ARRIVAL_DEG) lashDir = next > from ? 1 : -1;
                practiceOffsetDeg = AdaptiveTurretAim.offset(next, lashDir > 0);
            } else {
                lashDir = next > commandedDeg ? +1 : -1;
            }
            stationTrimDeg = 0;
            stationTrimCount = 0;
            driftSince = -1;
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
        return correctDrift(now, eligible && fixedStation, false);
    }

    // Session 1798069988371: E3 moved one tick after the first correction.
    // Reuse the fixed-station follow-up and overshoot backoff before feed.
    boolean correctAdaptivePollenDrift(long now, boolean eligible) {
        return correctDrift(now, eligible && tunedHive && !fixedStation && !nectarTrial, true);
    }

    boolean correctAdaptiveSharedDrift(long now, boolean eligible) {
        return correctDrift(now,eligible && tunedHive && !fixedStation && !nectarTrial,
                true,3.5,1.0);
    }

    boolean correctAdaptiveNectarDrift(long now, boolean eligible) {
        // Session 1798246861024 settled 4.30 degrees beyond the Nectar aim.
        // Keep each servo step and the firing gate unchanged.
        return correctDrift(now,eligible && tunedHive && !fixedStation && nectarTrial,true,5.0);
    }

    // One E3 tick moved the error between 1.998 and 2.043 degrees.
    // Leave headroom while a pre-feed correction is available. Keep
    // the normal arrival gate after the follow-up or a change of sign.
    private double practiceAimLimit(double error) {
        boolean canTrim=Math.abs(commandedDeg)>=2 && (stationTrimCount==0
                || (stationTrimCount==1 && error*firstTrimError>0));
        return canTrim ? Math.min(1.8,arrivalToleranceDeg()) : arrivalToleranceDeg();
    }

    boolean practiceAimReady() {
        if(encoderless!=null)return encoderless.ready();
        double error=getSlipDeg();
        return preparedQuiet(System.currentTimeMillis()) && Math.abs(error)<=(preparedProfile?preparedAimTolerance():practiceAimLimit(error));
    }

    private boolean correctDrift(long now, boolean eligible, boolean adaptive) {
        return correctDrift(now,eligible,adaptive,3.5);
    }

    private boolean correctDrift(long now, boolean eligible, boolean adaptive, double maximumError) {
        return correctDrift(now,eligible,adaptive,maximumError,Double.NaN);
    }

    private boolean correctDrift(long now, boolean eligible, boolean adaptive,
                                 double maximumError, double sharedTolerance) {
        // Correction has its own 300 ms stable-error dwell below. Small encoder
        // vibration must not prevent prefeed recovery; feeding keeps its stricter
        // quiet gate and the original angular tolerance.
        if (preparing || preparationBlocked || !eligible || !isHomed() || !encoderZeroed || zeroSettling
                || (Math.abs(commandedDeg) < 2 && !preparedProfile) || stationTrimCount >= 3
                || now - moveStartMs < Math.max(settleTimeMs(),preparedProfile?1000:0)) {
            driftSince = -1;
            return false;
        }
        double measured = getMeasuredDeg(), error = measured - commandedDeg;
        double tolerance=Double.isFinite(sharedTolerance) ? sharedTolerance
                : adaptive && !preparedProfile ? practiceAimLimit(error) : preparedAimTolerance();
        if (!Double.isFinite(error) || Math.abs(measured) > 105
                || Math.abs(error) <= tolerance
                || Math.abs(error) > maximumError) {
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
        } else if (preparedProfile && error * firstTrimError < 0) {
            // A prepared correction may cross the target. Unwind one bounded
            // degree, then approach clockwise again rather than pushing blindly.
            double unwind = Math.min(Math.abs(stationTrimDeg), Math.min(1.0, Math.abs(error)));
            trim = stationTrimDeg - Math.copySign(unwind, stationTrimDeg);
        } else if (stationTrimCount == 1) {
            if (error * firstTrimError <= 0 || Math.abs(error) > Math.abs(firstTrimError) + .25)
                return false;
            trim = stationTrimDeg - Math.copySign(1.0, error);
        } else if(adaptive && maximumError>3.5 && error*firstTrimError>0) {
            // Nectar run 1798247797627 responded slowly after step two.
            // One final degree is allowed only after measurable convergence,
            // an extra settle, and the usual stable-error observation.
            if(Math.abs(error)>Math.abs(firstTrimError)-.5 || now-moveStartMs<1500)
                return false;
            trim=stationTrimDeg-Math.copySign(1.0,error);
        } else {
            // Only unwind the applied offset. Never cross the original
            // servo command or keep stepping if the encoder is stuck.
            if (error * firstTrimError >= 0) return false;
            double unwind = Math.min(Math.abs(stationTrimDeg), Math.min(2.5, Math.abs(error)));
            trim = stationTrimDeg - Math.copySign(unwind, stationTrimDeg);
        }
        if (Math.abs(commandedDeg + pulseOffset() + trim) > Math.min(105, TURRET_LIMIT_DEG)) return false;
        if (stationTrimCount == 0) firstTrimError = error;
        stationTrimCount++;
        stationTrimDeg = trim;
        driftSince = -1;
        moveStartMs = now;
        if (preparedProfile) {
            // Reverse pulse trims were absorbed by backlash in the combined-load
            // +85 degree test. Acquire every corrected pulse by the same approach
            // used to collect the inverse map. Keep the existing trim/count caps.
            preparing = true;
            pendingPreparedMotion = true;
            preparedFeedStarted = false;
            clearVolleyAim();
            clearPreparedStability();
            prepareStarted = now;
            prePulse = clampTurret(commandedDeg + pulseOffset() + stationTrimDeg - 10);
            quietEncoder = measured;
            preparedQuietSince = now;
            prepareQuietEncoder=measured;
            prepareQuietSince=now;
        }
        writeServo();
        return true;
    }

    private void writeServo() {
        if(pendingPreparedMotion)return;
        if (fixedStation || tunedHive) {
            // INIT and both approaches to zero must use exactly the same pulse.
            // Keep this local fit independent of match lash and closed-loop trims.
            double limit = Double.isFinite(practiceOffsetDeg) ? Math.min(105, TURRET_LIMIT_DEG) : 105;
            double angle = Math.max(-limit, Math.min(limit, (preparing?prePulse:commandedDeg + pulseOffset() + stationTrimDeg)));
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

    // Adaptive RED Pollen only. Freeze the encoder sample that admitted this
    // belt start. Never chase drift or reuse it after a pause.
    private boolean practiceFeedSample(long now, double measured) {
        return tunedHive && !fixedStation && !nectarTrial && isHomed() && encoderZeroed
                && !zeroSettling && now - moveStartMs >= settleTimeMs()
                && Math.abs(measured) <= Math.min(105, TURRET_LIMIT_DEG)
                && arrivalToleranceDeg() == DEFAULT_ARRIVAL_DEG;
    }

    void capturePracticeFeedAim(long now, double measured) {
        clearVolleyAim();
        if (practiceFeedSample(now, measured) && Math.abs(measured - commandedDeg) <= DEFAULT_ARRIVAL_DEG)
            volleyReferenceDeg = measured;
    }

    boolean holdsPracticeFeedAim(long now, double measured) {
        if(preparedProfile)return false;
        // Session 1798072411596 toggled between 1.974 and 2.018 deg.
        double tick = Math.min(360.0 / 8192, 360.0 / ENCODER_TICKS_PER_REV);
        return ENCODER_TICKS_PER_REV > 0 && tick > 0 && practiceFeedSample(now, measured)
                && Math.abs(measured - volleyReferenceDeg) <= tick + 1e-9
                && Math.abs(measured - commandedDeg) <= DEFAULT_ARRIVAL_DEG + tick;
    }

    boolean encoderSettled(long now, double measured) {
        if(encoderless!=null)return encoderless.ready();
        return preparedQuiet(now) && now - moveStartMs >= settleTimeMs() && !zeroSettling && Math.abs(measured) <= 105
                && (Math.abs(measured - commandedDeg) <= preparedAimTolerance()
                    || withinVolleyAim(measured, VOLLEY_DRIFT_DEG));
    }

    boolean isSettled(long now) {
        if(encoderless!=null)return encoderless.ready();
        if (!preparedQuiet(now) || now - moveStartMs < settleTimeMs()) return false;
        if (verifyForCalibration || tunedHive) return encoderSettled(now, getMeasuredDeg());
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
        return " mode="+(encoderless!=null?"MODEL_ONLY":"ENCODER")+" cmd=" + commandedDeg + " enc=" + measured + " err=" + (measured-commandedDeg)
                + " tol=" + arrivalToleranceDeg() + " settleLeftMs=" + Math.max(0, settleTimeMs()-(now-moveStartMs))
                + " acquireTol="+preparedAimTolerance()
                + " settled=" + isSettled(now) + " home=" + homeState + " zeroing=" + zeroSettling
                + " zeroTicks=" + encoderZeroTicks + " zeroDeg=" + encoderZeroDeg + " tuned=" + tunedHive
                + " servo=" + servo.getPosition() + " lash=" + lashDir + " trimDeg=" + stationTrimDeg
                + " preparing="+preparing+" prepared="+preparedProfile
                + " prepareBlocked="+preparationBlocked
                + " correctionPending="+pendingPreparedMotion
                + " stable="+preparedStable+" acquired="+preparedFeedStarted
                + " approachOffsetDeg=" + practiceOffsetDeg
                + " servoTrim=" + servoTrim + " saturated=" + clSaturated + " ref=" + volleyReferenceDeg;
    }

    public double getCommandedDeg() { return commandedDeg; }

    public double getMeasuredDeg() {
        if (encoderless!=null || !encoderZeroed) return Double.NaN;
        int ticks = encoder.getCurrentPosition() - encoderZeroTicks;
        return ENCODER_SIGN * ticks * 360.0 / ENCODER_TICKS_PER_REV
                + encoderZeroDeg;
    }

    public int getRawEncoderTicks() {
        if(encoderless!=null)throw new IllegalStateException("Encoder disabled in model mode");
        return encoder.getCurrentPosition();
    }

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
        if(encoderless!=null) {zeroAtServoZero();return;}
        homeState = HomeState.VERIFYING;
        phaseStartMs = System.currentTimeMillis();
        searchOffsetDeg = 0.0;
        searchStep = 0;
        setTurretDeg(0.0);
        zeroEncoderHere();
    }

    // Match code: trust the stored zero. Only RobotSetup writes it.

    public void assumeHomed() {
        if(encoderless!=null) {zeroAtServoZero();return;}
        homeState = HomeState.HOMED;
        phaseStartMs = System.currentTimeMillis();
        searchOffsetDeg = 0.0;
        searchStep = 0;
        setTurretDeg(0.0);
        zeroEncoderHere();
    }

    public void beginSearch() {
        if(encoderless!=null)throw new IllegalStateException("Model mode uses stored servo center");
        homeState = HomeState.SEARCHING;
        phaseStartMs = System.currentTimeMillis();
        lastStepMs = 0;
        searchOffsetDeg = 0.0;
        searchStep = 0;
    }

    public void update() { update(System.currentTimeMillis()); }

    void update(long now) {
        if(encoderless!=null) {
            encoderless.update(now);writeEncoderless();
            zeroSettling=!encoderless.homed();return;
        }
        if (zeroSettling) {
            int t = encoder.getCurrentPosition();
            if(preparedZero) {
                if(Math.abs(t-zeroLastTicks)>2) {zeroLastTicks=t;zeroQuietMs=now;}
                if(zeroPhase==0 && now-zeroMoveStarted>=1000 && now-zeroQuietMs>=250) {
                    servo.setPosition(SERVO_AT_ZERO);zeroPhase=1;zeroMoveStarted=zeroQuietMs=now;zeroLastTicks=t;
                } else if(zeroPhase==1 && now-zeroMoveStarted>=1200 && now-zeroQuietMs>=ZERO_SETTLE_MS) {
                    preparedZero=zeroSettling=false;commandedDeg=0;zeroEncoderHere(0);
                }
                return;
            }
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
        servicePreparedAim(now);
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
        encoderZeroTicks = encoder.getCurrentPosition();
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

    void zeroForPreparedPractice() {
        if(encoderless!=null)throw new IllegalStateException("Practice needs encoder feedback");
        preparedEnabled=true;
        zeroForRedMap();
        if(ZERO_SETTLE_MS>0) {
            preparedZero=true;zeroPhase=0;zeroMoveStarted=zeroQuietMs=System.currentTimeMillis();
            zeroLastTicks=encoder.getCurrentPosition();
            servo.setPosition(SERVO_AT_ZERO-12/STATION_DEG_PER_SERVO_UNIT);
        }
    }

    public void zeroAtServoZero() {
        if(encoderless!=null) {
            encoderless.home(System.currentTimeMillis());
            commandedDeg=0;homeState=HomeState.HOMED;zeroSettling=true;
            writeEncoderless();return;
        }
        preparedZero=false;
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
        zeroLastTicks = encoder.getCurrentPosition();
    }

    public boolean isZeroing() { return zeroSettling; }

    public HomeState getHomeState() { return homeState; }
    public boolean isHomed() { return encoderless!=null?encoderless.homed():homeState == HomeState.HOMED; }

    public String getHomeMessage() {
        if(encoderless!=null)return "MODEL ONLY: "+encoderless.status()+" (no encoder verification)";
        if (zeroSettling) return preparedZero ? "turret centering, wait for encoder" : "turret zero settling";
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
        t.addData("Turret enc (deg)", Double.isNaN(m) ? (encoderless!=null?"disabled":"not zeroed") : String.format("%.1f", m));
        double s = getSlipDeg();
        t.addData("Turret slip (deg)", Double.isNaN(s) ? "-" : String.format("%.1f%s",
                s, !ENCODER_COUPLED && !verifyForCalibration && !tunedHive ? "  (ignored, encoder not coupled)"
                   : (isSlipping() ? "  <-- SLIP" : "")));
        t.addData("Turret settled", isSettled());
        t.addData("Turret servo pos", "%.4f", servo.getPosition());
        if(preparedEnabled) t.addData("Turret feed gate", "acquire %.1f / run %.1f deg | %s",
                preparedAimTolerance(),arrivalToleranceDeg(),
                zeroSettling?"centering":pendingPreparedMotion?"applying correction":preparing?"taking up backlash":isSettled()?"aim ready":"waiting for stable aim");
        t.addData("Home switch", isAtHomeSwitch() ? "AT HOME" : "off");
    }
}
