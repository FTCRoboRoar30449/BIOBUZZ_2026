package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class RobotHardware {

    public final DcMotor intakeMot;
    public final DcMotor conveyorMot;

    public final DcMotorEx nectarShootingMot;
    public final DcMotorEx pollenShootingMot;

    public final Servo turretRot;
    public final Servo flowerIntake;
    public final Servo conveyorPollen;
    public final Servo conveyorNectar;
    public final Servo hoodPollen;
    public final Servo hoodNectar;
    public final Servo gatePollen;

    public final GoBildaPinpointDriver pinpoint;
    public final IMU imu;
    public final Telemetry telemetry;

    public final RevColorSensorV3 sensorIntakeR;
    public final RevColorSensorV3 sensorIntakeL;
    public final RevColorSensorV3 sensorNectarL;
    public final RevColorSensorV3 sensorNectarR;
    public final RevColorSensorV3 sensorPollenL;
    public final RevColorSensorV3 sensorPollenR;

    private final java.util.List<LynxModule> hubs;

    // Both hubs refresh on the next read, so a sample taken straight after
    // this call is one snapshot with one timestamp.
    public void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    public final VoltageSensor battery;

    public final DigitalChannel magneticLimitSwitch;
    public final WebcamName camera;
    public final Limelight3A limeLight;

    // Belt-forward direction.
    public static final DcMotor.Direction CONVEYOR_DIR = DcMotor.Direction.REVERSE;

    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    public static final double SHOOTER_KF = 14.08;

    public static final double SHOOTER_KP = 1.53;
    public static final double SHOOTER_KI = 0.15;
    public static final double SHOOTER_KD = 0.0;

    public static final double SHOOTER_MAX_TICKS_PER_SEC = 3040.0;

    // Flywheel. Single source: ShooterRed/Blue and ShooterCalibration read it.
    public static final double SHOOTER_WHEEL_DIA_M = 0.072;

    // two balls grip differently, so they do not share a value.
    public static double SHOOTER_EFF_NECTAR = 0.432;
    // Streaming value; step 29 hand-feeds one ball and reads higher.
    public static double SHOOTER_EFF_POLLEN = 0.435;

    public static double shooterEfficiency(boolean nectar) {
        return nectar ? SHOOTER_EFF_NECTAR : SHOOTER_EFF_POLLEN;
    }

    public static final double LIMELIGHT_BACK_IN   = 15.066 / 25.4;   // 0.5932
    public static final double LIMELIGHT_HEIGHT_IN = 441.327 / 25.4;  // 17.375
    public static final double LIMELIGHT_PITCH_DEG = 45.0;
    public static final double LIMELIGHT_HFOV_HALF = 27.25;
    public static final double LIMELIGHT_VFOV_HALF = 21.0;

    // Re-measured 6 Dec: CAD vertex at -44.000 / 148.882 / -312.790 mm.
    public static final double C270_RIGHT_IN  = 1.7323;  //  44.000 mm
    public static final double C270_BEHIND_IN = 5.8615;  // 148.882 mm
    public static final double C270_HEIGHT_IN = 12.3146; // 312.790 mm
    // Raised from -40 for a longer seek reach.
    // Fitted to step 14 readings at 24/36/48 in: rms 0.98 in over 7 points.
    public static final double C270_PITCH_DEG = -26.25;  // below horizontal
    public static final double C270_DIAGONAL_FOV_DEG = 43.75;

    public static final double INTAKE_RIGHT_IN  = 1.732;    //  44.000 mm
    public static final double INTAKE_BEHIND_IN = 10.181;   // 258.590 mm
    public static final double INTAKE_HEIGHT_IN = 3.797;    //  96.440 mm

    public static final double FLOWER_COLLECT_IN = 14.535;  // 369.193 mm

    public static final double BUMPER_FWD_IN = 8.786;       // 223.175 mm

    public static final Position cameraPosition =
            new Position(DistanceUnit.INCH, -C270_RIGHT_IN, -C270_BEHIND_IN, C270_HEIGHT_IN, 0);

    public static final YawPitchRollAngles cameraOrientation =
            new YawPitchRollAngles(AngleUnit.DEGREES, 180, C270_PITCH_DEG, 0, 0);

    public RobotHardware(HardwareMap hwMap, Telemetry telemetry) {
        this(hwMap, telemetry, true);
    }

    RobotHardware(HardwareMap hwMap, Telemetry telemetry, boolean useCameras) {
        this.telemetry = telemetry;

        conveyorMot = hwMap.get(DcMotor.class, "conveyorMot");                   // C3
        intakeMot = hwMap.get(DcMotor.class, "intakeMot");                       // E3

        nectarShootingMot = hwMap.get(DcMotorEx.class, "nectarShootingMot");     // C0
        pollenShootingMot = hwMap.get(DcMotorEx.class, "pollenShootingMot");     // E0

        turretRot = hwMap.get(Servo.class, "turretRot");                         // servo C4
        flowerIntake = hwMap.get(Servo.class, "flowerIntake");                   // servo E2
        conveyorPollen = hwMap.get(Servo.class, "conveyorPollen");               // servo C2
        conveyorNectar = hwMap.get(Servo.class, "conveyorNectar");               // servo E0
        hoodPollen = hwMap.get(Servo.class, "hoodPollen");                       // servo C0
        hoodNectar = hwMap.get(Servo.class, "hoodNectar");                       // servo E5
        gatePollen = hwMap.get(Servo.class, "gatePollen");                       // servo C5

        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");           // I2C C1
        imu = hwMap.get(IMU.class, "imu");                                       // I2C C0

        sensorIntakeR = hwMap.get(RevColorSensorV3.class, "sensorIntakeR");      // I2C E0
        sensorIntakeL = hwMap.get(RevColorSensorV3.class, "sensorIntakeL");      // I2C E1
        sensorNectarL = hwMap.get(RevColorSensorV3.class, "sensorNectarL");      // I2C E3
        sensorNectarR = hwMap.get(RevColorSensorV3.class, "sensorNectarR");      // I2C E2
        sensorPollenL = hwMap.get(RevColorSensorV3.class, "sensorPollenL");      // I2C C3
        sensorPollenR = hwMap.get(RevColorSensorV3.class, "sensorPollenR");      // I2C C2

        battery = hwMap.voltageSensor.iterator().next();

        magneticLimitSwitch = hwMap.get(DigitalChannel.class, "magneticLimitSwitch"); // digital C0
        magneticLimitSwitch.setMode(DigitalChannel.Mode.INPUT);

        camera = useCameras ? hwMap.get(WebcamName.class, "Webcam 1") : null;    // USB 2
        limeLight = useCameras ? hwMap.get(Limelight3A.class, "limeLight") : null; // USB 3

        // Without this every encoder read is its own round trip to the hub.
        // AUTO, not MANUAL: RobotSetup reads encoders without going through
        // MechController, and under MANUAL nothing would ever clear for it.
        hubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        configureMotors();
        configureServos();
    }

    private void configureMotors() {
        intakeMot.setDirection(DcMotor.Direction.FORWARD);
        intakeMot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        conveyorMot.setDirection(CONVEYOR_DIR);
        conveyorMot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        conveyorMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        conveyorMot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        configureShooter(nectarShootingMot, DcMotor.Direction.FORWARD);
        configureShooter(pollenShootingMot, DcMotor.Direction.FORWARD);
    }

    private void configureShooter(DcMotorEx m, DcMotor.Direction dir) {
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
    }

    private void configureServos() {
        widen(turretRot);
        widen(hoodPollen);
        widen(hoodNectar);
        widen(gatePollen);
    }

    static void widen(Servo s) {
        if (s instanceof ServoImplEx) {
            ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    /**
     * Voltage-compensated flywheel feedforward.
     *
     * <p>{@link #SHOOTER_KF} is a fixed feedforward calibrated near 12 V. As the pack sags the same
     * kF commands proportionally less duty, so the wheel plateaus below target: measured on 31 Dec
     * at 10.8-11.1 V it held 2914-2957 against a 3035 target, and the plateau moved between shots,
     * which put a different exit speed on every ball of a volley. Scaling kF by the voltage ratio
     * asks for the duty the pack can actually deliver.
     *
     * <p>Only written to the hub when the correction actually moves, because each write is a hub
     * round trip and this runs in the control loop.
     */
    public static boolean SHOOTER_VOLTAGE_COMP = true;
    public static double SHOOTER_NOMINAL_V = 12.0;
    /** Below this the correction stops growing, so a dying pack cannot command absurd duty. */
    public static double SHOOTER_MIN_COMP_V = 9.5;
    private static final double KF_WRITE_THRESHOLD = 0.15;
    private double appliedKf = SHOOTER_KF;
    private double lastVolts = Double.NaN;

    /** The kF this pack voltage needs. Public so telemetry and logs can show it. */
    public double compensatedKf(double volts) {
        if (!SHOOTER_VOLTAGE_COMP || !(volts > 0)) return SHOOTER_KF;
        return SHOOTER_KF * SHOOTER_NOMINAL_V / Math.max(SHOOTER_MIN_COMP_V, volts);
    }

    public double appliedKf() { return appliedKf; }
    public double lastShooterVolts() { return lastVolts; }

    /** Call once per control loop. Re-sends the PIDF only when the correction has moved. */
    public void serviceShooterVoltageComp(double volts) {
        lastVolts = volts;
        double want = compensatedKf(volts);
        if (Math.abs(want - appliedKf) < KF_WRITE_THRESHOLD) return;
        appliedKf = want;
        nectarShootingMot.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, want);
        pollenShootingMot.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, want);
    }

    public static double rpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    public static double ticksPerSecToRpm(double tps) {
        return tps * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    public void addPinpointTelemetry(Telemetry telemetry) {
        if (pinpoint == null) {
            telemetry.addData("Pinpoint", "Not configured");
            return;
        }
        telemetry.addData(
                "Pinpoint",
                "X: %.1f in | Y: %.1f in | Heading: %.1f deg",
                pinpoint.getPosX(DistanceUnit.INCH),
                pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.DEGREES)
        );
    }
}
