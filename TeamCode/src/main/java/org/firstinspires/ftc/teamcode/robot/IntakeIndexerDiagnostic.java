package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Bench test for intake counting, continuous staging, and a reverse-to-forward
 * shooter transition. Only the two intake color/distance sensors are read.
 */
@Config
@TeleOp(name = "Intake Indexer Strategy Test", group = "calibration")
public class IntakeIndexerDiagnostic extends OpMode {
    public static double INTAKE_POWER = IntakeProfile.CRUISE;
    public static double FULL_HOLD_POWER = IntakeProfile.HOLD;
    public static double SLOW_POWER = IntakeProfile.SLOW;
    public static double SLOW_AT_MM = IntakeProfile.TRIGGER_MM;
    public static long SLOW_MS = IntakeProfile.SLOW_MS;
    private boolean slow;
    private final NectarGate gate = new NectarGate();
    private boolean fed;

    private boolean pollenLoaded() { return monitor.pollen > 0; }
    private boolean nectarLoaded() { return monitor.red + monitor.blue > 0; }
    private final IntakeProfile profile = new IntakeProfile();
    private int selected, lastKey;
    private long settingsAt;

    private void logSettings() {
        monitor.benchLog.event("Pollen strategy settings pct cruise=" + Math.round(INTAKE_POWER*100)
                + " slow=" + Math.round(SLOW_POWER*100) + " at=" + SLOW_AT_MM + " ms=" + SLOW_MS
                + " belt=" + Math.round(CONVEYOR_POWER*100) + " reverse=" + Math.round(SHOOTER_REVERSE_POWER*100)
                + " advance=" + BED_ADVANCE_MS + " hold=" + Math.round(FULL_HOLD_POWER*100)
                + " gateMs=" + MechController.pollenGateTimer + " pollenRpm=" + POLLEN_SHOOT_RPM
                + " nectarRpm=" + NECTAR_SHOOT_RPM);
    }
    private boolean releaseBoth;
    private static final String[] MENU = {
        "Cruise", "Slow", "Slow time", "Slow at", "Indexer", "Bed advance", "Reverse", "4-ball hold", "Nectar gate"
    };

    private void tune() {
        int key = gamepad1.dpad_up ? 1 : gamepad1.dpad_down ? 2 :
                gamepad1.dpad_left ? 3 : gamepad1.dpad_right ? 4 : 0;
        if (key == lastKey) return;
        lastKey = key;
        if (key == 0 || gamepad1.b) return;
        if (key <= 2) {
            selected = Math.floorMod(selected + (key == 1 ? -1 : 1), MENU.length);
            return;
        }
        int step = key == 3 ? -1 : 1;
        switch (selected) {
            case 0: INTAKE_POWER = adjust(INTAKE_POWER, step, SLOW_POWER, 1); break;
            case 1: SLOW_POWER = adjust(SLOW_POWER, step, 0, INTAKE_POWER); break;
            case 2: SLOW_MS = Math.max(0, Math.min(1000, SLOW_MS + 25 * step)); break;
            case 3: SLOW_AT_MM = Math.max(1, Math.min(100, SLOW_AT_MM + step)); break;
            case 4: CONVEYOR_POWER = adjust(CONVEYOR_POWER, step, 0, 1); break;
            case 5: BED_ADVANCE_MS = Math.max(0, Math.min(2000, BED_ADVANCE_MS + 25 * step)); break;
            case 6: SHOOTER_REVERSE_POWER = adjust(SHOOTER_REVERSE_POWER, step, 0, 0.5); break;
            case 7: FULL_HOLD_POWER = adjust(FULL_HOLD_POWER, step, 0, 1); break;
            case 8: MechController.pollenGateTimer = Math.max(0,
                    Math.min(15000, MechController.pollenGateTimer + step * 50)); break;
        }
        logSettings();
    }

    private double adjust(double value, int step, double min, double max) {
        return Math.max(min, Math.min(max, (Math.round(value * 100) + step * 5) / 100.0));
    }

    private void showMenu() {
        String[] values = { Math.round(INTAKE_POWER*100)+"%", Math.round(SLOW_POWER*100)+"%",
                SLOW_MS == 0 ? "until clear" : SLOW_MS+" ms", Math.round(SLOW_AT_MM)+" mm",
                Math.round(CONVEYOR_POWER*100)+"%", BED_ADVANCE_MS+" ms",
                Math.round(SHOOTER_REVERSE_POWER*100)+"%", Math.round(FULL_HOLD_POWER*100)+"%",
                MechController.pollenGateTimer+" ms" };
        telemetry.addData("Tune", "%d/%d  %s  < %s >", selected+1, MENU.length, MENU[selected], values[selected]);
        telemetry.addLine("Up/down select | Left/right adjust");
        telemetry.addData("Cruise / slow / slow time / trigger", "%s / %s / %s / %s",
                values[0], values[1], values[2], values[3]);
    }
    public static double CONVEYOR_POWER = IntakeProfile.INDEXER;
    public static double SHOOTER_REVERSE_POWER = IntakeProfile.REVERSE;
    // Starting targets from ShooterCalibration; tune on the robot if needed.
    public static double POLLEN_SHOOT_RPM = 3813.0;
    public static double NECTAR_SHOOT_RPM = 3123.0;
    public static double SHOOTER_READY_FRACTION = 0.92;
    public static long SHOOTER_READY_DWELL_MS = 250;
    // Shared diagnostic thresholds. The yellow ramp itself was inside the 75 mm gate.
    public static double DISTANCE_ENTER_MM = IntakeProfile.ENTER_MM;
    public static double DISTANCE_CLEAR_MM = IntakeProfile.CLEAR_MM;

    public static long BED_ADVANCE_MS = IntakeProfile.ADVANCE_MS;
    private enum Mode { STOPPED, COLLECT_AND_STAGE, ADVANCE, FOURTH, COAST, STAGED, SPIN_UP, FEED }

    private RobotHardware robot;
    private IntakeSensorMonitor monitor;
    private Mode mode = Mode.STOPPED;
    private boolean previousA, previousY, previousX;
    private String status = "Ready. Press START then A to collect";
    private long spinStartNs;
    private long coastStart;
    private long advanceUntil;
    private final IntakeProfile.ReverseHold reverseHold = new IntakeProfile.ReverseHold();
    private boolean pollenBedEngaged = true;
    private long readySinceMs;
    private int startEncoderTicks;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware(hardwareMap, telemetry);
        telemetry.setMsTransmissionInterval(50);
        monitor = new IntakeSensorMonitor(robot.sensorIntakeL, robot.sensorIntakeR, telemetry);
        monitor.benchLog.start("IntakeIndexerDiagnostic");
        monitor.configure();

        // Keep both beds engaged while idle. Pollen bed disengages only during intake.
        robot.conveyorPollen.setPosition(MechController.bedPollenPos(true));
        robot.conveyorNectar.setPosition(MechController.bedNectarPos(true));
        stopAll();

        telemetry.addLine("A start/finish intake | Y spool then auto-feed when ready | B stop | X clear counts while stopped");
        telemetry.addLine("STRATEGY v3 | D-pad up/down select, left/right adjust");
        telemetry.update();
    }

    @Override public void init_loop() {
        tune();
        previousA = gamepad1.a;
        previousY = gamepad1.y;
        sampleAndReport();
    }

    private boolean collecting() {
        return mode == Mode.COLLECT_AND_STAGE || mode == Mode.ADVANCE || mode == Mode.FOURTH;
    }

    @Override public void loop() {
        monitor.benchLog.controls(gamepad1, null);
        boolean a = gamepad1.a, y = gamepad1.y, x = gamepad1.x;
        tune();
        if (!a && !y) releaseBoth = false;
        if (gamepad1.b || (a && y) || !monitor.ready()) {
            stopTest();
            releaseBoth = a || y;
            status = !monitor.ready() ? "Sensor setup failed. Reinitialize" :
                    releaseBoth ? "Stopped. Release A and Y" : "Stopped";
        } else if (!releaseBoth && y && !previousY && mode != Mode.SPIN_UP && mode != Mode.FEED) {
            finishCollecting();
            startSpinUp();
        } else if (!releaseBoth && a && !previousA) {
            if (collecting() || mode == Mode.COAST) {
                if (mode == Mode.COLLECT_AND_STAGE || mode == Mode.FOURTH)
                    reverseHold.begin(System.nanoTime() / 1000000L);
                finishCollecting();
            } else {
                stopTest();
                mode = Mode.COAST;
                coastStart = System.nanoTime();
                status = "Waiting for flywheels to slow";
            }
        } else if (mode == Mode.STOPPED && x && !previousX) {
            monitor.reset();
            fed = false;
            status = "Counts reset";
        }
        if (mode == Mode.COAST) {
            double p = Math.abs(RobotHardware.ticksPerSecToRpm(robot.pollenShootingMot.getVelocity()));
            double n = Math.abs(RobotHardware.ticksPerSecToRpm(robot.nectarShootingMot.getVelocity()));
            if (p < 150 && n < 150) {
                if (fed || monitor.completedPasses() >= 4) monitor.reset();
                fed = false;
                mode = Mode.COLLECT_AND_STAGE;
                slow = false;
                profile.reset();
                setPollenBedEngaged(false);
                setFlywheelsOpenLoop();
                startEncoderTicks = robot.conveyorMot.getCurrentPosition();
                status = "Collecting. A stage | Y shoot";
            } else if (System.nanoTime() - coastStart > 6000000000L) {
                stopTest();
                status = "Coast timeout. Tap A to retry";
            }
        }
        previousA = a;
        previousY = y;
        previousX = x;
        if (mode == Mode.ADVANCE && System.nanoTime() >= advanceUntil) finishCollecting();
        if (!collecting()) serviceMode();
        sampleAndReport();
    }

    private void sampleAndReport() {
        boolean receiving = mode == Mode.COLLECT_AND_STAGE || mode == Mode.FOURTH;
        monitor.sample(receiving, robot.intakeMot.getPower());
        long nowMs = System.nanoTime() / 1000000L;
        gate.observe(receiving && monitor.inZone(), monitor.nectarInZone(), nowMs, MechController.pollenGateTimer);
        boolean gateOpen = gate.open(nowMs);
        robot.gatePollen.setPosition(gateOpen ? MechController.pollenRestPosition : MechController.pollenGatePosition);
        if (receiving) {
            slow = profile.slow(System.nanoTime() / 1000000L, monitor.approaching(SLOW_AT_MM),
                    monitor.bothClear(), SLOW_MS);

            // Count pollen and nectar crossings even when RGB is inconclusive.
            if (mode == Mode.COLLECT_AND_STAGE && monitor.completedPasses() == 3 && monitor.inZone()) {
                mode = Mode.FOURTH;
                setPollenBedEngaged(true);
                status = "Fourth detected. Bed up, pulling in";
            }
            if (mode == Mode.FOURTH && monitor.completedPasses() >= 4) {
                mode = Mode.ADVANCE;
                reverseHold.begin(nowMs);
                status = "Fourth clear. Finishing index";
                advanceUntil = System.nanoTime() + Math.max(0, Math.min(2000, BED_ADVANCE_MS)) * 1000000L;
            }
        }
        if (collecting()) serviceMode();
        monitor.logSample(mode.name(), gateOpen, robot.intakeMot.getPower(), robot.conveyorMot.getPower());
        if (!monitor.reportDue()) return;
        long logNow = System.nanoTime() / 1000000L;
        if (logNow >= settingsAt) {
            settingsAt = logNow + 2000;
            logSettings();
        }
        showMenu();
        telemetry.addData("Nectar gate / hold", "%s / %d ms", gateOpen ? "OPEN" : "closed", MechController.pollenGateTimer);
        telemetry.addData("STRATEGY v3", "%s | bed %s", mode, pollenBedEngaged ? "UP" : "DOWN");
        telemetry.addData("Intake / indexer / passes", "%.0f%% / %.0f%% / %d/4",
                robot.intakeMot.getPower()*100, robot.conveyorMot.getPower()*100, monitor.completedPasses());
        telemetry.addData("Control", status);
        telemetry.addData("Pollen / nectar / total", "%d / %d / %d", monitor.pollen,
                monitor.red + monitor.blue, monitor.pollen + monitor.red + monitor.blue);
        monitor.showReadings();
        telemetry.addData("Intake set / indexer set", "%.0f%% / %.0f%%", INTAKE_POWER*100, CONVEYOR_POWER*100);
        telemetry.addLine("A start/stage | Y shoot | B stop | X clear");
        int ticks = robot.conveyorMot.getCurrentPosition() - startEncoderTicks;
        double p = RobotHardware.ticksPerSecToRpm(robot.pollenShootingMot.getVelocity());
        double n = RobotHardware.ticksPerSecToRpm(robot.nectarShootingMot.getVelocity());
        boolean spinning = mode == Mode.SPIN_UP || mode == Mode.FEED;
        double pt = spinning && pollenLoaded() ? POLLEN_SHOOT_RPM : 0;
        double nt = spinning && nectarLoaded() ? NECTAR_SHOOT_RPM : 0;
        monitor.benchLog.event("WHEEL rpm=" + Math.round(p) + "/" + Math.round(n)
                + " target=" + pt + "/" + nt + " ticks=" + ticks + " note=" + status);
        telemetry.addData("Indexer ticks since start", ticks);
        telemetry.addData("RPM P/N actual (target)", "%.0f (%.0f) / %.0f (%.0f)", p, pt, n, nt);
        monitor.report(robot.intakeMot.getPower());
        telemetry.update();
    }

    private double holdPower() {
        return monitor.completedPasses() >= 4 ? clampPower(FULL_HOLD_POWER) : 0;
    }

    private void finishCollecting() {
        if (!reverseHold.active(System.nanoTime() / 1000000L)) stopWithIntakePower(holdPower());
        setPollenBedEngaged(true);
        mode = Mode.STAGED;
        status = "Staged. Tap Y to shoot or B to stop";
        readySinceMs = 0;
    }

    private void setPollenBedEngaged(boolean engaged) {
        if (pollenBedEngaged == engaged) return;
        robot.conveyorPollen.setPosition(MechController.bedPollenPos(engaged));
        pollenBedEngaged = engaged;
    }

    private void startSpinUp() {
        reverseHold.cancel();
        if (!pollenLoaded() && !nectarLoaded()) {
            status = "Y blocked. No classified balls";
            return;
        }
        if (!validTargets()) {
            status = "Y blocked. Check RPM targets and ready fraction";
            return;
        }
        spinStartNs = System.nanoTime();
        status = "Y accepted. Waiting for loaded wheels";
        mode = Mode.SPIN_UP;
        readySinceMs = 0;
        robot.pollenShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void serviceMode() {
        if ((mode == Mode.SPIN_UP || mode == Mode.FEED) && !validTargets()) {
            stopTest();
            status = "Stopped. Check RPM targets and ready fraction";
            return;
        }
        switch (mode) {
            case COLLECT_AND_STAGE:
            case ADVANCE:
            case FOURTH:
                double cruise = clampPower(INTAKE_POWER);
                double intake = slow ? Math.min(cruise, clampPower(SLOW_POWER)) : cruise;
                robot.intakeMot.setPower(mode == Mode.ADVANCE ? holdPower() : intake);
                robot.conveyorMot.setPower(clampPower(CONVEYOR_POWER));
                reverseLoaded(mode != Mode.ADVANCE || reverseHold.active(System.nanoTime() / 1000000L));
                break;
            case SPIN_UP:
                if (System.nanoTime() - spinStartNs >= 6000000000L) {
                    String reason = status;
                    finishCollecting();
                    status = "Timeout: " + reason + " | Y retry";
                    break;
                }
                robot.intakeMot.setPower(holdPower());
                robot.conveyorMot.setPower(0); // Hold staged balls until the wheels are ready.
                setShooterVelocity(robot.pollenShootingMot, pollenLoaded() ? POLLEN_SHOOT_RPM : 0);
                setShooterVelocity(robot.nectarShootingMot, nectarLoaded() ? NECTAR_SHOOT_RPM : 0);
                if (loadedShootersReady()) {
                    if (readySinceMs == 0) readySinceMs = System.currentTimeMillis();
                    if (System.currentTimeMillis() - readySinceMs >= SHOOTER_READY_DWELL_MS) {
                        mode = Mode.FEED;
                        runShotFeed();
                        status = "Feeding with intake + indexer. B stops all motors";
                    }
                } else {
                    readySinceMs = 0;
                }
                break;
            case FEED:
                runShotFeed();
                setShooterVelocity(robot.pollenShootingMot, pollenLoaded() ? POLLEN_SHOOT_RPM : 0);
                setShooterVelocity(robot.nectarShootingMot, nectarLoaded() ? NECTAR_SHOOT_RPM : 0);
                break;
            case STAGED:
                if (reverseHold.active(System.nanoTime() / 1000000L)) {
                    robot.intakeMot.setPower(holdPower());
                    robot.conveyorMot.setPower(0);
                    reverseLoaded(true);
                } else stopWithIntakePower(holdPower());
                break;
            case STOPPED:
            default:
                stopAll();
                break;
        }
    }

    private void reverseLoaded(boolean enabled) {
        robot.pollenShootingMot.setPower(enabled && pollenLoaded() ? -clampPower(SHOOTER_REVERSE_POWER) : 0);
        robot.nectarShootingMot.setPower(enabled && nectarLoaded() ? -clampPower(SHOOTER_REVERSE_POWER) : 0);
    }

    private void runShotFeed() {
        fed = true;
        robot.intakeMot.setPower(clampPower(INTAKE_POWER));
        robot.conveyorMot.setPower(clampPower(CONVEYOR_POWER));
    }

    private boolean validTargets() {
        double max = RobotHardware.ticksPerSecToRpm(RobotHardware.SHOOTER_MAX_TICKS_PER_SEC);
        return (pollenLoaded() || nectarLoaded())
                && (!pollenLoaded() || (POLLEN_SHOOT_RPM > 0 && POLLEN_SHOOT_RPM <= max))
                && (!nectarLoaded() || (NECTAR_SHOOT_RPM > 0 && NECTAR_SHOOT_RPM <= max))
                && SHOOTER_READY_FRACTION > 0 && SHOOTER_READY_FRACTION <= 1;
    }

    private boolean loadedShootersReady() {
        double pollenRpm = RobotHardware.ticksPerSecToRpm(robot.pollenShootingMot.getVelocity());
        double nectarRpm = RobotHardware.ticksPerSecToRpm(robot.nectarShootingMot.getVelocity());
        double fraction = Math.max(0.0, Math.min(1.0, SHOOTER_READY_FRACTION));
        boolean p = pollenRpm >= POLLEN_SHOOT_RPM * fraction;
        boolean n = nectarRpm >= NECTAR_SHOOT_RPM * fraction;
        status = String.format(java.util.Locale.US, "P %.0f %s | N %.0f %s",
                pollenRpm, !pollenLoaded() ? "off" : p ? "ready" : "low",
                nectarRpm, !nectarLoaded() ? "off" : n ? "ready" : "low");
        return (!pollenLoaded() || p) && (!nectarLoaded() || n);
    }

    private void setShooterVelocity(DcMotorEx motor, double rpm) {
        double safeRpm = Math.max(0.0, Math.min(rpm, RobotHardware.SHOOTER_MAX_TICKS_PER_SEC
                * 60.0 / RobotHardware.SHOOTER_TICKS_PER_REV));
        motor.setVelocity(RobotHardware.rpmToTicksPerSec(safeRpm));
    }

    private void setFlywheelsOpenLoop() {
        robot.pollenShootingMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void stopTest() {
        mode = Mode.STOPPED;
        readySinceMs = 0;
        stopAll();
        setPollenBedEngaged(true);
    }

    private void stopAll() {
        reverseHold.cancel();
        gate.reset();
        if (robot != null) robot.gatePollen.setPosition(MechController.pollenGatePosition);
        stopWithIntakePower(0);
    }

    private void stopWithIntakePower(double intakePower) {
        if (robot == null) return;
        robot.intakeMot.setPower(intakePower);
        robot.conveyorMot.setPower(0);
        robot.pollenShootingMot.setVelocity(0);
        robot.nectarShootingMot.setVelocity(0);
        robot.pollenShootingMot.setPower(0);
        robot.nectarShootingMot.setPower(0);
    }

    private static double clampPower(double power) {
        return Math.max(0.0, Math.min(1.0, Math.abs(power)));
    }

    @Override public void stop() {
        mode = Mode.STOPPED;
        stopAll();
        logSettings();
        if (robot != null) setPollenBedEngaged(true);
        if (monitor != null) monitor.restore();
    }
}
