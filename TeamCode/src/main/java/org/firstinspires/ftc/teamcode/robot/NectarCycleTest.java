package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Nectar-only calibration. No match constants are written. */
@TeleOp(name = "Nectar Cycle Test", group = "calibration")
public class NectarCycleTest extends OpMode {
    private enum Page {
        COLOR("Present RED / BLUE / YELLOW. No motors", 0),
        GATE("Hold A open, release close | X pulse | hold Y auto", 5),
        BED("Hold A disengage, release engage", 6),
        INTAKE("Hold A intake only, release stop", 0),
        INDEX("Hold A shared belt only, release stop", 4),
        SHOOTER("Empty lane! Hold A spin only, release stop", 8),
        CYCLE("A collect | Y shoot staged load | X reset idle", 0);
        final String help;
        final int row;
        Page(String help, int row) { this.help = help; this.row = row; }
    }

    private static final String[] LABELS = {
        "Cruise", "Slow", "Slow at", "Slow time", "Indexer", "Page 2 pulse",
        "Bed advance", "Reverse", "Nectar RPM", "Feed time", "Load", "Bed detect"
    };
    private final NectarCycle cycle = new NectarCycle();
    private final NectarGate manual = new NectarGate();
    private Page page = Page.COLOR;
    private RobotHardware robot;
    private IntakeSensorMonitor monitor;
    private int row, lastKey;
    private boolean oldA, oldY, oldX, oldLB, oldRB, locked = true, open, bedUp = true;
    private int lastTarget, startTicks;
    private String note = "";
    private long reportAt, settingsAt;
    private double bedL, bedR;

    @Override public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(70);
        robot = new RobotHardware(hardwareMap, telemetry);
        robot.pollenShootingMot.setPower(0);
        robot.nectarShootingMot.setPower(0);
        robot.intakeMot.setPower(0);
        robot.conveyorMot.setPower(0);
        monitor = new IntakeSensorMonitor(robot.sensorIntakeL, robot.sensorIntakeR, telemetry);
        monitor.benchLog.start("NectarCycleTest");
        monitor.configure();
        telemetry.addLine("NECTAR 1/7 COLOR | START for live readings | keep path clear");
        telemetry.addLine("LB/RB pages | B stop | D-pad up/down select, left/right change");
        telemetry.update();
    }

    @Override public void init_loop() {
        monitor.sample(true, 0);
        if (monitor.reportDue()) {
            telemetry.addData("SENSOR ONLY", monitor.currentColor());
            monitor.showReadings();
            telemetry.update();
        }
    }

    @Override public void start() {
        monitor.reset();
        startTicks = robot.conveyorMot.getCurrentPosition();
    }

    private boolean running() {
        switch (cycle.phase) {
            case COLLECT: case ADVANCE: case SPIN_UP: case FEED: return true;
            default: return false;
        }
    }

    @Override public void loop() {
        monitor.benchLog.controls(gamepad1, null);
        boolean a = gamepad1.a, y = gamepad1.y, x = gamepad1.x;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
        boolean tapA = a && !oldA, tapY = y && !oldY, tapX = x && !oldX;
        boolean change = (lb && !oldLB) || (rb && !oldRB);
        oldA = a; oldY = y; oldX = x; oldLB = lb; oldRB = rb;
        if (gamepad1.b || (a && y) || (x && (a || y)) || change) {
            cycle.stop();
            manual.reset();
            apply(0, 0, 0, 0, false, true);
            locked = true;
            if (change && !gamepad1.b && lb != rb && !a && !y && !x) {
                page = Page.values()[Math.floorMod(page.ordinal() + (rb ? 1 : -1), Page.values().length)];
                row = page.row;
                cycle.resetHistory();
                monitor.reset();
                startTicks = robot.conveyorMot.getCurrentPosition();
                note = "";
            } else note = "Stopped. Release buttons";
        }
        if (!a && !x && !y && !lb && !rb && !gamepad1.b) locked = false;
        int key = gamepad1.dpad_up ? 1 : gamepad1.dpad_down ? 2 :
                gamepad1.dpad_left ? 3 : gamepad1.dpad_right ? 4 : 0;
        if (!locked && key != 0 && key != lastKey && !a && !y && !x &&
                (!running() || cycle.phase == NectarCycle.Phase.COLLECT)) tune(key);
        lastKey = key;
        long now = System.nanoTime() / 1000000L;
        double rpm = RobotHardware.ticksPerSecToRpm(robot.nectarShootingMot.getVelocity());
        boolean bench = page != Page.CYCLE;
        monitor.sample(bench || cycle.phase == NectarCycle.Phase.COLLECT, robot.intakeMot.getPower());
        if (!locked) {
            if (tapX && page != Page.GATE && !running()) {
                cycle.stop();
                cycle.resetHistory();
                monitor.reset();
                startTicks = robot.conveyorMot.getCurrentPosition();
                note = "Reset";
            }
            if (bench) {
                boolean gatePage = page == Page.GATE;
                if (gatePage && tapX) {
                    manual.reset();
                    manual.observe(true, true, now, cycle.gateMs);
                } else manual.observe(gatePage && y && monitor.inZone(),
                        monitor.ready() && monitor.nectarInZone(), now, cycle.gateMs);
                boolean coast = Math.abs(rpm) >= 150;
                apply(a && page == Page.INTAKE && !coast ? cycle.cruise / 100.0 : 0,
                        a && page == Page.INDEX && !coast ? cycle.index / 100.0 : 0,
                        0, a && page == Page.SHOOTER ? cycle.rpm : 0,
                        gatePage && (a || manual.open(now)), !(page == Page.BED && a));
                note = coast && page != Page.SHOOTER ? "Wait for wheel to coast" : "";
            } else {
                bedL = robot.sensorNectarL.getDistance(DistanceUnit.MM);
                bedR = robot.sensorNectarR.getDistance(DistanceUnit.MM);
                if (tapA && !running() && cycle.phase != NectarCycle.Phase.STAGED) {
                    if (!monitor.ready() || !monitor.bothClear() || Math.abs(rpm) >= 150) {
                        cycle.message = "Check L/R, clear entry and wait for wheel";
                    } else {
                        monitor.reset();
                        startTicks = robot.conveyorMot.getCurrentPosition();
                        cycle.start(now, bedL, bedR);
                        if (cycle.phase == NectarCycle.Phase.COLLECT) row = 0;
                    }
                }
                int previous = cycle.confirmed;
                cycle.update(now, monitor.inZone(), monitor.bothClear(), monitor.approaching(cycle.trigger),
                        monitor.nectarInZone(), monitor.red + monitor.blue, monitor.pollen + monitor.unknown,
                        rpm, tapY, bedL, bedR);
                apply(cycle.intake, cycle.belt, cycle.wheelPower, cycle.target,
                        cycle.gateOpen, cycle.bedUp);
                if (previous != cycle.confirmed || (now >= reportAt && cycle.phase == NectarCycle.Phase.COLLECT))
                    monitor.benchLog.event("NectarBed mm=" + bedL + "/" + bedR
                            + " confirmed=" + cycle.confirmed + " requested=" + cycle.requested
                            + " armed=" + cycle.bedArmed + " gate=" + open + " bedEngaged=" + bedUp);
                note = cycle.message;
            }
        }
        monitor.logSample("Nectar/" + (bench ? page.name() : cycle.phase.name()), open,
                robot.intakeMot.getPower(), robot.conveyorMot.getPower());
        if (now >= reportAt) {
            reportAt = now + 75;
            if (now >= settingsAt) {
                settingsAt = now + 2000;
                logSettings();
            }
            monitor.benchLog.event("WHEEL rpm=0/" + Math.round(rpm) + " target=0/" + lastTarget
                    + " reverse=" + cycle.wheelPower + " note=" + note);
            show(rpm);
        }
    }

    private void apply(double intake, double belt, double reverse, int target, boolean gate, boolean engage) {
        robot.intakeMot.setPower(intake);
        robot.conveyorMot.setPower(belt);
        if (target > 0) {
            if (lastTarget == 0) robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.nectarShootingMot.setVelocity(RobotHardware.rpmToTicksPerSec(target));
        } else {
            if (lastTarget > 0) robot.nectarShootingMot.setVelocity(0);
            if (reverse < 0 && robot.nectarShootingMot.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER)
                robot.nectarShootingMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            robot.nectarShootingMot.setPower(reverse);
        }
        lastTarget = target;
        // Leave all servos untouched on the initial detection screen.
        if (page != Page.COLOR) {
            robot.gatePollen.setPosition(gate ? MechController.pollenRestPosition : MechController.pollenGatePosition);
            robot.conveyorNectar.setPosition(MechController.bedNectarPos(engage));
            if (page == Page.CYCLE || page == Page.INDEX)
                robot.conveyorPollen.setPosition(MechController.bedPollenPos(false));
        }
        open = gate;
        bedUp = engage;
    }

    private int adjust(int v, int delta, int min, int max) {
        return Math.max(min, Math.min(max, v + delta));
    }

    private void tune(int key) {
        boolean live = cycle.phase == NectarCycle.Phase.COLLECT;
        if (key <= 2) {
            do {
                row = Math.floorMod(row + (key == 1 ? -1 : 1), LABELS.length);
            } while (live && !NectarCycle.liveSetting(row));
            return;
        }
        if (live && !NectarCycle.liveSetting(row)) return;
        int d = key == 4 ? 1 : -1;
        switch (row) {
            case 0: cycle.cruise = adjust(cycle.cruise, 5*d, Math.max(5, cycle.slow), 100); break;
            case 1: cycle.slow = adjust(cycle.slow, 5*d, 5, cycle.cruise); break;
            case 2: cycle.trigger = adjust(cycle.trigger, d, 1, 100); break;
            case 3: cycle.slowMs = adjust(cycle.slowMs, 25*d, 25, 1000); break;
            case 4: cycle.index = adjust(cycle.index, 5*d, 5, 100); break;
            case 5: cycle.gateMs = adjust(cycle.gateMs, 50*d, 50, 3000); break;
            case 6: cycle.advanceMs = adjust(cycle.advanceMs, 25*d, 0, 2000); break;
            case 7: cycle.reverse = adjust(cycle.reverse, 5*d, 0, 50); break;
            case 8: cycle.rpm = adjust(cycle.rpm, 50*d, 500, 6000); break;
            case 9: cycle.feedMs = adjust(cycle.feedMs, 50*d, 100, 3000); break;
            case 10: cycle.goal = adjust(cycle.goal, d, 1, MechController.NECTAR_TUNNEL_CAPACITY); break;
            case 11: cycle.bedMm = adjust(cycle.bedMm, d, 3, 50); break;
        }
        logSettings();
    }

    private void logSettings() {
        monitor.benchLog.event("Nectar settings pct"
                + " cruise=" + cycle.cruise + " slow=" + cycle.slow + " at=" + cycle.trigger
                + " ms=" + cycle.slowMs + " belt=" + cycle.index + " reverse=" + cycle.reverse
                + " advance=" + cycle.advanceMs + " pulseMs=" + cycle.gateMs
                + " rpm=" + cycle.rpm + " feedMs=" + cycle.feedMs
                + " goal=" + cycle.goal + " bedMm=" + cycle.bedMm
                + " reverseAfterMs=" + IntakeProfile.REVERSE_AFTER_INTAKE_MS);
    }

    private void show(double rpm) {
        String[] values = {cycle.cruise+"%", cycle.slow+"%", cycle.trigger+" mm", cycle.slowMs+" ms",
                cycle.index+"%", cycle.gateMs+" ms", cycle.advanceMs+" ms", cycle.reverse+"%",
                cycle.rpm+" RPM", cycle.feedMs+" ms", cycle.goal+" balls", cycle.bedMm+" mm"};
        telemetry.addData("NECTAR", "%d/7 %s  |  %s", page.ordinal()+1, page, cycle.phase);
        telemetry.addLine("LB/RB pages | B stop | " + page.help);
        telemetry.addData("Color / red / blue / unknown", "%s | %d / %d / %d",
                monitor.currentColor(), monitor.red, monitor.blue, monitor.unknown);
        telemetry.addData("Last", monitor.lastPass());
        telemetry.addData("Status", note);
        if (page == Page.CYCLE) {
            telemetry.addData("Bed L/R", "%.1f / %.1f mm | detect < %d mm", bedL, bedR, cycle.bedMm);
            telemetry.addData("Entry | Bed | Goal", "%d | %d | %d", monitor.red + monitor.blue,
                    cycle.confirmed, cycle.goal);
            if (cycle.confirmed > 0)
                telemetry.addData("Last bed hit", "#%d %s %.1f mm", cycle.confirmed, cycle.lastSide, cycle.lastBedMm);
        }
        boolean live = cycle.phase == NectarCycle.Phase.COLLECT;
        telemetry.addData(live ? "LIVE" : running() ? "Locked" : "Tune",
                "%s < %s >", LABELS[row], values[row]);
        if (live || !running()) telemetry.addLine("D-pad up/down select | left - / right +");
        if (page != Page.COLOR) telemetry.addData("Gate / bed command", "%s / %s",
                open ? "OPEN" : "closed", bedUp ? "engaged" : "disengaged");
        telemetry.addData("Intake / index / ticks", "%.0f%% / %.0f%% / %d", 100*robot.intakeMot.getPower(),
                100*robot.conveyorMot.getPower(), robot.conveyorMot.getCurrentPosition()-startTicks);
        telemetry.addData("Nectar RPM actual / target", "%.0f / %d", rpm, lastTarget);
        telemetry.addData("Cruise / slow / trigger / time", "%s / %s / %s / %s", values[0], values[1], values[2], values[3]);
        telemetry.addData("Belt / page 2 pulse / advance / reverse", "%s / %s / %s / %s", values[4], values[5], values[6], values[7]);
        telemetry.addData("RPM / feed / goal", "%s / %s / %s", values[8], values[9], values[10]);
        monitor.showReadings();
        telemetry.update();
    }

    @Override public void stop() {
        if (robot != null) apply(0, 0, 0, 0, false, true);
        logSettings();
        if (monitor != null) monitor.restore();
    }
}
