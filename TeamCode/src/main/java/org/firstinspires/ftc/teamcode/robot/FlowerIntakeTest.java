package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Stationary pollen pickup. Driver confirms arm extension before moving the scoop. */
@TeleOp(name = "Flower Intake Test", group = "calibration")
public class FlowerIntakeTest extends OpMode {
    private RobotHardware robot;
    private IntakeSensorMonitor monitor;
    private final IntakeProfile profile = new IntakeProfile();
    private final FlowerJog jog = new FlowerJog();
    private boolean ready, locked = true, full;
    private long deployStart = -1;
    private double lastCmd = Double.NaN;
    private String lastState = "";

    @Override public void init() {
        robot = new RobotHardware(hardwareMap, telemetry);
        stopMotors();
        monitor = new IntakeSensorMonitor(robot.sensorIntakeL, robot.sensorIntakeR, telemetry);
        monitor.benchLog.start("FlowerIntakeTest");
        monitor.configure();
        telemetry.addLine("Clear arm and scoop. START, then hold RB to deploy or tap LB if extended.");
        telemetry.setMsTransmissionInterval(80);
    }

    @Override public void loop() {
        monitor.benchLog.controls(gamepad1, null);
        long now = System.nanoTime() / 1000000L;
        boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
        boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;
        boolean up = gamepad1.dpad_up;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right, mark = gamepad1.dpad_down;
        int pressed = (a?1:0) + (x?1:0) + (y?1:0) + (rb?1:0) + (lb?1:0) + (up?1:0)
                + (left?1:0) + (right?1:0) + (mark?1:0);
        if (gamepad1.b || pressed > 1) {
            deployStart = -1;
            locked = true;
            stopMotors();
        } else if (pressed == 0) locked = false;
        double intake = 0, belt = 0, cmd = MechController.FLOWER_REST;
        String state = "REST";
        if (locked) state = "RELEASE";
        else if (!ready) {
            state = "WAIT_ARM";
            if (lb) {
                ready = true;
                locked = true;
                deployStart = -1;
            } else if (rb) {
                if (deployStart < 0) deployStart = now;
                long elapsed = now - deployStart;
                state = "DEPLOY";
                if (elapsed < MechController.DEPLOY_MS) intake = MechController.DEPLOY_POWER;
                else if (elapsed >= MechController.DEPLOY_MS + MechController.DEPLOY_SCOOP_DELAY_MS) {
                    ready = true;
                    locked = true;
                }
            } else deployStart = -1;
        } else if (up) {
            full = false;
            monitor.reset();
            locked = true;
        } else if (x || y || a) {
            if (full) state = "FULL";
            else if (a && !monitor.ready()) state = "SENSOR_ERROR";
            else {
                state = a ? "COLLECT" : y ? "SHAKE" : "DOWN";
                cmd = x ? MechController.FLOWER_SCOOP : MechController.scoopDitherPos();
            }
        }
        double manual = jog.update(now, ready && !locked && !full && state.equals("REST"),
                right ? 1 : left ? -1 : 0, mark, MechController.FLOWER_REST,
                gamepad1.left_trigger > .5 || gamepad1.right_trigger > .5);
        if (jog.active) {
            state = "MANUAL";
            cmd = manual;
        }
        boolean collect = state.equals("COLLECT");
        if (!collect) {
            profile.reset();
            robot.intakeMot.setPower(intake);
            robot.conveyorMot.setPower(0);
        }
        monitor.sample(collect, robot.intakeMot.getPower());
        if (collect && monitor.completedPasses() >= 4) {
            full = true;
            collect = false;
            state = "FULL";
            cmd = MechController.FLOWER_REST;
        }
        if (collect) {
            intake = profile.slow(now, monitor.approaching(IntakeProfile.TRIGGER_MM),
                    monitor.bothClear(), IntakeProfile.SLOW_MS) ? IntakeProfile.SLOW : IntakeProfile.CRUISE;
            belt = IntakeProfile.INDEXER;
        }
        if (ready) {
            robot.flowerIntake.setPosition(cmd);
            if (jog.marked) monitor.benchLog.event("MARK servo=flowerIntake cmd=" + cmd);
            robot.gatePollen.setPosition(MechController.pollenGatePosition);
            robot.conveyorPollen.setPosition(MechController.bedPollenPos(!collect));
            robot.conveyorNectar.setPosition(MechController.bedNectarPos(false));
        }
        robot.intakeMot.setPower(intake);
        robot.conveyorMot.setPower(belt);
        if (!state.equals(lastState) || lastCmd != cmd) {
            lastCmd = cmd;
            lastState = state;
            monitor.benchLog.event("SCOOP state=" + state + " cmd=" + (ready ? cmd : "unarmed"));
        }
        monitor.logSample("Flower/" + state, false, intake, belt);
        if (monitor.reportDue()) {
            telemetry.addData("Flower", state);
            telemetry.addLine(ready ? "Hold X lower | Y shake | A pollen pickup | B stop"
                    : "Hold RB to deploy | LB only if arm already extended");
            if (ready) {
                telemetry.addLine("Left/right +/-0.005 | trigger + tap 0.025 | down logs");
                telemetry.addLine("Manual range only. Stop before binding.");
                telemetry.addData("Command / limits", "%.4f  [%.4f to %.4f]", cmd,
                        FlowerJog.MIN, FlowerJog.MAX);
                if (!Double.isNaN(jog.lastMark)) telemetry.addData("Last mark", "%.4f", jog.lastMark);
            } else telemetry.addLine("Servo disabled until arm deployment");
            telemetry.addData("Intake / belt", "%.0f%% / %.0f%%", 100*intake, 100*belt);
            telemetry.addData("Passes", "%d/4 | unload then D-pad up resets", monitor.completedPasses());
            monitor.showReadings();
            telemetry.update();
        }
    }

    private void stopMotors() {
        robot.intakeMot.setPower(0);
        robot.conveyorMot.setPower(0);
        robot.pollenShootingMot.setPower(0);
        robot.nectarShootingMot.setPower(0);
        if (ready) robot.flowerIntake.setPosition(MechController.FLOWER_REST);
    }

    @Override public void stop() {
        try {
            if (robot != null) {
                stopMotors();
                if (ready) robot.conveyorNectar.setPosition(MechController.bedNectarPos(true));
            }
        } finally { if (monitor != null) monitor.restore(); }
    }
}
