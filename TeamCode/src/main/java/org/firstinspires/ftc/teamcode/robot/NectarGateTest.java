package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/** Isolate the sorting servo and L/R detection. No motors or bed servos are mapped. */
@TeleOp(name = "Nectar Gate Test", group = "calibration")
public class NectarGateTest extends OpMode {
    private final NectarGate gate = new NectarGate();
    private Servo servo;
    private IntakeSensorMonitor monitor;
    private boolean automatic, prevA, prevY, prevLeft, prevRight;
    private int pulses;
    private boolean wasOpen;

    @Override public void init() {
        servo = hardwareMap.get(Servo.class, "gatePollen");
        RobotHardware.widen(servo);
        servo.setPosition(MechController.pollenGatePosition);
        monitor = new IntakeSensorMonitor(hardwareMap.get(RevColorSensorV3.class, "sensorIntakeL"),
                hardwareMap.get(RevColorSensorV3.class, "sensorIntakeR"), telemetry);
        monitor.benchLog.start("NectarGateTest");
        monitor.configure();
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Clear gate linkage. START then tap A for one pulse. No motors.");
    }

    @Override public void start() {
        prevA = gamepad1.a;
        prevY = gamepad1.y;
    }

    @Override public void loop() {
        monitor.benchLog.controls(gamepad1, null);
        boolean a = gamepad1.a, y = gamepad1.y;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        if (gamepad1.b) {
            automatic = false;
            gate.reset();
            servo.setPosition(MechController.pollenGatePosition);
        } else if (y && !prevY) {
            automatic = !automatic && monitor.ready();
            gate.reset();
            monitor.reset();
        } else if (left && !prevLeft || right && !prevRight) {
            MechController.pollenGateTimer = Math.max(0, Math.min(15000,
                    MechController.pollenGateTimer + (right ? 50 : -50)));
        }
        monitor.sample(automatic, 0);
        long now = System.nanoTime() / 1000000L;
        if (automatic) {
            gate.observe(monitor.inZone(), monitor.nectarInZone(), now, MechController.pollenGateTimer);
        } else if (!gamepad1.b && !y) {
            gate.observe(a, a && !prevA, now, MechController.pollenGateTimer);
        }
        prevA = a;
        prevY = y;
        prevLeft = left;
        prevRight = right;
        boolean open = gate.open(now);
        if (open && !wasOpen) pulses++;
        wasOpen = open;
        double command = open ? MechController.pollenRestPosition : MechController.pollenGatePosition;
        servo.setPosition(command);
        monitor.logSample(automatic ? "GateAuto" : "GateManual", open, 0, 0);
        telemetry.addData("Mode", automatic ? "AUTO red or blue" : "MANUAL");
        telemetry.addData("gatePollen command", "%s %.4f | pulses %d", open ? "OPEN" : "CLOSED", command, pulses);
        telemetry.addData("Hold", "%d ms | D-pad left/right 50 ms", MechController.pollenGateTimer);
        telemetry.addLine("A manual pulse | Y toggle auto | B close + manual");
        monitor.showReadings();
    }

    @Override public void stop() {
        if (servo != null) servo.setPosition(MechController.pollenGatePosition);
        if (monitor != null) monitor.restore();
    }
}
