package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Intake only. Compare distance crossings with color matches at each power. */
@TeleOp(name = "Intake LR Sensor Test", group = "calibration")
public class IntakeLRSensorTest extends OpMode {
    private IntakeSensorMonitor monitor;
    private boolean previousX;
    private DcMotor intake;
    private int powerPercent = 20;
    private boolean armed, previousUp, previousDown;
    private double power;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intakeMot");
        intake.setPower(0);
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        monitor = new IntakeSensorMonitor(hardwareMap.get(RevColorSensorV3.class, "sensorIntakeL"),
                hardwareMap.get(RevColorSensorV3.class, "sensorIntakeR"), telemetry);
        monitor.benchLog.start("IntakeLRSensorTest");
        monitor.configure();
    }

    @Override public void init_loop() { sample(); }
    @Override public void start() { monitor.reset(); }
    @Override public void loop() {
        monitor.benchLog.controls(gamepad1, null);
        if (!gamepad1.a) armed = true;
        if (gamepad1.b) armed = false;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        if (!gamepad1.a && !gamepad1.b) {
            if (up && !previousUp) powerPercent = Math.min(100, powerPercent + 5);
            if (down && !previousDown) powerPercent = Math.max(0, powerPercent - 5);
        }
        previousUp = up;
        previousDown = down;
        power = armed && gamepad1.a && monitor.ready() ? powerPercent / 100.0 : 0;
        intake.setPower(power);
        sample();
    }

    @Override public void stop() {
        if (intake != null) intake.setPower(0);
        if (monitor != null) monitor.restore();
    }

    private void sample() {
        boolean x = gamepad1.x;
        if (x && !previousX && power == 0) monitor.reset();
        previousX = x;

        monitor.profileInput(gamepad1, power == 0);
        monitor.sample(true, power);
        monitor.logSample("LR", false, power, 0);
        if (!monitor.reportDue()) return;
        telemetry.addLine("LR ONLY v2 | For shooting select Intake Indexer Strategy Test");
        monitor.showColors();
        telemetry.addData("Intake", "set %d%% | running %.0f%%", powerPercent, power * 100);
        telemetry.addLine("Hold A to run | release or B to stop | D-pad up/down 5% | X reset");
        monitor.report(power);
        telemetry.update();
    }
}
