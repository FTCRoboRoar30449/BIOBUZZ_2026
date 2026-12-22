package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeCycle;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeRoller.Reading;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeRoller;

/** Stationary bench test of the match roller. */
@TeleOp(name = "Intake Tuner", group = "calibration")
public final class IntakeTuner extends OpMode {
    private IntakeRoller roller;
    private Settings settings;
    private Trial trial;
    private int selected;
    private boolean up, down, minus, plus, reset, defaults;

    static final class Settings {
        int cruise = IntakeCycle.POWER_PERCENT, trigger = IntakeCycle.TRIGGER_MM, clear = IntakeCycle.CLEAR_MM;

        void adjust(int row, int direction) {
            switch (row) {
                case 0: cruise = clamp(cruise + direction * 5, 5, 100); break;
                case 1: trigger = clamp(trigger + direction, 1, Math.min(100, clear - 1)); break;
                case 2: clear = clamp(clear + direction, trigger + 1, 150); break;
            }
        }

        private static int clamp(int value, int min, int max) {
            return Math.max(min, Math.min(max, value));
        }
    }

    static final class Pass {
        final long start;
        final int clear, detect;
        double minimum = Double.POSITIVE_INFINITY;
        long elapsed;
        boolean stopped;
        Reading closest;

        Pass(long now, Settings settings) {
            start = now;
            clear = settings.clear;
            detect = settings.trigger;
        }

        void observe(Reading sample) {
            if (!Reading.valid(sample.mm)) return;
            minimum = Math.min(minimum, sample.mm);
            if (sample.mm >= detect) return;
            // Prefer a classified sample over a closer unreadable one.
            if (closest == null || (sample.classified() && !closest.classified())
                    || (sample.classified() == closest.classified() && sample.mm < closest.mm)) {
                closest = sample;
            }
        }
    }

    static final class Trial {
        Pass active, last;
        boolean wasHeld;
        int events;

        void resetStats() {
            last = null;
            events = 0;
        }

        void record(long now, boolean held, IntakeRoller roller, Settings s) {
            if (held && !wasHeld) active = null;
            wasHeld = held;
            boolean leftArmed = roller.leftArmed(), rightArmed = roller.rightArmed();
            double l = roller.left().mm, r = roller.right().mm;
            if (active != null && ((!leftArmed && held) || (Reading.valid(l) && l >= active.clear))
                    && ((!rightArmed && held) || (Reading.valid(r) && r >= active.clear))) {
                active.elapsed = now - active.start;
                last = active;
                active = null;
            }
            if (active == null && (((!held || leftArmed) && Reading.valid(l) && l < s.trigger)
                    || ((!held || rightArmed) && Reading.valid(r) && r < s.trigger))) {
                active = new Pass(now, s);
            }
            if (held && active != null && !active.stopped) {
                active.stopped = true;
                events++;
            }
        }
    }

    @Override
    public void init() {
        roller = new IntakeRoller(hardwareMap, IntakeRoller.Alliance.BENCH);
        settings = new Settings();
        trial = new Trial();
        selected = 0;
        up = down = minus = plus = reset = defaults = false;
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Arm deployed. Hold RB to run. Release to stop.");
    }

    private void controls() {
        if (gamepad1.dpad_up && !up) selected = (selected + 2) % 3;
        if (gamepad1.dpad_down && !down) selected = (selected + 1) % 3;
        if (gamepad1.dpad_left && !minus) settings.adjust(selected, -1);
        if (gamepad1.dpad_right && !plus) settings.adjust(selected, 1);
        if (gamepad1.x && !reset) trial.resetStats();
        if (gamepad1.y && !defaults) settings = new Settings();
        up = gamepad1.dpad_up;
        down = gamepad1.dpad_down;
        minus = gamepad1.dpad_left;
        plus = gamepad1.dpad_right;
        reset = gamepad1.x;
        defaults = gamepad1.y;
    }

    @Override
    public void loop() {
        controls();
        boolean held = gamepad1.right_bumper;
        roller.sample(held, settings.cruise, settings.trigger, settings.clear, true);
        trial.record(System.nanoTime() / 1_000_000L, held, roller, settings);
        int power = held && !roller.waiting() ? settings.cruise : 0;
        Reading a = roller.left(), b = roller.right();
        if (trial.active != null) {
            if (!held || roller.leftArmed()) trial.active.observe(a);
            if (!held || roller.rightArmed()) trial.active.observe(b);
        }
        String state = held ? roller.state() : "STOPPED";
        telemetry.addData("RB", "%s | %s | command %d%%", held ? "HELD" : "UP", state, power);
        telemetry.addData("Gate (either Nectar)", roller.gateState());
        telemetry.addLine("D-pad up/down select, left/right edit | X stats reset | Y defaults");
        row(0, "Cruise", settings.cruise, "%");
        row(1, "Stop and detect below", settings.trigger, " mm");
        row(2, "Clear", settings.clear, " mm");
        telemetry.addData("Left", (held && !roller.leftArmed() ? "STARTUP - " : "") + a.summary());
        telemetry.addData("Right", (held && !roller.rightArmed() ? "STARTUP - " : "") + b.summary());
        telemetry.addData("Pass", "%s | Color stops %d", trial.active == null ? "READY" : "ACTIVE", trial.events);
        Pass last = trial.last;
        if (last != null) {
            telemetry.addData("Last pass", "min %.1f mm | %d ms | color stops %d",
                    last.minimum, last.elapsed, last.stopped ? 1 : 0);
            telemetry.addData("Last color", last.closest == null ? "UNKNOWN" : last.closest.summary());
        }
    }

    private void row(int index, String label, int value, String unit) {
        telemetry.addData((index == selected ? "> " : "  ") + label, value + unit);
    }

    @Override
    public void stop() {
        if (roller != null) roller.stop();
    }
}
