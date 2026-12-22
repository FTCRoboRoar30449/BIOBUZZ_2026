package org.firstinspires.ftc.teamcode.robot.intake;

import android.graphics.Color;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Intake roller and color-controlled routing gate. The arm must already be deployed. */
public final class IntakeRoller {
    public enum Alliance { RED, BLUE, BENCH }

    private final Alliance alliance;
    private final Servo gateServo;
    private final NectarGate gate = new NectarGate();
    private final DcMotor motor;
    private final RevColorSensorV3 left, right;
    private final IntakeCycle cycle = new IntakeCycle();
    private Reading a, b;

    public IntakeRoller(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        motor = hardwareMap.get(DcMotor.class, "intakeMot");
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        // E3 is the turret encoder. Do not reset it.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        left = hardwareMap.get(RevColorSensorV3.class, "sensorIntakeL");
        right = hardwareMap.get(RevColorSensorV3.class, "sensorIntakeR");
        gateServo = hardwareMap.get(Servo.class, "gatePollen");
        if (gateServo instanceof ServoImplEx) {
            ((ServoImplEx) gateServo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        gateServo.setPosition(NectarGate.CLOSED);
    }

    public void stop() {
        motor.setPower(0);
        cycle.reset();
        gate.reset();
        gateServo.setPosition(NectarGate.CLOSED);
    }

    public String run() {
        sample(true, IntakeCycle.POWER_PERCENT, IntakeCycle.TRIGGER_MM, IntakeCycle.CLEAR_MM, false);
        return state();
    }

    public String state() {
        return !cycle.waiting() ? "RUNNING" :
                cycle.active() ? "WAITING FOR COLOR" : "UNREAD - RELEASE RB";
    }

    public Reading left() { return a; }
    public Reading right() { return b; }
    public boolean leftArmed() { return cycle.leftArmed(); }
    public boolean rightArmed() { return cycle.rightArmed(); }

    public void sample(boolean held, int percent, int trigger, int clear, boolean diagnostics) {
        if (!held) stop();
        double l = left.getDistance(DistanceUnit.MM);
        double r = right.getDistance(DistanceUnit.MM);
        if (held) {
            cycle.distances(l, r, trigger, clear);
            motor.setPower(cycle.waiting() ? 0 : percent / 100.0);
        }
        boolean nectar = false;
        if (diagnostics || (cycle.waiting() && cycle.active())) {
            double detect = cycle.active() ? cycle.detect() : trigger;
            a = new Reading(l, left.red(), left.green(), left.blue(), detect);
            b = new Reading(r, right.red(), right.green(), right.blue(), detect);
            // Match Robot Setup: when both sides classify, use the closer one.
            Reading ball = cycle.leftArmed() && a.classified() ? a : null;
            if (cycle.rightArmed() && b.classified() && (ball == null || r < l)) ball = b;
            if (ball != null && cycle.waiting()) {
                nectar = ("RED NECTAR".equals(ball.color) && alliance != Alliance.BLUE)
                        || ("BLUE NECTAR".equals(ball.color) && alliance != Alliance.RED);
                cycle.recognize();
            }
        }
        if (held) {
            long now = System.nanoTime() / 1_000_000L;
            gate.observe(cycle.active(), nectar, now, NectarGate.DEFAULT_HOLD_MS);
            gateServo.setPosition(gate.open(now) ? NectarGate.OPEN : NectarGate.CLOSED);
        }
    }

    public String gateState() {
        return gate.open(System.nanoTime() / 1_000_000L) ? "OPEN - NECTAR" : "CLOSED - POLLEN";
    }

    public boolean waiting() { return cycle.waiting(); }

    public static final class Reading {
        public final double mm;
        final int r, g, b;
        final float[] hsv = new float[3];
        final String color;

        public boolean classified() {
            return !"UNKNOWN".equals(color) && !"FAR".equals(color) && !"INVALID".equals(color);
        }

        Reading(double distance, int r, int g, int b, double detect) {
            mm = distance;
            this.r = r;
            this.g = g;
            this.b = b;
            int peak = Math.max(r, Math.max(g, b));
            // Match the V1 normalized RGB calibration, independent of Robot Setup edits.
            if (peak > 0) Color.RGBToHSV(r * 255 / peak, g * 255 / peak, b * 255 / peak, hsv);
            color = !valid(mm) ? "INVALID" : mm >= detect ? "FAR" : classify(hsv[0], hsv[1]);
        }

        public static boolean valid(double mm) {
            return IntakeCycle.valid(mm);
        }

        static String classify(float h, float s) {
            if (h >= 80 && h <= 110 && s >= .50f) return "POLLEN";
            if (h >= 15 && h <= 35 && s >= .45f) return "RED NECTAR";
            if (h >= 215 && h <= 240 && s >= .60f) return "BLUE NECTAR";
            return "UNKNOWN";
        }

        public String summary() {
            if (!valid(mm)) return "INVALID distance";
            return String.format(Locale.US, "%.1f mm %s | RGB %d/%d/%d | HSV %.0f/%.2f/%.2f",
                    mm, color, r, g, b, hsv[0], hsv[1], hsv[2]);
        }
    }

}
