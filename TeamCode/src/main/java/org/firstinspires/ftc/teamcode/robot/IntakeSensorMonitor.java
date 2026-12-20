package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Color;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Shared L/R sampling and pass history for both intake diagnostics. */
final class IntakeSensorMonitor {
    private final Probe left, right;
    private final Telemetry telemetry;
    private long enteredNs, reportNs;
    private int polls;
    int pollen, red, blue, unknown;
    private final int[] votes = new int[4];
    private String last = "No completed pass";
    private long unknownExitNs;
    private String late = "No unknown pass";
    private final Zone pair = new Zone();
    final BenchLog benchLog = new BenchLog();

    void logSample(String mode, boolean gate, double intake, double belt) {
        if (benchLog.due(mode, gate, pair.inside, pollen, red + blue, left.gatedType, right.gatedType)) {
            benchLog.write("mm=" + left.mm + "/" + right.mm + " exits=" + pair.exits
                    + " unknown=" + unknown + " red=" + red + " blue=" + blue
                    + " rgbL=" + left.r + "/" + left.g + "/" + left.b
                    + " rgbR=" + right.r + "/" + right.g + "/" + right.b
                    + " loopMs=" + dt + " intake=" + intake + " belt=" + belt);
        }
    }
    private int samples;
    private long lastSampleNs;
    private double worstMs;
    private int profile;
    private final StringBuilder order = new StringBuilder();
    private static final String[] PROFILES = {
            "1  Range 25 ms / RGB exposure 25 ms",
            "2  Range 6.25 ms / RGB exposure 25 ms",
            "3  Range 6.25 ms / RGB exposure 3.125 ms",
            "4  Range 25 ms / RGB exposure 3.125 ms"
    };

    private boolean previousLeft, previousRight;
    private String profileNote = "D-pad left/right or LB/RB";

    boolean profileInput(com.qualcomm.robotcore.hardware.Gamepad pad, boolean idle) {
        boolean left = pad.dpad_left || pad.left_bumper;
        boolean right = pad.dpad_right || pad.right_bumper;
        boolean pressed = (left && !previousLeft) || (right && !previousRight);
        previousLeft = left;
        previousRight = right;
        if (!pressed || left == right) return false;
        if (!idle || pad.a || pad.y || pad.b) {
            profileNote = "Blocked: stop with B, release buttons, retry";
            return false;
        }
        profile = Math.floorMod(profile + (right ? 1 : -1), PROFILES.length);
        configure();
        reset();
        profileNote = ready() ? "Applied and reset" : "Readback failed - try another profile";
        return true;
    }


    IntakeSensorMonitor(RevColorSensorV3 l, RevColorSensorV3 r, Telemetry telemetry) {
        this.telemetry = telemetry;
        left = new Probe(l);
        right = new Probe(r);
    }

    void configure() {
        left.configure();
        right.configure();
        benchLog.event("SENSORS profile=" + (profile + 1) + " ready=" + ready());
    }

    boolean ready() { return left.ok && right.ok; }

    int completedPasses() { return pair.exits; }
    boolean inZone() { return pair.inside; }
    boolean approaching(double mm) {
        return (left.mm >= 0 && left.mm <= mm) || (right.mm >= 0 && right.mm <= mm);
    }
    boolean bothClear() { return left.clear && right.clear; }

    void restore() {
        benchLog.close();
        try { left.restore(); } finally { right.restore(); }
    }

    void reset() {
        benchLog.event("RESET");
        left.reset();
        right.reset();
        pair.reset();
        order.setLength(0);
        pollen = red = blue = unknown = polls = 0;
        last = "No completed pass";
        unknownExitNs = 0;
        late = "No unknown pass";
        reportNs = 0;
        samples = 0;
        lastSampleNs = 0;
        worstMs = 0;
    }


    void sample(boolean counting, double power) {
        double gate = IntakeIndexerDiagnostic.DISTANCE_ENTER_MM;
        double clear = IntakeIndexerDiagnostic.DISTANCE_CLEAR_MM;
        // Sample continuously. Limit only the display work below.
        left.readDistance();
        right.readDistance();
        long now = System.nanoTime();
        left.readColor(gate, clear);
        right.readColor(gate, clear);
        boolean wasInside = pair.inside;
        if (counting) pair.update(left.near || right.near, left.clear && right.clear);
        else pair.inside = false;
        if (!wasInside && pair.inside) {
            if (unknownExitNs != 0) late = "Window ended at next entry";
            unknownExitNs = 0;
            left.beginPass();
            right.beginPass();
            enteredNs = now;
            polls = 0;
            java.util.Arrays.fill(votes, 0);
            entryPower = power;
        }
        if (pair.inside) {
            polls++;
            left.capture();
            right.capture();
            votes[left.gatedType]++;
            votes[right.gatedType]++;
        } else if (counting && wasInside) {
            finishPass(now);
        }
        // Diagnostic only. A match after exit might also be the background.
        if (unknownExitNs != 0) {
            long delayMs = (now - unknownExitNs) / 1000000L;
            if (delayMs > 50) {
                late = "No match within 50 ms";
                unknownExitNs = 0;
            } else if (left.rawType != 0 || right.rawType != 0) {
                late = "+" + delayMs + " ms L " + VisionController.colorName(left.rawType)
                        + " R " + VisionController.colorName(right.rawType);
                unknownExitNs = 0;
            }
        }
        dt = lastSampleNs == 0 ? 0 : (now - lastSampleNs) / 1e6;
        lastSampleNs = now;
        worstMs = Math.max(worstMs, dt);
        samples++;

    }

    private double dt;
    boolean reportDue() {
        if (lastSampleNs - reportNs < 50000000L && reportNs != 0) return false;
        reportNs = lastSampleNs;
        return true;
    }

    void report(double power) {
        double gate = IntakeIndexerDiagnostic.DISTANCE_ENTER_MM;
        double clear = IntakeIndexerDiagnostic.DISTANCE_CLEAR_MM;
        telemetry.addData("Yellow / red / blue / unknown", "%d / %d / %d / %d", pollen, red, blue, unknown);
        telemetry.addData("Last pass", last);
        telemetry.addData("After last unknown", late);
        telemetry.addData("Samples / ms / worst", "%d / %.1f / %.1f", samples, dt, worstMs);
        telemetry.addData("Pair", "%s | entries %d | exits %d",
                pair.inside ? "IN ZONE" : "CLEAR", pair.entries, pair.exits);
        telemetry.addData("Entry / exit mm", "%.1f / %.1f", gate, clear);
        if (clear <= gate) telemetry.addLine("Set exit above entry in Dashboard.");
        left.report("L");
        right.report("R");
        telemetry.addData("pair_exits", pair.exits);
        telemetry.addData("intake_power", power);
        telemetry.addData("unknown_passes", unknown);

    }

    void showColors() {
        telemetry.addData("Profile", PROFILES[profile]);
        telemetry.addData("Selection", profileNote);
        showReadings();
    }

    void showReadings() {
        telemetry.addData("Verified L/R", "%s / %s", left.ok, right.ok);
        if (!ready()) telemetry.addLine("Sensor setup failed. Intake disabled.");
        telemetry.addData("Exits / unknown / order", "%d / %d / %s", pair.exits, unknown, order.toString());
        telemetry.addData("Gate L / R", "%s / %s", left.state(), right.state());
        telemetry.addData("Closest L / R", "%s | %s", left.passReading(), right.passReading());
        left.live("L");
        right.live("R");
    }

    private double entryPower;

    private int winningType() {
        int type = 0, best = 0;
        for (int i = 1; i <= 3; i++) {
            if (votes[i] > best) {
                best = votes[i];
                type = i;
            } else if (votes[i] == best) {
                type = 0;
            }
        }
        return type;
    }

    boolean nectarInZone() {
        return pair.inside && winningType() >= 2;
    }

    String currentColor() {
        if (!pair.inside) return "CLEAR";
        int type = winningType();
        return type == 0 ? "UNKNOWN" : VisionController.colorName(type);
    }

    String lastPass() { return last; }

    private void finishPass(long now) {
        int type = winningType();
        if (order.length() >= 16) order.deleteCharAt(0);
        order.append("?YRB".charAt(type));
        if (type == 1) pollen++;
        else if (type == 2) red++;
        else if (type == 3) blue++;
        else {
            unknown++;
            unknownExitNs = now;
            late = "Watching for delayed color";
        }
        last = String.format(java.util.Locale.US, "%.0f%% | %.0f ms | %d polls | %s",
                entryPower * 100, (now - enteredNs) / 1e6, polls,
                type == 0 ? "UNKNOWN" : VisionController.colorName(type));
        benchLog.event("PASS color=" + (type == 0 ? "UNKNOWN" : VisionController.colorName(type))
                + " durationMs=" + (now - enteredNs) / 1000000L + " polls=" + polls + " order=" + order);
    }

    // Track separate sensor crossings and the combined zone. Never add L and R.
    private static class Zone {
        boolean inside;
        int entries, exits;

        void update(boolean near, boolean clear) {
            if (!inside && near) {
                inside = true;
                entries++;
            } else if (inside && clear) {
                inside = false;
                exits++;
            }
        }

        void reset() {
            inside = false;
            entries = exits = 0;
        }
    }

    private class Probe extends Zone {
        final RevColorSensorV3 sensor;
        final float[] hsv = new float[3];
        double mm, closest = Double.POSITIVE_INFINITY;
        boolean near, clear;
        int r, g, b, rawType, gatedType, closestType, invalid;
        float closestHue;

        final BroadcomColorSensor.Parameters original;
        boolean ok;

        Probe(RevColorSensorV3 sensor) {
            this.sensor = sensor;
            original = sensor.getParameters().clone();
        }

        void configure() {
            ok = false;
            BroadcomColorSensor.Parameters fast = original.clone();
            fast.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
            fast.proximityMeasRate = profile == 1 || profile == 2
                    ? BroadcomColorSensor.PSMeasurementRate.R6_25ms
                    : BroadcomColorSensor.PSMeasurementRate.R25ms;
            if (!sensor.initialize(fast)) return;
            // SDK resolution is static. Set this device only, preserving a 25 ms RGB period.
            BroadcomColorSensor.LSResolution res = profile >= 2
                    ? BroadcomColorSensor.LSResolution.R13BIT : BroadcomColorSensor.LSResolution.R16BIT;
            int light = (res.bVal << 4) | fast.lightSensorMeasRate.bVal;
            sensor.write8(BroadcomColorSensor.Register.LS_MEAS_RATE, (byte) light);
            ok = (sensor.read8(BroadcomColorSensor.Register.LS_MEAS_RATE) & 0x77) == light
                    && (sensor.read8(BroadcomColorSensor.Register.PS_MEAS_RATE) & 7)
                    == fast.proximityMeasRate.bVal;
        }

        void restore() { sensor.initialize(original); }

        void readDistance() { mm = sensor.getDistance(DistanceUnit.MM); }

        void readColor(double gate, double exit) {
            boolean valid = Double.isFinite(mm) && mm >= 0;
            if (!valid) invalid++;
            near = valid && mm < gate;
            clear = valid && mm >= exit;
            if (near && !inside) peak = 0;
            update(near, clear);

            // Read the RGB block together, bypassing cached SDK color values.
            // Match FTC Hardware 12 BroadcomColorSensorImpl channel order and scaling.
            byte[] data = sensor.read(BroadcomColorSensor.Register.LS_DATA_GREEN, 9);
            int green = channel(data, 0);
            int blue = Math.min(65535, (int) (1.55 * channel(data, 3)));
            int red = Math.min(65535, (int) (1.07 * channel(data, 6)));
            if (r != red || g != green || b != blue) changes++;
            r = red;
            g = green;
            b = blue;
            // Same normalization and thresholds as VisionController.readColorAt.
            int max = Math.max(r, Math.max(g, b));
            if (max > 0) {
                Color.RGBToHSV(r * 255 / max, g * 255 / max, b * 255 / max, hsv);
                rawType = VisionController.classify(hsv[0], hsv[1], hsv[2]);
            } else {
                hsv[0] = -1;
                hsv[1] = hsv[2] = 0;
                rawType = 0;
            }
            gatedType = near && r + g + b >= VisionController.MIN_LEVEL ? rawType : 0;
            if (near && r + g + b > peak) {
                peak = r + g + b;
                peakHue = hsv[0];
                peakSat = hsv[1];
                peakR = r;
                peakG = g;
                peakB = b;
                peakType = gatedType;
            }
            if (valid && mm < closest) {
                closest = mm;
                closestType = gatedType;
                closestHue = hsv[0];
            }
        }

        int changes, peak, peakType;
        float peakHue, peakSat;
        int peakR, peakG, peakB;

        int channel(byte[] data, int index) {
            return (data[index] & 255) | ((data[index + 1] & 255) << 8);
        }

        String state() {
            if (!Double.isFinite(mm) || mm < 0) return "INVALID";
            return near ? "NEAR" : clear ? "CLEAR" : "BETWEEN";
        }

        private double passMm = Double.POSITIVE_INFINITY;
        private float passH, passS;
        private int passType, passLevel;

        void beginPass() { passMm = Double.POSITIVE_INFINITY; }

        void capture() {
            if (!near || mm >= passMm) return;
            passMm = mm;
            passH = hsv[0];
            passS = hsv[1];
            passType = gatedType;
            passLevel = r + g + b;
        }

        String passReading() {
            if (!Double.isFinite(passMm)) return "no entry";
            String label = passLevel == 0 ? "dark" : passLevel < VisionController.MIN_LEVEL
                    ? "dim" : passType == 0 ? "HSV miss" : VisionController.colorName(passType);
            return String.format(java.util.Locale.US, "%.1fmm H%.1f S%.2f %s", passMm, passH, passS, label);
        }

        void live(String side) {
            telemetry.addData(side + " RGB", "%d %d %d | changes %d", r, g, b, changes);
            telemetry.addData(side + " live", "%.0fmm H%.0f S%.2f %s", mm, hsv[0], hsv[1],
                    VisionController.colorName(rawType));
            if (peak > 0) telemetry.addData(side + " last peak", "%d %d %d H%.1f S%.2f %s",
                    peakR, peakG, peakB, peakHue, peakSat, VisionController.colorName(peakType));
        }

        @Override void reset() {
            super.reset();
            beginPass();
            closest = Double.POSITIVE_INFINITY;
            invalid = changes = peak = 0;
        }

        void report(String side) {
            telemetry.addData(side + " mm", mm);
            telemetry.addData(side + " raw / gated", "%s / %s",
                    VisionController.colorName(rawType), VisionController.colorName(gatedType));
            telemetry.addData(side + " entries / invalid", "%d / %d", entries, invalid);
            if (Double.isFinite(closest)) {
                telemetry.addData(side + " closest", "%.1f mm | H %.1f | %s",
                        closest, closestHue, VisionController.colorName(closestType));
            }
            telemetry.addData(side + "_hue", hsv[0]);
            telemetry.addData(side + "_level", r + g + b);
        }
    }
}
