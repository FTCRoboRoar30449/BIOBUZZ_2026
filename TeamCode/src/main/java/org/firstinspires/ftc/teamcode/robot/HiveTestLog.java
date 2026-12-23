package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Log commands and sampled voltage. Feed does not imply a score. */
final class HiveTestLog {
    private final BenchLog log;
    private final VoltageSensor sensor;
    private int lane, attempt;
    private boolean wasFeeding;
    private double startV, feedV, minV;
    private long nextFrame, nextCurrent;
    private boolean active;
    private String previousReason = "";
    private double latestV;

    private boolean previousQuiet;
    boolean frameDue(long now, boolean shooting, String reason, boolean quiet) {
        if (!shooting && !active) return false;
        boolean changed = shooting != active || quiet != previousQuiet || !reason.equals(previousReason);
        previousQuiet = quiet;
        active = shooting;
        previousReason = reason;
        if (!changed && now < nextFrame) return false;
        nextFrame = now + (quiet ? 2000 : 75);
        return true;
    }

    boolean currentDue(long now) {
        if (now < nextCurrent) return false;
        nextCurrent = now + 250;
        return true;
    }

    void frame(String data) {
        log.trace("HIVE_TRACE attempt=" + (lane == 0 ? 0 : attempt) + " V=" + (lane == 0 ? voltage() : latestV) + " " + data);
    }

    HiveTestLog(BenchLog log, VoltageSensor sensor) {
        this.log = log;
        this.sensor = sensor;
    }

    private double voltage() {
        if (sensor != null) {
            try {
                double v = sensor.getVoltage();
                if (Double.isFinite(v) && v > 0) return v;
            } catch (RuntimeException ignored) { /* Logging must not control feed. */ }
        }
        return Double.NaN;
    }

    void sample(ShotPlanner.FirePlan plan, double x, double y, double yaw, boolean tuned,
                boolean feeding, double command, double encoder, double pRpm, double nRpm) {
        int next = plan == null ? 0 : (plan.pollen.valid ? 1 : 0) | (plan.nectar.valid ? 2 : 0);
        if (lane != next) finish();
        if (next == 0) {
            latestV = Double.NaN;
            return;
        }
        double v = latestV = voltage();
        if (lane != 0 && Double.isFinite(v) && (!Double.isFinite(minV) || v < minV))
            log.trace("HIVE_LOW attempt=" + attempt + " V=" + v + " enc=" + encoder + " rpm=" + pRpm + "/" + nRpm);
        boolean first = lane == 0;
        if (first) {
            lane = next;
            attempt++;
            startV = minV = v;
            feedV = Double.NaN;
        }
        if (Double.isFinite(v) && (!Double.isFinite(minV) || v < minV)) minV = v;
        if (first || (feeding && !wasFeeding)) {
            if (feeding && Double.isNaN(feedV)) feedV = v;
            log.event("HIVE " + attempt + (feeding ? " FEED" : " START") + " tuned=" + tuned
                    + " pose=" + x + "/" + y + "/" + yaw + " volts=" + v
                    + " turretCmd=" + command + " encoder=" + encoder
                    + " measuredRPM=" + pRpm + "/" + nRpm
                    + " P=" + settings(plan.pollen) + " N=" + settings(plan.nectar));
        }
        wasFeeding = feeding;
    }

    private String settings(ShotPlanner.Shot s) {
        return s.valid ? s.rpm + "/" + s.hoodDeg + "/" + s.turretDeg : "-";
    }

    void finish() {
        if (lane == 0) return;
        log.event("HIVE " + attempt + " END volts_start=" + startV + " volts_feed=" + feedV
                + " volts_min=" + minV);
        lane = 0;
        wasFeeding = false;
    }
}
