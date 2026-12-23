package org.firstinspires.ftc.teamcode.calibration;

import android.util.AtomicFile;
import android.util.Log;
import com.pedropathing.math.Pose;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner;
import org.firstinspires.ftc.teamcode.calibration.ShotRoute.Result;

/** One row per request. Replace the pending result in place, even after a save retry. */
final class ShotLog {
    private static final String HEADER = "session,attempt,request_ms,alliance,side,station,ball,"
            + "start_x,start_y,start_deg,goal_x,goal_y,goal_deg,x,y,heading,range_in,hood,rpm,turret,"
            + "feed_x,feed_y,feed_deg,turret_meas,rpm_feed,rpm_min,volts_start,volts_feed,volts_min,"
            + "to_feed_ms,feed_ms,layout,hive_x,hive_y,turret_before,"
            + "aim_mode,model_hood,model_turret,hood_delta,turret_delta,"
            + "model_rpm,rpm_delta,ll_age_ms,ll_latency_ms,ll_tags,turret_positive,frame_dir,lash_dir,turret_error,preload_count,volley_hits,result";
    private static final File ROOT = new File(AppUtil.FIRST_FOLDER, "ShotRoute");
    private final long session = nextSession(ROOT, System.currentTimeMillis());
    private final ArrayList<String> rows = new ArrayList<>();
    private final ArrayList<ShotPlanner.Ball> lanes = new ArrayList<>();
    private ShotPlanner.Ball activeLane;
    final File file = new File(ROOT, "Route-" + session + ".csv");
    File laneFile(ShotPlanner.Ball lane) { return new File(ROOT, lane + "-" + session + ".csv"); }
    // The Hub can reboot at the Unix epoch. Include orphaned image directories in the scan.
    static long nextSession(File root, long clock) {
        long next = Math.max(1, clock);
        String[] names = root.list();
        if (names != null) for (String name : names) {
            if (!name.startsWith("Route-") && !name.startsWith("Check-")) continue;
            int end = name.indexOf('.');
            try {
                long id = Long.parseLong(name.substring(6, end < 0 ? name.length() : end));
                if (id >= next && id < Long.MAX_VALUE) next = id + 1;
            } catch (NumberFormatException ignored) { }
        }
        return next;
    }
    private String plan;
    private long start, feed;
    private String atFeed;
    private String geometry, feedback;
    private String frameDir, camera = ",,";
    private double commanded;
    private int preloadCount;
    private boolean trackRecovery;
    private double lowRpm, voltsStart, voltsFeed, lowVolts;
    private boolean dirty;
    String error;

    // Driver observations only. Wheel dips cannot establish whether a ball scored.
    private int pollenHits, nectarHits, lastHits = -1;
    private String ungradedRow;
    private Result feedResult;

    int hits(ShotPlanner.Ball lane) { return lane == ShotPlanner.Ball.POLLEN ? pollenHits : nectarHits; }
    int lastHits() { return lastHits; }
    boolean canScore(ShotPlanner.Ball lane) { return ungradedRow != null && activeLane == lane; }
    void closeScore() { ungradedRow = null; }
    int scoreLimit() { return activeLane == ShotPlanner.Ball.NECTAR ? 3 : preloadCount; }

    void recordHits(ShotPlanner.Ball lane, boolean incomplete) {
        if (!canScore(lane) || error != null) return;
        int next = incomplete ? -1 : (Math.max(0, lastHits) + 1) % (scoreLimit() + 1);
        int change = Math.max(0, next) - Math.max(0, lastHits);
        if (lane == ShotPlanner.Ball.POLLEN) pollenHits += change;
        else nectarHits += change;
        lastHits = next;
        Result outcome = feedResult;
        if (outcome == Result.PENDING) {
            if (incomplete) outcome = Result.NO_FEED;
            else if (scoreLimit() == 1) outcome = next == 1 ? Result.HIT : Result.MISS;
            else outcome = Result.VOLLEY;
        }
        // Always edit the original row so corrections cannot append extra columns.
        String prefix = ungradedRow.substring(0, ungradedRow.lastIndexOf(','));
        rows.set(rows.size() - 1, prefix + (incomplete ? "" : Integer.toString(next)) + "," + outcome);
        dirty = true;
        save();
    }

    int count() { return rows.size(); }
    private final StringBuilder checks = new StringBuilder(
            "session,step,elapsed_ms,cmd_cw_deg,encoder_cw_deg,error_deg,raw_ticks,servo,aligned,"
                    + "ll_age_ms,ll_latency_ms,ll_tags\n");
    private boolean checksDirty;
    String checkError;

    void direction(int step, long elapsed, double cmd, double measured, int ticks,
                   double servo, boolean aligned) {
        String row = String.format(Locale.US, "%d,%d,%d,%.2f,%.3f,%.3f,%d,%.6f,%b",
                session, step, elapsed, cmd, measured, measured - cmd, ticks, servo, aligned) + "," + camera;
        camera = ",,";
        checks.append(row).append('\n');
        checksDirty = true;
        Log.i("ShotRoute", "D-pad " + row);
    }

    void saveChecks() {
        if (!checksDirty) return;
        AtomicFile output = new AtomicFile(new File(ROOT, "Check-" + session + ".csv"));
        FileOutputStream stream = null;
        try {
            if (!ROOT.isDirectory() && !ROOT.mkdirs()) throw new IOException("Cannot create ShotRoute");
            stream = output.startWrite();
            stream.write(checks.toString().getBytes(StandardCharsets.UTF_8));
            output.finishWrite(stream);
            checksDirty = false;
            checkError = null;
        } catch (IOException | SecurityException e) {
            if (stream != null) output.failWrite(stream);
            checkError = "D-pad log failed: " + e.getMessage();
            Log.e("ShotRoute", checkError, e);
        }
    }
    File frameFolder() { return new File(file.getParentFile(), frameDir); }

    private static String pose(Pose pose) {
        return String.format(Locale.US, "%.3f,%.3f,%.2f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    void begin(ShotRoute route, int station, ShotPlanner.Ball ball, Pose actual,
               ShotPlanner.Shot shot, long now, double voltage, double previousTurret, boolean capture,
               ShotPlanner.Shot base, boolean manual, int preloadCount) {
        this.preloadCount = preloadCount;
        ungradedRow = null;
        lastHits = -1;
        activeLane = ball;
        trackRecovery = preloadCount == 4 || (ball == ShotPlanner.Ball.NECTAR && preloadCount > 0);
        frameDir = capture ? "Route-" + session + "/" + ball + "/shot-" + (count() + 1) : "";
        camera = ",,";
        geometry = String.format(Locale.US, "%s,%.3f,%.3f,%.2f,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
                route.guided ? "RED_DRIVE" : route.fixed ? "FIXED" : route.practice ? "TEN_MATS" : "FIELD",
                route.targetX, route.targetY, previousTurret,
                manual ? "MANUAL" : "AUTO", base.hoodDeg, base.turretDeg,
                shot.hoodDeg - base.hoodDeg, shot.turretDeg - base.turretDeg,
                base.rpm, shot.rpm - base.rpm);
        feedback = ",";
        commanded = shot.turretDeg;
        plan = String.format(Locale.US, "%d,%d,%d,%s,%s,%d,%s,%s,%s,%s,%.3f,%.2f,%.2f,%.2f",
                session, count() + 1, System.currentTimeMillis(), route.alliance, route.side, route.stationNumber(station),
                ball, pose(route.start), pose(route.stops[station]), pose(actual), shot.rangeIn,
                shot.hoodDeg, shot.rpm, shot.turretDeg);
        start = now;
        feed = -1;
        atFeed = ",,,,";
        lowRpm = voltsFeed = Double.NaN;
        voltsStart = lowVolts = voltage;
    }

    void sample(long now, Pose here, boolean feeding, double rpm, double turret, double volts, int lashDir) {
        if (Double.isFinite(volts) && (Double.isNaN(lowVolts) || volts < lowVolts)) lowVolts = volts;
        if (feeding && feed < 0) {
            feed = now;
            atFeed = String.format(Locale.US, "%s,%.2f,%.1f", pose(here), turret, rpm);
            voltsFeed = volts;
            feedback = String.format(Locale.US, "%d,%.2f", lashDir, turret - commanded);
        }
        // The belt pauses on a wheel dip. Keep those samples in the RPM minimum.
        if ((feeding || (trackRecovery && feed >= 0)) && Double.isFinite(rpm)
                && (Double.isNaN(lowRpm) || rpm < lowRpm)) lowRpm = rpm;
    }

    boolean awaitingFeed() { return feed < 0; }

    void camera(long age, double latency, String tags) {
        camera = String.format(Locale.US, "%d,%.1f,%s", age, latency, tags);
    }

    void finish(long now, Result result) {
        lanes.add(activeLane);
        rows.add(String.format(Locale.US, "%s,%s,%.1f,%.3f,%.3f,%.3f,%d,%d,%s,%s,%s",
                plan, atFeed, lowRpm, voltsStart, voltsFeed, lowVolts,
                feed < 0 ? -1 : feed - start, feed < 0 ? -1 : now - feed,
                geometry + "," + camera + ",CW," + frameDir, feedback + "," + preloadCount + ",", result));
        if (preloadCount > 0 && feed >= 0 && (result == Result.PENDING || result == Result.TIMEOUT)) {
            ungradedRow = rows.get(rows.size() - 1);
            feedResult = result;
        }
        camera = ",,";
        dirty = true;
        save();
    }

    void grade(Result result, int hits) {
        int i = rows.size() - 1;
        String row = rows.get(i);
        if (result == Result.VOLLEY && (preloadCount != 4 || hits < 0 || hits > 4))
            throw new IllegalArgumentException("Invalid volley score");
        rows.set(i, row.substring(0, row.lastIndexOf(',')) +
                (result == Result.VOLLEY ? Integer.toString(hits) : "") + "," + result);
        dirty = true;
        save();
    }

    void save() {
        if (!dirty) return;
        try {
            File dir = file.getParentFile();
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
            writeRows(file, null);
            // Only the last attempt changes. A failed write blocks new trials until retry.
            ShotPlanner.Ball changed = lanes.get(lanes.size() - 1);
            writeRows(laneFile(changed), changed);
            dirty = false;
            error = null;
            Log.i("ShotRoute", rows.get(rows.size() - 1));
        } catch (IOException | SecurityException e) {
            error = "Save failed. Tap A to retry: " + e.getMessage();
            Log.e("ShotRoute", error, e);
        }
    }

    private void writeRows(File destination, ShotPlanner.Ball filter) throws IOException {
        AtomicFile output = new AtomicFile(destination);
        FileOutputStream stream = output.startWrite();
        try {
            stream.write((HEADER + "\n").getBytes(StandardCharsets.UTF_8));
            for (int i = 0; i < rows.size(); i++) {
                if (filter == null || lanes.get(i) == filter)
                    stream.write((rows.get(i) + "\n").getBytes(StandardCharsets.UTF_8));
            }
            output.finishWrite(stream);
        } catch (IOException | SecurityException e) {
            output.failWrite(stream);
            throw e;
        }
    }
}
