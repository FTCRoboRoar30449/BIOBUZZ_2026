package org.firstinspires.ftc.teamcode.robot;

import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** Single-producer practice journal. Only the writer thread accesses files during a run. */
final class AdaptivePracticeLog {
    private static final int MIB = 1024 * 1024;
    private static final String[] TABLES = {"telemetry", "inventory", "events", "volleys", "balls", "learning","intake","exit_evidence"};
    private static final String[] HEADERS = {
        "attempt,ms,phase,x_in,y_in,heading_deg,speed_ips,turn_dps,volts,"
            + "p_rpm,p_target_rpm,n_rpm,n_target_rpm,p_ticks,n_ticks,p_hood_deg,n_hood_deg,"
            + "p_aim_deg,n_aim_deg,turret_cmd_deg,turret_encoder_deg,belt_ticks,belt_power,"
            + "p_bed,n_bed,gate_open,p_inventory,n_inventory,p_dip_count,n_dip_count,p_drop_tps,n_drop_tps,"
            + "feed_mask,plan,aim_model,reason,session_ms,p_amps,n_amps,belt_amps,p_velocity_cmd_rpm,n_velocity_cmd_rpm",
        "session_ms,pollen,nectar,state,source",
        "session_ms,attempt,event,detail",
        "attempt,lane,status,reason,initial,estimated_launched,launched,scored,missed,remaining,unknown,"
            + "x_in,y_in,heading_deg,volts_start,volts_first_feed,volts_min,sag_v,rpm_first_feed,"
            + "rpm_min_feed,rpm_max_feed,feed_ms,elapsed_ms,dual_fed,revision",
        "attempt,lane,ordinal,outcome,x_in,y_in,heading_deg,range_in,base_rpm,target_rpm,base_hood,"
            + "hood_deg,base_turret,turret_deg,encoder_deg,volts_start,volts_feed,volts_min,"
            + "estimated_ms,rpm_before,rpm_min,recovery_ms,gap_ms,belt_ticks,timing_reliable,revision",
        "attempt,lane,revision,next_revision,applied,rpm_before,rpm_after,hood_before,hood_after,"
            + "turret_before,turret_after,delay_before,delay_after,confidence,voltage_rpm,reason",
        "session_ms,phase,entrance_l_mm,entrance_r_mm,color_l,color_r,vote,p_l_mm,p_r_mm,n_l_mm,n_r_mm,"
            + "bed_edges,roller_cmd,belt_cmd,gate_open,pollen,nectar,event,"
            + "p_bed_engaged_cmd,n_bed_engaged_cmd,p_power_cmd,n_power_cmd,belt_ticks,p_ticks,n_ticks,p_rpm,n_rpm,"
            + "belt_mode,belt_target_ticks,p_servo_cmd,n_servo_cmd,decision_ms",
        "session_ms,attempt,volley_ms,lane_mask,feed_mask,belt_ticks,belt_power,p_ticks,n_ticks,"
            + "p_rpm,n_rpm,p_target_rpm,n_target_rpm,p_l_mm,p_r_mm,n_l_mm,n_r_mm,volts,"
            + "p_exit_est,n_exit_est,p_inventory,n_inventory,p_bed_cmd,n_bed_cmd,read_ms,loop_avg_ms,loop_max_ms"
    };

    final String id;
    volatile boolean ready;
    volatile String error;
    volatile int savedAttempt;
    volatile boolean poseSaved;
    private volatile int segment;
    private volatile long freeMiB;
    private volatile boolean closing;
    private final long epochMs = System.currentTimeMillis();
    private final String mode;
    private final File dir;
    private final AdaptiveModelStore store;
    private final Thread writer;
    private final ArrayBlockingQueue<Entry> queue = new ArrayBlockingQueue<>(2048);

    private static final class Entry {
        final int table, attempt;
        final String value;
        final AdaptiveShotModel snapshot;
        Entry(int table, int attempt, String value) {
            this(table,attempt,value,null);
        }
        Entry(int table, int attempt, String value, AdaptiveShotModel snapshot) {
            this.table = table;
            this.attempt = attempt;
            this.value = value;
            this.snapshot = snapshot;
        }
    }

    AdaptivePracticeLog(File parent, String startJson, String mode) {
        id = "Session-" + epochMs;
        dir = new File(parent, id);
        this.mode = mode;
        store = new AdaptiveModelStore(parent);
        writer = new Thread(() -> {
            try { run(startJson); }
            catch (Exception e) { error = e.toString(); }
            finally { ready = false; }
        }, "AdaptivePractice-CSV");
        writer.setDaemon(true);
        writer.start();
    }

    File frameFolder(int attempt) { return new File(dir,"shot-"+attempt); }

    String status() {
        if (error != null) return "LOG ERROR " + error;
        if (!ready) return closing ? "Closed" : "Opening...";
        return id + " | part " + segment + " | saved #" + savedAttempt + " | " + freeMiB + " MiB free";
    }

    void row(String table, String csv) {
        for (int i = 0; i < TABLES.length; i++) {
            if (TABLES[i].equals(table)) {
                offer(new Entry(i, 0, csv));
                return;
            }
        }
        error = "Unknown table " + table;
    }

    void checkpoint(String change) {
        if (change!=null) offer(new Entry(-2,0,change));
    }

    // The producer learns on a fresh copy for every subsequent volley.
    void commitModel(int attempt, AdaptiveShotModel snapshot) {
        offer(new Entry(-1, attempt, null, snapshot));
    }

    private void offer(Entry item) {
        if (!closing && error == null && !queue.offer(item)) error = "Practice queue full";
    }

    void close() {
        closing = true;
        try { writer.join(1000); }
        catch (InterruptedException interrupted) { Thread.currentThread().interrupt(); }
        if (writer.isAlive()) error = "Writer still finishing. Check saved attempt.";
    }

    private void metadata(int attempt) throws IOException {
        AdaptiveModelStore.write(new File(dir, "metadata.json"), "{\"schema\":1,\"id\":\"" + id
                + "\",\"mode\":\"" + mode + "\",\"epochMs\":" + epochMs
                + ",\"alliance\":\"RED\",\"target\":\"AUDIENCE_SIDE\",\"savedAttempt\":" + attempt + "}");
    }

    private void storage(int minimumMiB) throws IOException {
        freeMiB = dir.getUsableSpace() / MIB;
        if (freeMiB < minimumMiB) throw new IOException("Low practice storage");
    }

    private void run(String accepted) throws IOException, InterruptedException {
        if (!"BASELINE".equals(mode) && !"PREVIOUS".equals(mode) && !"ADAPTIVE".equals(mode))
            throw new IOException("Unknown model mode " + mode);
        if (!dir.mkdirs()) throw new IOException("Cannot create " + id);
        storage(32);
        File end = new File(dir, "model-end.json");
        AdaptiveModelStore.write(new File(dir, "model-start.json"), accepted);
        AdaptiveModelStore.write(end, accepted);
        metadata(0);
        Csv[] files = new Csv[TABLES.length];
        try {
            for (int i = 0; i < files.length; i++) files[i] = new Csv(i);
            ready = true;
            long flushAt = 0;
            while ((!closing && error == null) || !queue.isEmpty()) {
                Entry entry = queue.poll(50, TimeUnit.MILLISECONDS);
                if (entry != null) {
                    if (entry.table == -2) {
                        AdaptiveModelStore.write(PracticePose.file(dir.getParentFile()),entry.value);
                        poseSaved=!PracticePose.INVALID.equals(entry.value);
                    } else if (entry.table >= 0) {
                        files[entry.table].append(entry.value);
                    } else {
                        if (entry.attempt <= savedAttempt) throw new IOException("Duplicate commit " + entry.attempt);
                        storage(16);
                        for (Csv f : files) f.sync();
                        String json=entry.snapshot.toJson();
                        AdaptiveModelStore.write(end, json);
                        if (!"BASELINE".equals(mode) && !accepted.equals(json)) store.publish(accepted, json);
                        metadata(entry.attempt);
                        accepted = json;
                        savedAttempt = entry.attempt;
                    }
                }
                long now = System.nanoTime() / 1000000L;
                if (now >= flushAt) {
                    for (Csv f : files) f.out.flush();
                    storage(16);
                    flushAt = now + 500;
                }
            }
        } finally {
            for (Csv f : files) if (f != null) {
                try { f.out.close(); } catch (IOException e) { error = e.toString(); }
            }
        }
    }

    private final class Csv {
        final int index;
        FileOutputStream stream;
        BufferedOutputStream out;
        long bytes;
        Csv(int index) throws IOException { this.index = index; open(); }
        void open() throws IOException {
            String name = index == 0 ? String.format(Locale.US, "telemetry-%03d.csv", ++segment)
                    : TABLES[index] + ".csv";
            stream = new FileOutputStream(new File(dir, name));
            out = new BufferedOutputStream(stream);
            byte[] header = (HEADERS[index] + "\n").getBytes(StandardCharsets.UTF_8);
            try {
                out.write(header);
                out.flush();
            } catch (IOException e) {
                out.close();
                throw e;
            }
            bytes = header.length;
        }
        void sync() throws IOException {
            out.flush();
            stream.getFD().sync();
        }
        void append(String csv) throws IOException {
            byte[] row = (csv.replace('\n',' ').replace('\r',' ') + "\n").getBytes(StandardCharsets.UTF_8);
            if (index == 0 && bytes + row.length > 16 * MIB) {
                sync();
                out.close();
                storage(16);
                open();
            }
            out.write(row);
            bytes += row.length;
        }
    }
}
