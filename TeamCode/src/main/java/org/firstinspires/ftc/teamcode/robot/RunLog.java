package org.firstinspires.ftc.teamcode.robot;

import java.io.*;
import java.util.Arrays;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** One writer per OpMode. Only the writer thread touches storage. */
final class RunLog {
    private static final int KEEP = 24, MIB = 1024 * 1024;
    private volatile int maxBytes = 4 * MIB, written;

    static int capacity(String mode, long freeBytes) {
        return "TeleopTuned_RED".equals(mode) && freeBytes >= 48L * MIB ? 16 * MIB : 4 * MIB;
    }

    String status() {
        if (error != null) return "Stopped: " + error;
        int pct = 100 * written / maxBytes;
        return pct + "% of " + maxBytes / MIB + " MiB" + (pct >= 90 ? " | restart after volley" : "")
                + (dropped > 0 ? " | dropped " + dropped : "");
    }
    private final ArrayBlockingQueue<String> queue = new ArrayBlockingQueue<>(512);
    private final long start = System.nanoTime();
    private final Thread worker;
    private volatile boolean closing;
    private volatile int dropped;
    volatile String error;

    RunLog(File dir, String mode) {
        worker = new Thread(() -> {
            try { writeRun(dir, mode); }
            catch (Exception e) {
                closing = true;
                error = e.toString();
            }
        }, "RoboRoar-log");
        worker.setDaemon(true);
        worker.start();
    }

    private long elapsed() { return (System.nanoTime() - start) / 1000000L; }

    void record(String line) {
        if (!closing && !queue.offer(elapsed() + " " + line.replace('\n', ' ').replace('\r', ' ') + "\n"))
            dropped++;
    }

    void close() {
        closing = true;
        try { worker.join(300); }
        catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    private void writeRun(File dir, String mode) throws Exception {
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create run folder");
        long free = dir.getUsableSpace();
        if (free < 32L * MIB) throw new IOException("Low Hub storage");
        maxBytes = capacity(mode, free);
        File[] old = dir.listFiles((d, n) -> n.matches("RR-[0-9]+-[A-Za-z0-9_]+-[0-9]+[.]log"));
        if (old != null && old.length >= KEEP) {
            Arrays.sort(old, (a,b) -> Long.compare(a.lastModified(), b.lastModified()));
            for (int i = 0; i <= old.length - KEEP; i++)
                if (!old[i].delete()) throw new IOException("Cannot rotate run logs");
        }
        long wall = System.currentTimeMillis();
        File file = File.createTempFile("RR-" + wall + "-" + mode + "-", ".log", dir);
        try (BufferedOutputStream out = new BufferedOutputStream(new FileOutputStream(file))) {
            out.write(("0 START mode=" + mode + " version=1 epochMs=" + wall + "\n").getBytes("UTF-8"));
            int bytes = 0;
            long flushAt = 0;
            while (!closing || !queue.isEmpty()) {
                String line = queue.poll(100, TimeUnit.MILLISECONDS);
                if (line != null) {
                    byte[] data = line.getBytes("UTF-8");
                    bytes += data.length;
                    if (bytes > maxBytes) {
                        closing = true;
                        error = "Run reached " + maxBytes / MIB + " MiB";
                        out.write((elapsed() + " LIMIT dropped=" + dropped + "\n").getBytes("UTF-8"));
                        return;
                    }
                    out.write(data);
                    written = bytes;
                }
                if (elapsed() >= flushAt) {
                    out.flush();
                    flushAt = elapsed() + 500;
                }
            }
            out.write((elapsed() + " STOP dropped=" + dropped + "\n").getBytes("UTF-8"));
        }
    }
}
