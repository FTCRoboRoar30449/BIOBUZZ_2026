package org.firstinspires.ftc.teamcode.calibration;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.net.Socket;
import java.util.ArrayDeque;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.robot.LimelightStream;

/** One continuous Limelight recording per accepted shot. All I/O stays on the worker. */
public final class ShotFrames implements Runnable {
    static final int BEFORE_MS = 400, AFTER_MS = 1800;
    private static final int MAX_BUFFER_BYTES = 2 * 1024 * 1024;
    private static final long RESERVE = 128L * 1024 * 1024;
    private final File folder;
    private volatile Socket active;
    private volatile boolean closed, running;
    private volatile long feedMs = -1;
    private volatile long afterMs = AFTER_MS;
    private volatile String status = "connecting";
    private final ArrayDeque<Frame> aiming = new ArrayDeque<>();
    private int saved, bufferedBytes, retries;
    private long lastSaved = Long.MIN_VALUE;

    private static final class Frame {
        final long received;
        final byte[] jpeg;
        Frame(long received, byte[] data, int size) {
            this.received = received;
            jpeg = Arrays.copyOf(data, size);
        }
    }

    public ShotFrames(File folder) { this.folder = folder; }

    public void start() {
        running = true;
        new Thread(this, "ShotRoute-Limelight").start();
    }

    public void feeding(long now) {
        if (feedMs < 0) feedMs = now;
    }

    // Keep the same time origin across automatic pauses and later launches.
    public void extendVolley(long now) {
        if (feedMs >= 0) afterMs = Math.max(afterMs, now - feedMs + AFTER_MS);
    }

    // Give a stalled reader one socket timeout to finish. Never block a later attempt indefinitely.
    boolean recording() {
        return running && !closed && feedMs >= 0 && ms() - feedMs <= afterMs + 1000;
    }

    public String status() { return status; }

    public void close() {
        closed = true;
        Socket socket = active;
        if (socket != null) try { socket.close(); } catch (IOException ignored) { }
    }

    private static long ms() { return System.nanoTime() / 1000000L; }

    private boolean inWindow() {
        return !closed && (feedMs < 0 || ms() - feedMs <= afterMs);
    }

    @Override public void run() {
        try {
            byte[] current = new byte[1024 * 1024];
            while (inWindow()) {
                try (Socket socket = new Socket()) {
                    active = socket;
                    if (!inWindow()) break;
                    LimelightStream stream = LimelightStream.open(socket);
                    while (inWindow()) {
                        int size = stream.next(current);
                        long received = ms();
                        try {
                            if (!receive(current, size, received)) break;
                        } catch (IOException error) {
                            // A storage failure should end capture, not trigger a reconnect.
                            status = saved + " frames | " + error.getMessage();
                            return;
                        }
                    }
                } catch (IOException e) {
                    if (!inWindow()) break;
                    retries++;
                    status = saved + " frames | reconnecting: " + e.getMessage();
                    Thread.sleep(100);
                } finally {
                    active = null;
                }
            }
            // Write pre-feed history after the flight so a burst of disk writes cannot delay it.
            if (!closed && feedMs >= 0) saveAim();
            status = saved + " frames" + (closed ? " | stopped" : "")
                    + (retries == 0 ? "" : " | retries " + retries);
        } catch (IOException | SecurityException e) {
            status = saved + " frames | " + e.getMessage();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            status = saved + " frames | interrupted";
        } finally {
            aiming.clear();
            running = false;
        }
    }

    // Only hold a small rolling window during spin-up. No feed means no JPEG files.
    boolean receive(byte[] image, int size, long received) throws IOException {
        if (closed) return false;
        long feed = feedMs;
        if (feed >= 0 && received >= feed) return accept(image, size, received - feed);
        while (!aiming.isEmpty() && (received - aiming.peekFirst().received > BEFORE_MS
                || bufferedBytes + size > MAX_BUFFER_BYTES || aiming.size() >= 32)) {
            bufferedBytes -= aiming.removeFirst().jpeg.length;
        }
        aiming.addLast(new Frame(received, image, size));
        bufferedBytes += size;
        status = "streaming";
        return true;
    }

    void saveAim() throws IOException {
        for (Frame frame : aiming) {
            if (closed) break;
            long delta = frame.received - feedMs;
            if (delta >= -BEFORE_MS && delta < 0) save(frame.jpeg, frame.jpeg.length, delta);
        }
    }

    // Hub receipt time relative to the first feeding loop. Keep every distinct millisecond.
    boolean accept(byte[] image, int size, long elapsed) throws IOException {
        if (closed || elapsed > afterMs) return false;
        if (elapsed >= -BEFORE_MS && elapsed > lastSaved) {
            save(image, size, elapsed);
            lastSaved = elapsed;
        }
        return elapsed < afterMs;
    }

    private void save(byte[] image, int size, long delta) throws IOException {
        if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("Cannot create frame folder");
        if (folder.getUsableSpace() < RESERVE + size) throw new IOException("Low storage");
        File dest = new File(folder, "feed_" + delta + "ms.jpg");
        File tmp = new File(folder, "frame.part");
        try (FileOutputStream output = new FileOutputStream(tmp)) {
            output.write(image, 0, size);
        }
        if (!tmp.renameTo(dest)) throw new IOException("Cannot commit frame");
        status = (++saved) + " frames | recording";
    }
}
