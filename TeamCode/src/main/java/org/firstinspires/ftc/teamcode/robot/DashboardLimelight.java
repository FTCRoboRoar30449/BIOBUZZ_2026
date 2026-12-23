package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.os.SystemClock;
import java.io.IOException;
import java.net.Socket;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

/** Slothboard calls getFrameBitmap on its stream worker. Never read from the OpMode loop. */
final class DashboardLimelight implements CameraStreamSource {
    private final byte[] jpeg = new byte[1024 * 1024];
    private volatile Socket active;
    private volatile boolean closed;
    private volatile String status = "Limelight waiting for viewer";
    private LimelightStream stream;
    private long lastFrame;

    String status() { return status; }

    void close() {
        closed = true;
        disconnect();
    }

    private void disconnect() {
        Socket socket = active;
        if (socket != null) try { socket.close(); } catch (IOException ignored) { }
    }

    @Override public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> request) {
        // Keep draining the MJPEG stream, but decode and send at most ten frames per second.
        // Reconnect after a viewer gap so a new client never gets a socket backlog.
        if (SystemClock.elapsedRealtime() - lastFrame > 500) {
            disconnect();
            stream = null;
        }
        while (!closed && !Thread.currentThread().isInterrupted()) {
            try {
                if (stream == null) {
                    Socket socket = new Socket();
                    active = socket;
                    if (closed) { disconnect(); return; }
                    stream = LimelightStream.open(socket);
                }
                int size = stream.next(jpeg);
                long now = SystemClock.elapsedRealtime();
                if (now - lastFrame < 100) continue;
                Bitmap frame = BitmapFactory.decodeByteArray(jpeg, 0, size);
                if (frame == null) throw new IOException("Invalid JPEG");
                if (closed || Thread.currentThread().isInterrupted()) return;
                lastFrame = now;
                status = "Limelight";
                request.dispatch(consumer -> { if (!closed) consumer.accept(frame); });
                return;
            } catch (IOException e) {
                disconnect();
                stream = null;
                if (closed) return;
                status = "Limelight reconnecting";
                try { Thread.sleep(500); }
                catch (InterruptedException stop) { Thread.currentThread().interrupt(); return; }
            }
        }
    }
}
