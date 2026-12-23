package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import java.io.IOException;
import java.net.Socket;
import java.util.concurrent.atomic.AtomicBoolean;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

/** One local Limelight frame per Driver Station INIT request. No polling thread. */
final class HiveSnapshot implements CameraStreamSource {
    private final AtomicBoolean busy = new AtomicBoolean();
    private volatile boolean closed;
    private volatile Socket active;

    void close() {
        closed = true;
        Socket socket = active;
        if (socket != null) try { socket.close(); } catch (IOException ignored) { }
    }

    @Override public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> request) {
        if (closed || !busy.compareAndSet(false,true)) return;
        new Thread(() -> {
            try (Socket socket = new Socket()) {
                active = socket;
                if (closed) return;
                byte[] frame = new byte[1024*1024];
                int size = LimelightStream.open(socket).next(frame);
                BitmapFactory.Options options = new BitmapFactory.Options();
                options.inSampleSize = 2;
                Bitmap image = BitmapFactory.decodeByteArray(frame, 0, size, options);
                if (image != null && !closed) request.dispatch(c -> { if (!closed) c.accept(image); });
            } catch (IOException e) {
                if (!closed) android.util.Log.w("HiveSnapshot","Snapshot unavailable",e);
            } finally {
                active=null;
                busy.set(false);
            }
        },"HiveSnapshot").start();
    }
}
