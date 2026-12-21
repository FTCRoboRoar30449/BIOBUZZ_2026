package org.firstinspires.ftc.teamcode.calibration.robot;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import java.io.BufferedInputStream;
import java.io.IOException;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.atomic.AtomicBoolean;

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
                socket.connect(new InetSocketAddress("172.29.0.1",5800),500);
                socket.setSoTimeout(750);
                socket.getOutputStream().write(("GET /stream.mjpg HTTP/1.0\r\n"
                        + "Host: 172.29.0.1\r\nConnection: close\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
                BufferedInputStream in = new BufferedInputStream(socket.getInputStream());
                byte[] frame = new byte[1024*1024];
                int first = -1, previous = -1;
                for (int i=0; i<frame.length && !closed; i++) {
                    int b = in.read();
                    if (b<0) break;
                    frame[i]=(byte)b;
                    if (previous==255 && b==216 && first<0) first=i-1;
                    if (previous==255 && b==217 && first>=0) {
                        BitmapFactory.Options options = new BitmapFactory.Options();
                        options.inSampleSize=2;
                        Bitmap image=BitmapFactory.decodeByteArray(frame,first,i-first+1,options);
                        if (image!=null && !closed) request.dispatch(c -> { if (!closed) c.accept(image); });
                        return;
                    }
                    previous=b;
                }
            } catch (IOException e) {
                if (!closed) android.util.Log.w("HiveSnapshot","Snapshot unavailable",e);
            } finally {
                active=null;
                busy.set(false);
            }
        },"HiveSnapshot").start();
    }
}
