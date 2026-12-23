package org.firstinspires.ftc.teamcode.robot;

import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.charset.StandardCharsets;

/** MJPEG reader for the USB Limelight. Use on a worker, with a caller-owned socket. */
public final class LimelightStream {
    private final InputStream input;
    private final byte[] block = new byte[16384];
    private int cursor, end;

    public LimelightStream(InputStream input) { this.input = input; }

    public static LimelightStream open(Socket socket) throws IOException {
        socket.connect(new InetSocketAddress("172.29.0.1", 5800), 500);
        socket.setSoTimeout(750);
        socket.getOutputStream().write(("GET /stream.mjpg HTTP/1.0\r\n"
                + "Host: 172.29.0.1\r\nConnection: close\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
        return new LimelightStream(socket.getInputStream());
    }

    /** Copy a single JPEG, retaining the next frame's bytes if a read straddles two images. */
    public int next(byte[] image) throws IOException {
        int previous = -1, size = 0, skipped = 0;
        while (size < image.length) {
            if (cursor == end) {
                end = input.read(block);
                cursor = 0;
                if (end < 0) throw new EOFException("Stream ended before a complete JPEG");
                if (end == 0) continue;
            }
            int b = block[cursor++] & 255;
            if (size == 0) {
                if (++skipped > 65536) throw new IOException("Missing JPEG header");
                if (previous == 255 && b == 216) {
                    image[size++] = (byte)255;
                    image[size++] = (byte)216;
                }
            } else {
                image[size++] = (byte)b;
                if (previous == 255 && b == 217) return size;
            }
            previous = b;
        }
        throw new IOException("JPEG exceeds frame buffer");
    }
}
