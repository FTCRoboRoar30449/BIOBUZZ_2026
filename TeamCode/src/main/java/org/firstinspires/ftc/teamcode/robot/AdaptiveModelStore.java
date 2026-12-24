package org.firstinspires.ftc.teamcode.robot;

import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;

/** Only the adaptive OpMode reads these checkpoints. Model validation belongs to its loader. */
final class AdaptiveModelStore {
    private static final int MAX_BYTES = 8 * 1024 * 1024;
    private final File current, previous;

    AdaptiveModelStore(File parent) {
        current = new File(parent, "current.json");
        previous = new File(parent, "previous.json");
    }

    String load(boolean rollback) throws IOException {
        File file = rollback ? previous : current;
        if (!file.exists()) return null;
        try (FileInputStream stream = new FileInputStream(file)) {
            long n = stream.getChannel().size();
            if (n < 1 || n > MAX_BYTES) throw new IOException("Invalid model size");
            byte[] bytes = new byte[(int)n];
            new DataInputStream(stream).readFully(bytes);
            return new String(bytes, StandardCharsets.UTF_8);
        }
    }

    void publish(String accepted, String next) throws IOException {
        // The session may have started from a rollback. Never copy a suspect current file.
        write(previous, accepted);
        write(current, next);
    }

    static void write(File file, String json) throws IOException {
        byte[] bytes = json.getBytes(StandardCharsets.UTF_8);
        if (bytes.length < 1 || bytes.length > MAX_BYTES) throw new IOException("Invalid snapshot size");
        File tmp = File.createTempFile("adaptive-", ".tmp", file.getParentFile());
        try {
            try (FileOutputStream out = new FileOutputStream(tmp)) {
                out.write(bytes);
                out.getFD().sync();
            }
            // Same directory for atomic replacement on the Hub, including Android 7.
            if (!tmp.renameTo(file)) throw new IOException("Cannot replace " + file.getName());
        } finally {
            if (tmp.exists()) tmp.delete();
        }
    }
}
