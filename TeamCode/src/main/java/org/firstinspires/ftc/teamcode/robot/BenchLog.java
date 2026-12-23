package org.firstinspires.ftc.teamcode.robot;

import android.util.Log;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** Log transitions immediately and sample steady state at 4 Hz. No extra sensor reads. */
final class BenchLog {
    private RunLog run;
    private String failure;
    String status() {
        return run != null ? run.status() : failure == null ? "Off" : "Stopped: " + failure;
    }
    private int buttons1, buttons2;

    void start(String name) {
        start(new File(AppUtil.FIRST_FOLDER, "RoboRoarLogs"), name);
    }

    void start(File folder, String name) {
        if (run != null) return;
        try {
            run = new RunLog(folder, name);
        } catch (RuntimeException e) { Log.w("RoboRoar", "Run log unavailable", e); }
    }

    void close() {
        if (run != null) run.close();
        run = null;
    }

    // High-rate samples go directly to the bounded writer, without flooding logcat.
    void trace(String line) {
        if (run != null && run.error == null) run.record(line);
    }

    void event(String line) {
        Log.i("RoboRoar", line);
        if (run == null) return;
        if (run.error != null) {
            failure = run.error;
            Log.w("RoboRoar", "Run log stopped: " + run.error);
            run = null;
        } else run.record(line);
    }

    void controls(Gamepad one, Gamepad two) {
        buttons1 = changes(one, 1, buttons1);
        if (two != null) buttons2 = changes(two, 2, buttons2);
    }

    private static final String[] KEYS = {"A","B","X","Y","LB","RB","LT","RT","UP","DOWN","LEFT","RIGHT","BACK","START","LS","RS"};
    private int changes(Gamepad g, int pad, int old) {
        int mask = (g.a?1:0) | (g.b?2:0) | (g.x?4:0) | (g.y?8:0)
                | (g.left_bumper?16:0) | (g.right_bumper?32:0)
                | (g.left_trigger>.5?64:0) | (g.right_trigger>.5?128:0)
                | (g.dpad_up?256:0) | (g.dpad_down?512:0) | (g.dpad_left?1024:0) | (g.dpad_right?2048:0)
                | (g.back?4096:0) | (g.start?8192:0) | (g.left_stick_button?16384:0) | (g.right_stick_button?32768:0);
        for (int changed = old ^ mask; changed != 0; changed &= changed - 1) {
            int i = Integer.numberOfTrailingZeros(changed);
            event("BUTTON pad=" + pad + " key=" + KEYS[i] + " down=" + ((mask & (1 << i)) != 0));
        }
        return mask;
    }
    private long nextMs;
    private String lastMode;
    private boolean lastGate, lastNear;
    private int lastP, lastN, lastL, lastR;

    private boolean lastQuiet;
    boolean due(String mode, boolean gate, boolean near, int p, int n, int l, int r, boolean quiet) {
        long now = System.nanoTime() / 1000000L;
        if (quiet == lastQuiet && now < nextMs && mode.equals(lastMode) && gate == lastGate && near == lastNear
                && p == lastP && n == lastN && l == lastL && r == lastR) return false;
        lastQuiet = quiet;
        nextMs = now + (quiet ? 2000 : near || gate || mode.startsWith("SHOOTING") ? 75 : 250);
        lastMode = mode;
        lastGate = gate;
        lastNear = near;
        lastP = p;
        lastN = n;
        lastL = l;
        lastR = r;
        return true;
    }

    void write(String details) {
        event(lastMode + " gateCmd=" + (lastGate ? "open" : "closed")
                + " near=" + lastNear + " P=" + lastP + " N=" + lastN
                + " L=" + VisionController.colorName(lastL) + " R=" + VisionController.colorName(lastR)
                + " " + details);
    }
}
