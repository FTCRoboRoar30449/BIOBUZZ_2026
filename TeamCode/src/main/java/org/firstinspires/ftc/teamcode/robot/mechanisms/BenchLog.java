package org.firstinspires.ftc.teamcode.robot.mechanisms;

import android.util.Log;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.vision.VisionController;

/** Log transitions immediately and sample steady state at 4 Hz. No extra sensor reads. */
final class BenchLog {
    private RunLog run;
    private int buttons1, buttons2;

    void start(String name) {
        if (run != null) return;
        try {
            run = new RunLog(new File(AppUtil.FIRST_FOLDER, "RoboRoarLogs"), name);
        } catch (RuntimeException e) { Log.w("RoboRoar", "Run log unavailable", e); }
    }

    void close() {
        if (run != null) run.close();
        run = null;
    }

    void event(String line) {
        Log.i("RoboRoar", line);
        if (run == null) return;
        if (run.error != null) {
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

    boolean due(String mode, boolean gate, boolean near, int p, int n, int l, int r) {
        long now = System.nanoTime() / 1000000L;
        if (now < nextMs && mode.equals(lastMode) && gate == lastGate && near == lastNear
                && p == lastP && n == lastN && l == lastL && r == lastR) return false;
        nextMs = now + (near || gate || mode.startsWith("SHOOTING") ? 75 : 250);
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
