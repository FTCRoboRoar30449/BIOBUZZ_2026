package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.math.Pose;

/** Shared Red calibration centers. Numbers in the field logs are one-based. */
public final class RedStations {
    private RedStations() {}
    private static final int[][] XY = {
        {48,24},{60,24},{72,24},{84,24},
        {84,19},{72,19},{60,19},{48,19},{42,19},
        {42,29},{54,29},{66,29},{78,29},{84,29}
    };
    public static int size() { return XY.length; }
    /** CSV station labels must refer to the exact selectable code pose. */
    public static boolean matches(int station,double x,double y,double headingDeg) {
        return station>=1 && station<=size() && x==XY[station-1][0]
                && y==XY[station-1][1] && headingDeg==90.0;
    }
    public static Pose pose(int station) {
        if (station<1 || station>size()) throw new IllegalArgumentException("Red station");
        int[] p = XY[station-1];
        return new Pose(p[0],p[1],Math.PI/2);
    }

    public static final class Selector {
        private final int minimum;
        private int number;
        private boolean held;
        // Zero preserves the normal match start in TeleOp.
        public Selector(int initial) {
            if (initial<0 || initial>RedStations.size()) throw new IllegalArgumentException("Station");
            number = initial;
            minimum = initial==0 ? 0 : 1;
        }
        public int number() { return number; }
        public int size() { return RedStations.size(); }
        public boolean update(boolean left, boolean right) {
            boolean wasHeld = held;
            held = left || right;
            if (wasHeld || left == right) return false;
            int next = number + (right ? 1 : -1);
            if (next < minimum || next > size()) return false;
            number = next;
            return true;
        }
    }
}
