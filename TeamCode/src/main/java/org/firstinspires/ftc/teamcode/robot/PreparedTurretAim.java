package org.firstinspires.ftc.teamcode.robot;

/**
 * Measured clockwise final approach, relative to the raw servo-center reference.
 * Dec 25 encoder traces and independent validation live in the parent TurretBench
 * records. This is pulse compensation, not a new physical encoder zero.
 */
final class PreparedTurretAim {
    private static final double[] GOAL = {-92, -85, -75, -60, -50, -45, -35, -25, -20, -14.59, -7, 0, 7, 14.59, 20, 22, 25, 35, 45, 60, 75, 85, 92};
    private static final double[] PULSE = {-85.4464664, -79.5003849, -71.0059828, -58.1186036, -48.0857595, -41.7193375, -34.3514998, -24.2821237, -18.6378500, -13.9294808, -7.6514276, 0.7614890, 7.0602641, 14.8968544, 20.0258200, 22.2401110, 25.2852784, 35.2825443, 45.9510653, 62.3148203, 77.0547769, 85.3574092, 91.1676869};

    static double pulse(double goal) {
        // Retain the existing bounded controller outside measured support.
        if (!Double.isFinite(goal) || goal < GOAL[0] || goal > GOAL[GOAL.length - 1])
            return Double.NaN;
        for (int i = 1; i < GOAL.length; i++) {
            if (goal <= GOAL[i]) {
                double fraction = (goal - GOAL[i - 1]) / (GOAL[i] - GOAL[i - 1]);
                return PULSE[i - 1] + fraction * (PULSE[i] - PULSE[i - 1]);
            }
        }
        return PULSE[PULSE.length - 1];
    }

    static double adaptivePulse(double goal) {
        double base = pulse(goal);
        if (!Double.isFinite(base)) return base;
        // Loaded Adaptive RED first approaches at Station 1 (+14.56) and
        // Station 2 (-9.5, -1.77) settled 1.75-3.22 degrees high. Use the
        // smallest observed bias in that local range, fading it out before
        // untested angles. Encoderless competition keeps the original map.
        double weight = goal < -10 ? (goal + 20) / 10
                : goal > 15 ? (25 - goal) / 10 : 1;
        return base - 1.75 * Math.max(0, Math.min(1, weight));
    }

    static double nectarPulse(double goal) {
        double base = adaptivePulse(goal);
        if (!Double.isFinite(base)) return base;
        // Station 3 Nectar: the old -39 degree request actually landed near
        // -37 degrees before correction. Match the new -37 degree target to
        // that measured pulse, fading this local calibration at either side.
        double weight = goal < -37 ? (goal + 45) / 8 : (-30 - goal) / 7;
        return base - 1.2 * Math.max(0, Math.min(1, weight));
    }
}
