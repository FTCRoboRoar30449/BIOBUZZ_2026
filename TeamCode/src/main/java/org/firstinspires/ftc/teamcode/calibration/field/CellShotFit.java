package org.firstinspires.ftc.teamcode.calibration.field;

/**
 * CEllShot.pdf, RED audience cell, robot center X=55.30, heading=90.
 * Only rows with explicit results: 4/4 per pollen row and 3/3 per nectar row.
 * These are wheel/servo commands. The sheet has no wheel samples or usable
 * turret feedback, so it does not establish efficiency, encoder scale or zero.
 */
final class CellShotFit {

    // Center-to-goal forward inches, hood degrees, wheel RPM, turret degrees.
    // The sheet rounds the stand coordinates to hundredths of an inch.
    private static final double[][] POLLEN = {
        {22,59,2882,0}, {26.5,58.1,2962,0}, {31,58,3082,0}
    };
    private static final double[][] NECTAR = {
        {22,70,3083,-21.8}, {26.5,77,3383,-7.8}
    };

    private static double blend(double a, double b, double f) {
        return a + f * (b-a);
    }

    private static double fade(double deviation) {
        // Full weight for coordinate rounding. Back to stock by one stand spacing.
        double t = Math.max(0, Math.min(1, (deviation-.01)/(4.5-.01)));
        return 1 - t*t*(3-2*t);
    }

    final double hood, rpm, pivot;
    private CellShotFit(double hood, double rpm, double pivot) {
        this.hood=hood;
        this.rpm=rpm;
        this.pivot=pivot;
    }

    // Rotate the goal vector into the robot frame. Both alliances use the same
    // physical barrels, including when the robot faces the opposite end.
    static CellShotFit apply(boolean nectar, double dx, double dy, double yaw,
                             double tableHood, double tableRpm, double geometricPivot) {
        double forward = dx*Math.cos(yaw) + dy*Math.sin(yaw);
        double right = dx*Math.sin(yaw) - dy*Math.cos(yaw);
        double[][] points = nectar ? NECTAR : POLLEN;
        double last = points[points.length-1][0];
        double weight = fade(Math.abs(right-ShooterRed.AXIS_LAT))
                * fade(Math.max(22-forward, forward-last));
        if (!(weight > 0)) return null;

        double distance = Math.max(22, Math.min(last,forward));
        int i = 0;
        while (i+2<points.length && distance>points[i+1][0]) i++;
        double[] a=points[i], b=points[i+1];
        double f=(distance-a[0])/(b[0]-a[0]);
        if (f < .002) f=0;
        if (f > .998) f=1;

        // Keep geometric steering for changes in lateral position. Apply only
        // the difference from the expected command on the tested centerline.
        double pivot=geometricPivot;
        if (nectar) {
            // At the reference poses nectar sits two barrel offsets to the left.
            double expected = -Math.toDegrees(Math.atan2(2*ShooterRed.AXIS_LAT,
                    distance-ShooterRed.AXIS_FWD));
            double correction = blend(a[3],b[3],f) - expected;
            pivot -= ShooterRed.AIM_SIGN * weight * correction;
        }
        return new CellShotFit(blend(tableHood,blend(a[1],b[1],f),weight),
                blend(tableRpm,blend(a[2],b[2],f),weight),pivot);
    }
}
