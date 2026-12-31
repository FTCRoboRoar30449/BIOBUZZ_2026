package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Ball;
import org.firstinspires.ftc.teamcode.robot.ShotPlanner.Shot;


/** Stationary Red audience shots, Pedro inches. Commands, not encoder readings.
 * The seven observations per lane are from the December 22 calibration records.
 * The 48,24 Pollen value is the field-tested 3035 trial, not the 3245 proposal.
 */
final class RedShotMap {
    // x, y, Pollen RPM/hood/turret, Nectar RPM/hood/turret (clockwise positive)
    private static final double[][] POINTS = {
        {48,24, 3035,70, 14.58, 3200.30,71, 20.14},
        {60,24, 3010,70, -9.49, 3160,72, -1.75},
        {72,24, 3090,65,-49.99, 3030,67.5,-39.24},
        {84,24, 3145,66,-45.61, 3120.82,73,-36.54},
        {84,19, 3080,67,-48.93, 3200,71,-44.12},
        {60,19, 2990,67, -8.08, 3180,72.5,-2.93},
        {42,19, 3085,68, 21.90, 3270,71, 24.43}
    };

    private static double fade(double outside, double width) {
        double t = Math.max(0, Math.min(1, outside / width));
        return 1 - t*t*(3 - 2*t);
    }

    // RED 1798052016185: one score, one bottom rim. Provisional local RPM trial.
    static Shot lowRimTrial(Shot raw, double x, double y, double yaw) {
        if (!raw.valid) return raw;
        double correction = 15 * fade(Math.hypot(x - 74.36, y - 10.65) - .25, 2.50)
                * fade(Math.abs(ShotPlanner.wrap180(yaw - 99.75)) - .5, 5.5);
        if (correction == 0 || raw.rpm + correction > 3500) return raw;
        return new Shot(true, raw.turretDeg, raw.hoodDeg, raw.rpm + correction,
                raw.rangeIn, raw.bearingDeg, raw.confidencePct);
    }

    // RED 1798052594817, 1798053441805 and 1798054453295. Local nectar trials.
    private static final double[][] NECTAR_TRIALS = {
        {69.86, 9.75, 93.62}, {63.25, 13.69, 79.60}, {76.34, 12.76, 96.72},
        {73.64, 13.26, 96.68}
    };

    static Shot nectarBounceTrial(Shot raw, double x, double y, double yaw) {
        if (!raw.valid || raw.rpm < 2515) return raw;
        double strength = 0;
        for (double[] pose : NECTAR_TRIALS) {
            // End the correction before the fitted area begins at y=14.
            double radius = Math.min(3, 14 - pose[1]);
            double spatial = fade(Math.hypot(x-pose[0], y-pose[1]) - .1, radius - .1);
            double heading = fade(Math.abs(ShotPlanner.wrap180(yaw-pose[2])) - .5, 5.5);
            strength = Math.max(strength, spatial * heading);
        }
        if (strength == 0) return raw;
        return new Shot(true, raw.turretDeg, raw.hoodDeg, raw.rpm - 15 * strength,
                raw.rangeIn, raw.bearingDeg, raw.confidencePct);
    }

    // Armed RED 1798597774197: two physically reviewed SHORT Nectar launches
    // at this Pedro pose. Keep this first correction small and local; the
    // earlier SHORT volley used a different ballistic map and is not pooled.
    static Shot nectarShortTrial(Shot shot, double x, double y, double yaw) {
        if (!shot.valid) return shot;
        double spatial = fade(Math.hypot(x - 79.6325, y - 35.2359) - .5, 4.5);
        double heading = fade(Math.abs(ShotPlanner.wrap180(yaw - 112.0206)) - 1, 6);
        double strength = spatial * heading;
        if (strength == 0) return shot;
        double rpm = shot.rpm + 25 * strength;
        double hood = shot.hoodDeg + .25 * strength;
        if (rpm > 3500 || hood > Math.min(80,HoodMap.NECTAR_MAX_DEG)) return Shot.invalid();
        return new Shot(true,shot.turretDeg,hood,rpm,
                shot.rangeIn,shot.bearingDeg,shot.confidencePct);
    }

    // Armed RED 1798605860757: two physically SHORT Pollen at this near-hive
    // pose. The second exit was not counted, so this remains a local trial.
    static Shot nearHivePollenShortTrial(Shot shot,double x,double y,double yaw) {
        if (!shot.valid) return shot;
        double spatial=fade(Math.hypot(x-69.60,y-38.12)-.5,5.5);
        double heading=fade(Math.abs(ShotPlanner.wrap180(yaw-107.93))-1,11);
        double correction=75*spatial*heading;
        if (correction==0) return shot;
        if (shot.rpm+correction>3500) return Shot.invalid();
        return new Shot(true,shot.turretDeg,shot.hoodDeg,shot.rpm+correction,
                shot.rangeIn,shot.bearingDeg,shot.confidencePct);
    }

    static double weight(double x, double y, double yaw) {
        if (!Double.isFinite(yaw)) return 0;
        return spatialWeight(x,y) * fade(Math.abs(ShotPlanner.wrap180(yaw-90))-3, 12);
    }

    static double spatialWeight(double x,double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return 0;
        return fade(Math.max(42-x,x-84),6) * fade(Math.max(19-y,y-29),5);
    }

    // Use continuous pivot distance rather than rounding to the nearest table inch.
    private static double distance(Ball b, double x, double y, double yaw) {
        double a = Math.toRadians(yaw);
        double lat = b == Ball.POLLEN ? -ShooterRed.AXIS_LAT : ShooterRed.AXIS_LAT;
        double dx = ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE) - x
                - ShooterRed.AXIS_FWD*Math.cos(a) + lat*Math.sin(a);
        double dy = ShooterRed.goalY(ShooterRed.Target.AUDIENCE_SIDE) - y
                - ShooterRed.AXIS_FWD*Math.sin(a) - lat*Math.cos(a);
        return Math.hypot(dx, dy);
    }

    // Store geometry once. The current pose still uses the configured trims.
    private static final double[][] RANGE = new double[2][POINTS.length];
    private static final double[][] ANGLE = new double[2][POINTS.length];
    static {
        for (Ball b : Ball.values()) {
            for (int i=0; i<POINTS.length; i++) {
                double x=POINTS[i][0], y=POINTS[i][1];
                RANGE[b.ordinal()][i] = distance(b,x,y,90);
                double lat = b == Ball.POLLEN ? -ShooterRed.AXIS_LAT : ShooterRed.AXIS_LAT;
                ANGLE[b.ordinal()][i] = ShotPlanner.turretDegToPoint(x-lat,y+ShooterRed.AXIS_FWD,90,
                        ShooterRed.goalX(ShooterRed.Target.AUDIENCE_SIDE),
                        ShooterRed.goalY(ShooterRed.Target.AUDIENCE_SIDE));
            }
        }
    }

    // excluded is -1 in production. The offline validation leaves one station out.
    static Shot interpolate(Shot raw, Ball b, double x, double y, double yaw, int excluded) {
        double blend=weight(x,y,yaw);
        return interpolateWithWeights(raw,b,x,y,yaw,excluded,blend,blend);
    }

    // Armed pose tracking uses the measured station ballistics across headings
    // in the same field area. Only the yaw-validated turret residual fades.
    static Shot interpolateTracked(Shot raw,Ball b,double x,double y,double yaw) {
        return interpolateWithWeights(raw,b,x,y,yaw,-1,spatialWeight(x,y),weight(x,y,yaw));
    }

    private static Shot interpolateWithWeights(Shot raw,Ball b,double x,double y,double yaw,int excluded,
                                               double ballisticsBlend,double angleBlend) {
        if (!raw.valid || (ballisticsBlend==0 && angleBlend==0)) return raw;
        double range = distance(b,x,y,yaw);
        int k = b == Ball.POLLEN ? 2 : 5;
        double total=0, rpm=0, hood=0, offset=0;
        for (int i=0; i<POINTS.length; i++) {
            if (i==excluded) continue;
            double[] p=POINTS[i];
            double dx=x-p[0], dy=y-p[1], d2=dx*dx+dy*dy;
            double w=1/Math.max(1e-12,d2);
            if (d2<1e-12) { total=rpm=hood=offset=0; w=1; }
            // Local slope of the original 25-45 inch table, plus observed residuals.
            double dr=range-RANGE[b.ordinal()][i];
            rpm += w*(p[k]+10*dr);
            hood += w*(p[k+1]-.4*dr);
            offset += w*(p[k+2]-ANGLE[b.ordinal()][i]);
            total += w;
            if (d2<1e-12) break;
        }
        double angle = raw.turretDeg + angleBlend*offset/total;
        double h = raw.hoodDeg + ballisticsBlend*(hood/total-raw.hoodDeg);
        double r = raw.rpm + ballisticsBlend*(rpm/total-raw.rpm);
        double limit = b==Ball.POLLEN ? HoodMap.POLLEN_MAX_DEG : HoodMap.NECTAR_MAX_DEG;
        if (!(Math.abs(angle)<=105 && h>=HoodMap.HOOD_MIN_DEG && h<=Math.min(80,limit)
                && r>=2500 && r<=3500)) return Shot.invalid();
        return new Shot(true,angle,h,r,raw.rangeIn,raw.bearingDeg,raw.confidencePct);
    }
}
