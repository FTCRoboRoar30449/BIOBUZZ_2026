package org.firstinspires.ftc.teamcode.robot;

/** Servo pulse offsets for Adaptive RED Pollen. Zero and shot targets stay in E3 degrees.
 * Sweeps 1798073017731 and 1798073162076, clockwise positive viewed from above.
 */
final class AdaptiveTurretAim {
    private static final double[] ANGLE = {-92,-87,-75,-60,-45,-30,-14.59,0,14.59,30,45,60,75,87,92};
    private static final double[] CW    = {  0,5.5,  4,2.5,.75, .5,  -1.1,0, -1.2, 0, 1,.6, 1,1.3, 0};
    private static final double[] CCW   = {  1, .8,.35,  0,  0,-.4,   -.7,0,-1.75,-3,-4.2,-5.4,-7,-7.5,0};

    static double offset(double goal, boolean clockwise) {
        if (!Double.isFinite(goal) || Math.abs(goal)>92) return 0;
        double[] y=clockwise ? CW : CCW;
        for (int i=1; i<ANGLE.length; i++) {
            if (goal<=ANGLE[i]) {
                double fraction=(goal-ANGLE[i-1])/(ANGLE[i]-ANGLE[i-1]);
                return y[i-1]+fraction*(y[i]-y[i-1]);
            }
        }
        return 0;
    }
}
