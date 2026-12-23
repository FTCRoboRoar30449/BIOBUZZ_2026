package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/** Shorten the slow approach to each fixed index target during a four-ball trial. */
final class VolleyIndexGain {
    // Full belt power is already requested. Brake later near each 250-tick target.
    private static final double MAX_POSITION_P = 20;
    private static final DcMotor.RunMode POSITION = DcMotor.RunMode.RUN_TO_POSITION;
    private DcMotorEx motor;
    private PIDFCoefficients saved;

    String begin(DcMotor belt) {
        if (saved != null) return "Index gain already active";
        if (!(belt instanceof DcMotorEx)) return "Index gain unchanged: no extended motor";
        DcMotorEx index = (DcMotorEx) belt;
        try {
            PIDFCoefficients base = index.getPIDFCoefficients(POSITION);
            if (!(base.p > 0 && base.p < MAX_POSITION_P)) return "Index gain unchanged P=" + base.p;
            PIDFCoefficients fast = new PIDFCoefficients(base);
            fast.p = Math.min(MAX_POSITION_P, base.p * 2);
            motor = index;
            saved = base;
            index.setPIDFCoefficients(POSITION, fast);
            double actual = index.getPIDFCoefficients(POSITION).p;
            if (Math.abs(actual - fast.p) < .01)
                return "Index P=" + base.p + " -> " + actual;
            return "Index gain readback failed " + actual + " " + restore();
        } catch (UnsupportedOperationException | IllegalArgumentException ex) {
            return "Index gain unsupported " + restore();
        }
    }

    boolean active() { return saved != null; }

    String restore() {
        if (saved == null) return "";
        try {
            motor.setPIDFCoefficients(POSITION, saved);
            double p = motor.getPIDFCoefficients(POSITION).p;
            if (!(Math.abs(p - saved.p) < .01)) return "Index restore failed P=" + p;
            saved = null;
            motor = null;
            return "Index restored P=" + p;
        } catch (UnsupportedOperationException | IllegalArgumentException ex) {
            return "Index restore failed " + ex.getClass().getSimpleName();
        }
    }
}
