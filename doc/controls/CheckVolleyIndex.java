package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public final class CheckVolleyIndex implements DcMotorEx {
    private PIDFCoefficients state = new PIDFCoefficients();
    private boolean ignore, unsupported;
    public int getCurrentPosition() { return 0; }
    public PIDFCoefficients getPIDFCoefficients(RunMode mode) {
        assert mode == RunMode.RUN_TO_POSITION;
        if (unsupported) throw new UnsupportedOperationException();
        return state;
    }
    public void setPIDFCoefficients(RunMode mode, PIDFCoefficients params) {
        assert mode == RunMode.RUN_TO_POSITION;
        if (!ignore) state = params;
    }
    public static void main(String[] args) {
        CheckVolleyIndex motor = new CheckVolleyIndex();
        VolleyIndexGain gain = new VolleyIndexGain();
        motor.state.p=5;
        motor.state.i=.1;
        gain.begin(motor);
        assert motor.state.p==10 && motor.state.i==.1 && gain.active();
        gain.begin(motor);
        assert motor.state.p==10;
        gain.restore();
        assert motor.state.p==5 && !gain.active();
        motor.state.p=10;
        gain.begin(motor);
        assert motor.state.p==20;
        motor.ignore=true;
        gain.restore();
        assert gain.active();
        motor.ignore=false;
        gain.restore();
        assert motor.state.p==10 && !gain.active();
        motor.ignore=true;
        gain.begin(motor);
        assert motor.state.p==10 && !gain.active();
        motor.ignore=false;
        motor.state.p=16;
        gain.begin(motor);
        assert motor.state.p==20;
        gain.restore();
        assert motor.state.p==16 && !gain.active();
        for(double p : new double[]{0,Double.NaN,20,21,25}) {
            motor.state.p=p;
            gain.begin(motor);
            assert !gain.active();
        }
        motor.unsupported=true;
        gain.begin(motor);
        assert !gain.active();
        System.out.println("Index P 10 to 20, cap, readback, restore retry and unsupported motor passed");
    }
}
