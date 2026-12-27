package org.firstinspires.ftc.teamcode.robot;

/** Deterministic timing/interlock checks; does not simulate physical accuracy. */
public final class EncoderlessTurretAimTest {
    public static void main(String[] args) {
        EncoderlessTurretAim a=new EncoderlessTurretAim();
        a.home(0);assert !a.ready() && a.pulse()==-12;
        a.command(20,10);assert !a.ready();
        a.update(1000);assert a.pulse()==0 && !a.homed();
        a.update(2199);assert !a.homed();
        a.update(2200);assert a.ready() && a.homed();
        a.command(20,2300);double p=a.pulse();
        assert Math.abs(p-PreparedTurretAim.pulse(20))<1e-9 && !a.ready();
        a.update(3049);assert !a.ready();a.update(3050);assert a.ready();
        a.command(20.1,3060);assert a.ready() && a.pulse()==p;
        a.command(-45,3100);assert a.pulse()==PreparedTurretAim.pulse(-45)-10;
        a.update(4000);assert !a.ready() && a.pulse()==PreparedTurretAim.pulse(-45);
        a.update(4750);assert a.ready();
        for(double bad:new double[]{Double.NaN,Double.POSITIVE_INFINITY,93,105,-105}) {
            a.command(bad,5000);a.update(10000);assert !a.ready();
            assert Math.abs(a.pulse())<=105;
        }
        a.command(85,11000);a.update(13000);assert a.ready();
        a.command(-85,14000);a.command(45,14100);a.update(16000);
        assert a.ready() && a.goal()==45 && Math.abs(a.pulse())<=105;

        System.out.println("Encoderless candidate timing, reversal, bounds and unsupported targets PASS");
    }
}
