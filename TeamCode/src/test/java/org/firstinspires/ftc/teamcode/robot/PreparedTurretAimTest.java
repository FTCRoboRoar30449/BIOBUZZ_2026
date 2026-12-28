package org.firstinspires.ftc.teamcode.robot;

/** The local loaded correction must not change the untested or match maps. */
public final class PreparedTurretAimTest {
    public static void main(String[] args) {
        for (double goal : new double[]{-92, -45, -20, 25, 45, 92})
            assert PreparedTurretAim.adaptivePulse(goal) == PreparedTurretAim.pulse(goal);
        for (double goal : new double[]{-9.5, -1.77, 14.56}) {
            double correction = PreparedTurretAim.pulse(goal) - PreparedTurretAim.adaptivePulse(goal);
            assert Math.abs(correction - 1.75) < 1e-9;
        }
        for (double goal : new double[]{-19.99, -15, -10, 15, 20, 24.99}) {
            double correction = PreparedTurretAim.pulse(goal) - PreparedTurretAim.adaptivePulse(goal);
            assert correction >= 0 && correction <= 1.75;
        }
        assert Double.isNaN(PreparedTurretAim.adaptivePulse(93));
        assert Double.isNaN(PreparedTurretAim.adaptivePulse(Double.NaN));
        assert Math.abs(PreparedTurretAim.nectarPulse(-37)-PreparedTurretAim.adaptivePulse(-37)+1.2)<1e-9;
        assert PreparedTurretAim.nectarPulse(-45)==PreparedTurretAim.adaptivePulse(-45);
        assert PreparedTurretAim.nectarPulse(-30)==PreparedTurretAim.adaptivePulse(-30);
        EncoderlessTurretAim match = new EncoderlessTurretAim();
        match.home(0);match.update(1000);match.update(2200);
        match.command(14.56, 2300);match.update(3200);
        assert Math.abs(match.pulse() - PreparedTurretAim.pulse(14.56)) < 1e-9;
        System.out.println("Adaptive local pulse, bounds, and unchanged match map PASS");
    }
}
