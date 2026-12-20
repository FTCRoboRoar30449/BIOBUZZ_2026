package org.firstinspires.ftc.teamcode.robot;

public class FlowerJogChecks {
    public static void main(String[] args) {
        if (!FlowerJogChecks.class.desiredAssertionStatus()) throw new AssertionError("Use -ea");
        FlowerJog j = new FlowerJog();
        assert j.update(0, false, 1, false, .06, false) == .06 && !j.active;
        assert j.update(1, true, 1, false, .06, false) == .065 && j.active;
        assert j.update(400, true, 1, false, .06, false) == .065;
        assert Math.abs(j.update(401, true, 1, false, .06, false) - .07) < 1e-6;
        assert Math.abs(j.update(450, true, 0, false, .06, false) - .07) < 1e-6;
        j.update(451, true, 0, true, .06, false);
        assert j.marked && Math.abs(j.lastMark - .07) < 1e-6;
        j.update(452, true, 0, true, .06, false);
        assert !j.marked;
        assert Math.abs(j.update(500, true, 1, false, .06, true) - .095) < 1e-6;
        assert Math.abs(j.update(1400, true, 1, false, .06, true) - .095) < 1e-6;
        assert Math.abs(j.update(1500, true, 1, false, .06, false) - .095) < 1e-6;
        j.update(1510, true, 0, false, .06, false);
        for (int i = 1; i <= 220; i++) j.update(1600+500*i, true, 1, false, .06, false);
        assert j.update(112000, true, 0, true, .06, false) == 1 && j.lastMark == 1;
        for (int i = 1; i <= 220; i++) j.update(112000+500*i, true, -1, false, .06, false);
        assert j.update(223000, true, 0, true, .06, false) == 0 && j.lastMark == 0;
        assert j.update(223001, false, 0, false, .06, false) == .06 && !j.active;
        assert j.update(223002, true, 0, false, .06, false) == .06;
        System.out.println("Flower manual controls passed");
    }
}
