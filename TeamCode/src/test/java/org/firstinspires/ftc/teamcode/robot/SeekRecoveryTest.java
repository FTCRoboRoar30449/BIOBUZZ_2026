package org.firstinspires.ftc.teamcode.robot;

/** Standalone sensor replay. Run with java -ea. No hardware or Android runtime required. */
public final class SeekRecoveryTest {
    private final IntakeController intake = new IntakeController();

    private void poll(long time, double left, double right, int color, boolean rb) {
        intake.distances(left, right, 50, 55);
        intake.recoverSeek(time, rb, color);
        int result = intake.update(time, true, color, 2, 0, 2, 1, 0, 0, 1000);
        assert result == 0 : "No bed edge, no inventory update";
    }

    public static void main(String[] args) {
        SeekRecoveryTest s = new SeekRecoveryTest();
        s.poll(0, 62, 35, 0, true);
        s.poll(40, 61, 17, 0, true);
        s.poll(100, 14, 21, 2, true);
        s.poll(180, 59, 32, 0, true);
        s.poll(350, 59, 32, 0, true);
        assert s.intake.waiting();
        s.poll(380, 59, 32, 0, true);
        assert !s.intake.waiting() && s.intake.roller == 1 && s.intake.belt == 0;
        s.poll(410, 42, 32, 0, true);
        s.poll(450, 42, 32, 0, true);
        s.poll(1349, 42, 32, 0, true);
        assert s.intake.waiting() && s.intake.roller == 0;
        s.poll(1350, 42, 32, 0, true);
        assert s.intake.busy() && s.intake.roller == -IntakeController.REJECT_POWER;
        assert s.intake.belt == 0 && s.intake.wheels == 0;
        s.poll(2050, 42, 32, 0, true);
        s.poll(3100, 42, 32, 0, true);
        assert s.intake.rejected == 1 && s.intake.waiting() && s.intake.roller == 0;
        s.poll(3200, 60, 30, 0, true);
        s.poll(3400, Double.NaN, 30, 0, true);
        assert s.intake.waiting();
        s.poll(3500, 60, 30, 0, true);
        s.poll(3700, 60, 30, 0, true);
        assert !s.intake.waiting() && !s.intake.busy() && !s.intake.active();
        s.intake.cancel();
        s.poll(4000, 62, 35, 0, false);
        s.poll(4100, 42, 32, 0, false);
        s.poll(4200, 42, 32, 0, false);
        s.poll(6000, 42, 32, 0, false);
        assert s.intake.waiting() && s.intake.rejected == 1;
        s.poll(6100, 42, 32, 1, true);
        assert s.intake.waiting(); // The first sample closed the previous vote.
        s.poll(6200, 42, 32, 1, true);
        s.poll(6300, 42, 32, 1, true);
        assert s.intake.busy() && s.intake.rejected == 1;
        // Recorded second episode: left obstructed at startup, right crossed then cleared.
        s.intake.cancel();
        s.poll(7000, 14, 31, 0, true);
        s.poll(7100, 14, 17, 0, true);
        s.poll(7200, 19, 26, 0, true);
        s.poll(8100, 19, 26, 0, true);
        assert s.intake.busy() && s.intake.roller < 0;
        s.poll(8800, 61, 31, 0, true);
        assert s.intake.waiting();
        s.poll(8840, 61, 31, 0, true);
        s.poll(9040, 61, 31, 0, true);
        assert !s.intake.waiting() && s.intake.roller == 1;
        System.out.println("Seek recovery, invalid sensor, one retry, normal intake and color vote passed");
    }
}
