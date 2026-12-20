package org.firstinspires.ftc.teamcode.robot;

/** Exercise the real aim tables for each alliance, including single-lane edge cases. */
public final class HiveShotChecks {
    public static void main(String[] args) {
        if (!HiveShotChecks.class.desiredAssertionStatus()) throw new AssertionError("Use -ea");
        for (ShooterAdapter.Alliance alliance : ShooterAdapter.Alliance.values()) {
            ShooterAdapter shooter = new ShooterAdapter(alliance);
            int nectarOnly = 0, pollenOnly = 0, dual = 0;
            for (int x = 24; x <= 120; x += 2) {
                for (int y = 0; y <= 144; y += 2) {
                    ShooterAdapter.Target t = shooter.hiveTargetForPosition(x, y);
                    if (t == null) continue;
                    for (int yaw = -180; yaw < 180; yaw += 30) {
                        ShooterAdapter.Shot n = shooter.solve(ShooterAdapter.Ball.NECTAR, t, x, y, yaw);
                        ShooterAdapter.Shot p = shooter.solve(ShooterAdapter.Ball.POLLEN, t, x, y, yaw);
                        ShooterAdapter.FirePlan three = shooter.planForLoad(t, x, y, yaw, 0, 3);
                        assert three.valid == n.valid;
                        if (n.valid) {
                            assert !three.pollen.valid && three.nectar.rpm > 0 && three.nectar.rpm == n.rpm;
                            assert three.mode == ShooterAdapter.FireMode.SEQUENTIAL;
                        }
                        assert shooter.planForLoad(t, x, y, yaw, 3, 0).valid == p.valid;
                        assert shooter.planForLoad(t, x, y, yaw, 1, 2).valid == (n.valid && p.valid);
                        if (n.valid && !p.valid) nectarOnly++;
                        if (p.valid && !n.valid) pollenOnly++;
                        if (p.valid && n.valid) dual++;
                    }
                }
            }
            ShooterAdapter.Target t = ShooterAdapter.Target.AUDIENCE_SIDE;
            assert !shooter.planForLoad(null, 80, 30, 90, 0, 3).valid;
            assert !shooter.planForLoad(t, 80, 30, 90, 0, 0).valid;
            assert !shooter.planForLoad(t, Double.NaN, 30, 90, 0, 3).valid;
            assert nectarOnly > 0 && pollenOnly > 0 && dual > 0;
            System.out.println(alliance + " nectar only=" + nectarOnly + " pollen only=" + pollenOnly + " both=" + dual);
        }
    }
}
