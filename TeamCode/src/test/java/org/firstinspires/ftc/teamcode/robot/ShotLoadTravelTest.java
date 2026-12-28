package org.firstinspires.ftc.teamcode.robot;

/** Replays the under-travel seen before the first Pollen and Nectar balls fell out. */
public final class ShotLoadTravelTest {
    public static void main(String[] args) {
        IntakeController.ShotLoad load = new IntakeController.ShotLoad();
        int target = IntakeController.ShotLoad.MULTI_MIN_REVERSE_TICKS;
        load.start(1000, 0, target);
        assert !load.elapsed(1400, -625); // Four Pollen: time elapsed, but too little travel.
        assert load.elapsed(1600, -860);
        assert !load.shortReverse(1600, -860);
        load.cancel();

        load.start(2000, 2130, target);
        assert !load.elapsed(2400, 1678); // Three Nectar: only 452 ticks backward.
        assert load.elapsed(2800, 1270);
        assert !load.shortReverse(2800, 1270);
        load.cancel();

        load.start(3000, 0, target);
        assert !load.elapsed(3400, -600);
        assert load.elapsed(4100, -600);
        assert load.shortReverse(4100, -600); // Never spin up if the belt cannot retract.
        load.cancel();

        int stationThree = IntakeController.ShotLoad.STATION_THREE_NECTAR_MIN_REVERSE_TICKS;
        load.start(4200, 0, stationThree);
        assert !load.elapsed(4900, -1050); // The former 850-tick load is insufficient here.
        assert load.elapsed(5050, -1210);
        assert !load.shortReverse(5050, -1210);
        load.cancel();

        load.start(5000, 0, 0);
        assert !load.elapsed(5399, -10);
        assert load.elapsed(5400, -10); // Single-ball behavior stays time based.
        assert HiveGuard.multiNectarBedSeated(6.36,6.36);
        assert !HiveGuard.multiNectarBedSeated(25.16,6.36);
        assert !HiveGuard.multiNectarBedSeated(Double.NaN,6.36);
        System.out.println("Shot load travel gate PASS");
    }
}
