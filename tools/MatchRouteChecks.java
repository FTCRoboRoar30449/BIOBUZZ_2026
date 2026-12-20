package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.MatchRoute.Phase.*;

/** Host tests for the route, independent of Pedro and the FTC event loop. */
public final class MatchRouteChecks {
    private static void arrived(MatchRoute r, double t) {
        r.tick(t, false,true,true,false,false,false);
        r.tick(t+.25, false,true,true,false,false,false);
    }
    public static void main(String[] args) {
        if (!MatchRouteChecks.class.desiredAssertionStatus()) throw new AssertionError("Use -ea");
        MatchRoute shortPath = new MatchRoute(true,true,false,500);
        arrived(shortPath,1);
        shortPath.tick(1.749,false,true,true,true,false,false);
        assert shortPath.phase == SETTLE;
        shortPath.tick(1.75,false,true,true,true,false,false);
        assert shortPath.phase == SHOOT;

        // Movement restarts the pause. The turret must still be homed.
        shortPath = new MatchRoute(true,true,false,500);
        arrived(shortPath,1);
        shortPath.tick(1.5,false,true,false,true,false,false);
        shortPath.tick(1.75,false,true,true,true,false,false);
        shortPath.tick(2.249,false,true,true,true,false,false);
        assert shortPath.phase == SETTLE;
        shortPath.tick(2.25,false,true,true,false,false,false);
        assert shortPath.phase == SETTLE;
        shortPath.tick(2.275,false,true,true,true,false,false);
        assert shortPath.phase == SHOOT;

        shortPath = new MatchRoute(true,true,false,500);
        arrived(shortPath,1);
        shortPath.tick(1.4,false,false,true,true,false,false);
        assert shortPath.phase == ABORT;
        System.out.println("PASS short-path 500 ms pause, motion reset, turret and pose guards");
        for (boolean shoot : new boolean[]{false,true}) for (boolean park : new boolean[]{false,true}) {
            MatchRoute r = new MatchRoute(shoot,park);
            r.tick(.1,true,true,true,false,false,false);
            r.tick(.5,false,true,false,false,false,false);
            assert r.phase == LEAVE;
            arrived(r,1);
            if (shoot) {
                assert r.phase == SETTLE;
                r.tick(1.5,false,true,true,false,false,false);
                assert r.phase == SETTLE;
                r.tick(2.25,false,true,true,true,false,false);
                assert r.phase == SHOOT;
                r.tick(4,false,true,true,true,true,false);
            }
            if (park) {
                assert r.phase == CLEAR;
                arrived(r,6);
                assert r.phase == PARK;
                arrived(r,10);
            }
            assert r.phase==DONE;
        }
        MatchRoute r = new MatchRoute(true,true);
        r.tick(6,true,false,false,false,false,false);
        assert r.phase==ABORT;
        r = new MatchRoute(true,true); arrived(r,1);
        r.tick(2,false,true,true,true,false,true);
        assert r.phase==CLEAR;
        r = new MatchRoute(true,true); arrived(r,1);
        r.tick(4.5,false,true,true,false,false,false);
        assert r.phase==ABORT;
        r = new MatchRoute(true,true); arrived(r,1);
        r.tick(2,false,true,true,true,false,false);
        r.tick(7,false,true,true,true,false,false);
        assert r.phase==CLEAR;
        r.tick(28,true,false,false,true,false,false);
        assert r.phase==ABORT;
        r = new MatchRoute(true,true); arrived(r,1);
        r.tick(2,false,true,true,true,false,false);
        r.tick(3,false,false,true,true,false,false);
        assert r.phase==ABORT;
        for (boolean dry : new boolean[]{true,false}) {
            for (boolean via : new boolean[]{true,false}) {
                MatchRoute fixed = new MatchRoute(!dry,true,via);
                arrived(fixed,1);
                if (!dry) {
                    assert fixed.phase==SETTLE;
                    fixed.tick(2,false,true,true,true,false,false);
                    assert fixed.phase==SHOOT;
                    fixed.tick(4,false,true,true,true,false,false);
                    assert fixed.phase==SHOOT;
                    fixed.tick(4.5,false,true,true,true,true,false);
                }
                if (via) {
                    assert fixed.phase==CLEAR;
                    arrived(fixed,6);
                }
                assert fixed.phase==PARK;
                arrived(fixed,9);
                assert fixed.phase==DONE;
            }
        }
        r = new MatchRoute(true,true,false);
        arrived(r,1);
        r.tick(2,false,true,true,true,false,true);
        assert r.phase==PARK;
        r.abort(3,"Lost odometry");
        arrived(r,4);
        assert r.phase==ABORT;
        System.out.println("PASS match options, direct and via-clear parking, dry runs, wrong cell, timeouts, pose loss, cutoff");
    }
}
