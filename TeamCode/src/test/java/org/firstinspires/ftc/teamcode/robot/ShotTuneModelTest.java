package org.firstinspires.ftc.teamcode.robot;

/** Desktop replay of the shot tuner arithmetic. No hardware or Android runtime. Run with java -ea. */
public final class ShotTuneModelTest {
    public static void main(String[] args) {
        poses();
        attribution();
        corrections();
        logging();
        persistence();
        System.out.println("ShotTuneModelTest OK");
    }

    private static void poses() {
        assert ShotTuneModel.POSES.length == 12;
        assert ShotTuneModel.POSES[0].x == 48 && ShotTuneModel.POSES[0].y == 24
                && ShotTuneModel.POSES[0].headingDeg == 90;
        double lo = 99, hi = 0;
        for (int i = 0; i < ShotTuneModel.POSES.length; i++) {
            ShotTuneModel.Pose p = ShotTuneModel.POSES[i];
            lo = Math.min(lo, p.rangeIn);
            hi = Math.max(hi, p.rangeIn);
            assert ShotTuneModel.rangeUsable(p.rangeIn) : "pose off table: " + p.index;
            assert Math.abs(p.turretDeg) <= 105 : "turret limit: " + p.index;
            assert p.index == i + 1 : "pose index out of order: " + p.index;
        }
        assert lo < 17.0 && hi > 43.0 : "span " + lo + "-" + hi;

        assert close(ShotTuneModel.mmPerRpm(30) * 50, 45);
        assert close(ShotTuneModel.mmPerRpm(42) * 50, 64);
        assert ShotTuneModel.mmPerRpm(36) > ShotTuneModel.mmPerRpm(30);
        assert close(ShotTuneModel.mmPerDegTurret(24), 11);
        assert close(ShotTuneModel.mmPerDegTurret(42), 19);
        assert ShotTuneModel.mmPerRpm(16) == ShotTuneModel.mmPerRpm(24);
        assert ShotTuneModel.mmPerRpm(46) == ShotTuneModel.mmPerRpm(42);

        assert !ShotTuneModel.rangeUsable(Double.NaN);
        assert !ShotTuneModel.rangeUsable(12.0);
        assert !ShotTuneModel.rangeUsable(50.0);
        assert ShotTuneModel.rangeUsable(29.6);
    }

    private static void attribution() {
        assert ShotTuneModel.attributableMm(30, 3000, 2880) < -80;
        assert ShotTuneModel.attributableMm(30, 3000, 2880) > -140;
        assert ShotTuneModel.attributableMm(42, 3000, 2880)
             < ShotTuneModel.attributableMm(30, 3000, 2880);
        assert Math.abs(ShotTuneModel.attributableMm(30, 3000, 3000)) < 1e-9;
        assert ShotTuneModel.attributableMm(30, 3000, 3100) > 0;

        // On target, whatever the pack is doing.
        assert ShotTuneModel.band(3000, 2990, 11.0) == ShotTuneModel.Band.CLEAN;
        assert ShotTuneModel.band(3000, 2940, 11.0) == ShotTuneModel.Band.CLEAN;   // exactly 0.98

        // Slow on a sagging pack: the pack is a real part of it.
        assert ShotTuneModel.band(3000, 2920, 11.0) == ShotTuneModel.Band.PACK_LOW;
        assert ShotTuneModel.band(3000, 2800, 10.8) == ShotTuneModel.Band.PACK_LOW;
        assert ShotTuneModel.band(3000, 2800, 10.0) == ShotTuneModel.Band.PACK_FLAT;

        // The 1 Jan field shot: 95.1% of 3200 on 12.14 V is NOT the battery.
        assert ShotTuneModel.band(3200, 3043, 12.14) == ShotTuneModel.Band.SHORTFALL;
        assert ShotTuneModel.band(3000, 2700, 12.5) == ShotTuneModel.Band.SHORTFALL;
        assert ShotTuneModel.band(3000, 2920, 11.5) == ShotTuneModel.Band.SHORTFALL;  // boundary

        // Only PACK_LOW credits the call to the pack; the other two slow bands correct nothing.
        assert !ShotTuneModel.blocksVertical(ShotTuneModel.Band.CLEAN);
        assert !ShotTuneModel.blocksVertical(ShotTuneModel.Band.PACK_LOW);
        assert ShotTuneModel.blocksVertical(ShotTuneModel.Band.PACK_FLAT);
        assert ShotTuneModel.blocksVertical(ShotTuneModel.Band.SHORTFALL);
        // The remedies differ, so the operator must be told which one this is.
        assert !ShotTuneModel.diagnosis(ShotTuneModel.Band.SHORTFALL)
                .equals(ShotTuneModel.diagnosis(ShotTuneModel.Band.PACK_FLAT));

        // A missing reading is absence of evidence, not evidence of a flat pack.
        assert ShotTuneModel.band(3000, 0, 12.0) == ShotTuneModel.Band.CLEAN;
        assert ShotTuneModel.band(3000, Double.NaN, 12.0) == ShotTuneModel.Band.CLEAN;
        assert ShotTuneModel.attributableMm(30, 3000, 0) == 0;
        assert ShotTuneModel.band(0, 2900, 12.0) == ShotTuneModel.Band.CLEAN;
        // An unmeasured pack must never absorb a shortfall nobody proved.
        assert ShotTuneModel.band(3000, 2800, 0) == ShotTuneModel.Band.SHORTFALL;
        assert ShotTuneModel.band(3000, 2800, Double.NaN) == ShotTuneModel.Band.SHORTFALL;
    }

    private static void corrections() {
        final double R = 30, T = -14.6;
        ShotTuneModel m = new ShotTuneModel();

        m.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.LEFT, false);
        assert m.offsetFor(R, T).rpm == 0;
        assert m.offsetFor(R, T).turretDeg < 0 : "left must steer negative";
        double afterLeft = m.offsetFor(R, T).turretDeg;
        assert Math.abs(afterLeft) > 5 && Math.abs(afterLeft) < 12 : afterLeft;

        m.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert m.offsetFor(R, T).turretDeg == afterLeft : "low must not touch turret";
        assert m.offsetFor(R, T).rpm > 90 && m.offsetFor(R, T).rpm < 130 : m.offsetFor(R, T).rpm;

        ShotTuneModel rep = new ShotTuneModel();
        rep.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        double once = rep.offsetFor(R, T).rpm;
        rep.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert rep.offsetFor(R, T).rpm > once : "a second miss still corrects";

        // A flat pack corrects nothing vertically - but a lateral call still stands, because a
        // slow wheel does not push a ball sideways.
        ShotTuneModel bat = new ShotTuneModel();
        bat.grade(R, T, 3000, 2800, 10.0, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.LEFT, false);
        assert bat.offsetFor(R, T).rpm == 0 : "flat pack must not move rpm";
        assert bat.offsetFor(R, T).turretDeg < 0 : "lateral still applies on a flat pack";

        // Same for a shortfall on a healthy pack: the table is wrong, more rpm will not fix it.
        ShotTuneModel sf = new ShotTuneModel();
        sf.grade(R, T, 3200, 3043, 12.14, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert sf.offsetFor(R, T).rpm == 0 : "a shortfall must not command more unreachable speed";

        ShotTuneModel par = new ShotTuneModel();
        par.grade(R, T, 3000, 2920, 11.0, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert par.offsetFor(R, T).rpm < once : "speed shortfall must absorb part of the call";
        assert par.offsetFor(R, T).rpm >= 0;

        ShotTuneModel lat = new ShotTuneModel();
        lat.grade(R, T, 3000, 2920, 11.0, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.LEFT, false);
        assert Math.abs(lat.offsetFor(R, T).turretDeg - afterLeft) < 1e-9;

        ShotTuneModel nil = new ShotTuneModel();
        nil.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, false);
        assert nil.offsetFor(R, T).rpm == 0 && nil.offsetFor(R, T).turretDeg == 0;

        ShotTuneModel st = new ShotTuneModel();
        assert st.stepMm(R, T) == 100;
        st.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, true);
        assert st.stepMm(R, T) == 50;
        st.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert st.stepMm(R, T) == 50 : "halving is permanent";

        assert ShotTuneModel.bucket(29.6, -14.6) != ShotTuneModel.bucket(29.0, 9.5);
        // Poses 3 and 9: same range and turret at different headings, by design.
        assert ShotTuneModel.bucket(33.2, 30.7) == ShotTuneModel.bucket(33.7, 25.4);
        ShotTuneModel sh = new ShotTuneModel();
        sh.grade(33.2, 30.7, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert sh.offsetFor(33.7, 25.4).rpm > 0 : "pose 9 must inherit pose 3's correction";

        ShotTuneModel off = new ShotTuneModel();
        off.grade(Double.NaN, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        off.grade(50.0, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
        assert off.offsetFor(R, T).rpm == 0;
    }

    private static void logging() {
        ShotTuneModel.Offset o = new ShotTuneModel.Offset();
        o.turretDeg = -2.0;
        o.rpm = 110;
        String line = ShotTuneModel.shotLine(1, 48.2, 23.7, 90.4, 29.6, "POLLEN", 3,
                -14.6, 73.4, 3041, o, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE,
                false, 11.74, 2914);
        assert line.startsWith("pose=1 ") : line;
        String[] keys = {"x=48.2", "y=23.7", "hdg=90.4", "range=29.6", "ball=POLLEN",
                "idx=3", "turret=-14.6", "hood=73.4", "rpm=3041", "toff=-2.0", "roff=110",
                "gv=low", "gh=none", "in=false", "volts=11.74", "hit=2914"};
        for (int i = 0; i < keys.length; i++) {
            assert line.contains(keys[i]) : "missing " + keys[i] + " in " + line;
        }
        assert !line.contains("ratio=") : "derived fields must not be logged";
        assert !line.contains("suspect") : "derived fields must not be logged";
        assert line.indexOf('\n') < 0 && line.indexOf(',') < 0 : "one line, key=value only";
        assert ShotTuneModel.shotLine(1, 48, 24, 90, 29.6, "POLLEN", 1, 0, 73, 3041, o,
                ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, true, 12.1, 0).contains("hit=0");
    }

    private static void persistence() {
        final double R = 30, T = -14.6;
        ShotTuneModel a = new ShotTuneModel();
        a.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.LEFT, false);
        a.grade(36, 17.4, 3000, 3000, 12.4, ShotTuneModel.Vert.HIGH, ShotTuneModel.Horiz.NONE, true);
        double rpm = a.offsetFor(R, T).rpm, turret = a.offsetFor(R, T).turretDeg;
        assert a.tunedCount() == 2;

        // A session's tuning survives a power cycle intact.
        ShotTuneModel b = new ShotTuneModel();
        assert b.load(a.export()) == 2;
        assert b.offsetFor(R, T).rpm == rpm;
        assert b.offsetFor(R, T).turretDeg == turret;
        assert b.offsetFor(36, 17.4).rpm == a.offsetFor(36, 17.4).rpm;
        // The halved step is part of the state: a pose that scored must not go back to 100 mm.
        assert b.stepMm(36, 17.4) == 50;
        assert b.stepMm(R, T) == 100;

        // Hood trim is saved and restored with everything else, and is never moved by a grade.
        ShotTuneModel h = new ShotTuneModel();
        h.offsetFor(R, T).hoodDeg = -1.5;
        h.grade(R, T, 3000, 3000, 12.4, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.LEFT, false);
        assert h.offsetFor(R, T).hoodDeg == -1.5 : "a grade must never move the hood";
        ShotTuneModel h2 = new ShotTuneModel();
        assert h2.load(h.export()) == 1;
        assert h2.offsetFor(R, T).hoodDeg == -1.5 : "hood trim must survive a reload";
        assert ShotTuneModel.shotLine(1, 48, 24, 90, 30, "POLLEN", 1, 0, 73, 3000,
                h.offsetFor(R, T), ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE,
                true, 12.1, 3000).contains("hoff=-1.5");

        // A file written before the hood trim existed still loads; hood simply comes back zero.
        ShotTuneModel old = new ShotTuneModel();
        assert old.load(ShotTuneModel.bucket(R, T) + " -7.7 111.1 1") == 1 : "4-field format";
        assert old.offsetFor(R, T).rpm > 0 && old.offsetFor(R, T).hoodDeg == 0;

        // Untouched buckets are not written out, so the file stays small and readable.
        ShotTuneModel empty = new ShotTuneModel();
        empty.offsetFor(R, T);
        assert empty.export().isEmpty();

        // The OpMode prepends a "station N" line. Two fields, so load must skip it and still read
        // the offsets under it - otherwise remembering the station would cost the tuning.
        ShotTuneModel st2 = new ShotTuneModel();
        assert st2.load("station 2\n" + a.export()) == 2 : "station line must not eat the offsets";
        assert st2.offsetFor(R, T).rpm == rpm;

        // A file truncated or corrupted by a power loss must not stop the next session.
        ShotTuneModel tolerant = new ShotTuneModel();
        assert tolerant.load(null) == 0;
        assert tolerant.load("") == 0;
        assert tolerant.load("garbage\n30000 x y 1\n\n") == 0;
        String key = String.valueOf(ShotTuneModel.bucket(R, T));
        assert tolerant.load(key + " -7.7 111.1 1\nhalf-written") == 1;
        assert tolerant.offsetFor(R, T).rpm > 0 : "the good line still loads";
        assert tolerant.load(key + " NaN 5 0") == 0 : "NaN must never reach an offset";
        assert tolerant.offsetFor(R, T).rpm > 0 : "a NaN line must not wipe a good one";
    }

    private static boolean close(double a, double b) { return Math.abs(a - b) < 0.5; }
}
