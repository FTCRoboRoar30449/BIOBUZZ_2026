package org.firstinspires.ftc.teamcode.calibration.robot;

import java.io.*;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter.*;

/** Field inches. Each accepted hit stores corrections to the solver, never a fixed world aim. */
final class BoxCalibration {
    static final int SIZE = 6;
    static final String FILE = "HiveBoxes-v1.csv";
    static final String HEADER = "time_ms,alliance,ball,box,result,x,y,heading,range,base_rpm,base_hood,base_turret,rpm,hood,turret,measured_rpm,measured_turret";
    // Stand results are local to their actual pose. Never count them as six-box samples.
    private final Sample[][][] stands = new Sample[2][2][6];
    private final Sample[][][] hits = new Sample[2][2][SIZE];

    static double x(Alliance a, int i) {
        double red = i % 3 == 0 ? 38 : i % 3 == 1 ? 54 : 78;
        return a == Alliance.RED ? red : 144 - red;
    }
    static double y(int i) { return i < 3 ? 16 : 32; }

    private static class Sample {
        double x,y,heading;
        final double range, rpm, hood, pivot;
        Sample(double d, double r, double h, double p) {
            range = d; rpm = r; hood = h; pivot = p;
        }
    }

    int count(Alliance a, Ball b) {
        int n = 0;
        for (Sample s : hits[a.ordinal()][b.ordinal()]) if (s != null) n++;
        return n;
    }

    boolean done(Alliance a, Ball b, int i) { return hits[a.ordinal()][b.ordinal()][i] != null; }

    static String row(Alliance a, Ball b, int box, String result, double px, double py, double heading,
                      Shot base, Shot cmd, double rpm, double turret) {
        return String.format(Locale.US,
                "%d,%s,%s,%d,%s,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f",
                System.currentTimeMillis(), a, b, box+1, result, px, py, heading, base.rangeIn,
                base.rpm, base.hoodDeg, base.turretDeg, cmd.rpm, cmd.hoodDeg, cmd.turretDeg, rpm, turret);
    }

    private void accept(String line) {
        String[] c = line.split(",");
        if (c.length != 17 || !"HIT".equals(c[4])) return;
        try {
            Alliance a = Alliance.valueOf(c[1]);
            Ball b = Ball.valueOf(c[2]);
            int i = Integer.parseInt(c[3])-1;
            if (i < 0 || i >= PracticeDrive.MARKS) return;
            double[] v = new double[15];
            for (int k=5; k<=14; k++) {
                v[k] = Double.parseDouble(c[k]);
                if (!Double.isFinite(v[k])) return;
            }
            if (PracticeDrive.recordIndex(i,a,v[5],v[6]) < 0 || v[8]<15 || v[8]>46
                    || Math.abs(v[12]-v[9])>500.01 || Math.abs(v[13]-v[10])>6.01
                    || Math.abs(v[14]-v[11])>10.01) return;
            Sample sample=new Sample(v[8],v[12]-v[9],v[13]-v[10],v[14]-v[11]);
            sample.x=v[5]; sample.y=v[6]; sample.heading=v[7];
            if(i<SIZE) hits[a.ordinal()][b.ordinal()][i]=sample;
            else stands[a.ordinal()][b.ordinal()][i-SIZE]=sample;
        } catch (IllegalArgumentException ignored) { /* partial row after a disconnect */ }
    }

    boolean saved(Alliance a,Ball b,int i) {
        return i<SIZE ? done(a,b,i) : stands[a.ordinal()][b.ordinal()][i-SIZE]!=null;
    }

    Shot practice(Alliance a,Ball b,int i,double x,double y,double heading,Shot raw) {
        Sample sample=i<SIZE ? hits[a.ordinal()][b.ordinal()][i] : stands[a.ordinal()][b.ordinal()][i-SIZE];
        if (sample!=null && Math.hypot(x-sample.x,y-sample.y)<=1.0
                && Math.abs(ShooterAdapter.wrap180(heading-sample.heading))<=2)
            return adjust(b,raw,sample.rpm,sample.hood,sample.pivot);
        return predict(a,b,raw);
    }

    void load(File file) throws IOException {
        if (!file.isFile()) return;
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) accept(line);
        }
    }

    void save(File file, String line) throws IOException {
        File dir = file.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) throw new IOException("log folder unavailable");
        boolean empty = file.length() == 0;
        try (FileWriter out = new FileWriter(file,true)) {
            if (empty) out.write(HEADER + "\n");
            out.write(line + "\n");
        }
        accept(line);
    }

    // Same physical barrels on both alliances. Recompute bearing from the live pose,
    // then interpolate only the residual in the actuator's own coordinate system.
    Shot predict(Alliance a, Ball b, Shot raw) {
        if (!raw.valid) return raw;
        Alliance other = a == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        Alliance source = count(a,b)==SIZE ? a : other;
        if (count(source,b)!=SIZE) return raw;
        Sample low=null, high=null;
        for (Sample s : hits[source.ordinal()][b.ordinal()]) {
            if (s.range<=raw.rangeIn && (low==null || s.range>low.range)) low=s;
            if (s.range>=raw.rangeIn && (high==null || s.range<high.range)) high=s;
        }
        // Fade back to factory values just outside the measured distances.
        if (low==null) low=new Sample(high.range-3,0,0,0);
        if (high==null) high=new Sample(low.range+3,0,0,0);
        if (raw.rangeIn<low.range || raw.rangeIn>high.range) return raw;
        double f=high.range==low.range ? 0 : (raw.rangeIn-low.range)/(high.range-low.range);
        return adjust(b,raw,low.rpm+(high.rpm-low.rpm)*f,low.hood+(high.hood-low.hood)*f,
                low.pivot+(high.pivot-low.pivot)*f);
    }

    static Shot adjust(Ball b, Shot raw, double rpm, double hood, double pivot) {
        if (!raw.valid) return raw;
        double h = raw.hoodDeg+hood;
        h = b==Ball.POLLEN ? HoodMap.clampPollen(h) : HoodMap.clampNectar(h);
        return new Shot(true,raw.turretDeg+pivot,h,Math.max(100,Math.min(6500,raw.rpm+rpm)),
                raw.rangeIn,raw.bearingDeg,raw.confidencePct);
    }
}
