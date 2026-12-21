package org.firstinspires.ftc.teamcode.calibration.robot;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.EnumMap;

/** One lane of a manual shot or a two-lane drive-and-shoot sequence. */
public final class HiveVolley {
    public static final String CSV="HiveShots.csv";

    enum Preset {
        POLLEN_CLOSE(false), POLLEN_FAR(false), NECTAR_CLOSE(true), NECTAR_FAR(true);

        final boolean nectar;
        Preset(boolean nectar) { this.nectar=nectar; }
    }

    // G2 uses only RPM and hood. G1 also uses the calibrated pose and pivot.
    static EnumMap<Preset,Settings> readSettings(InputStream input) throws IOException {
        EnumMap<Preset,Settings> table=new EnumMap<>(Preset.class);
        try (BufferedReader rows=new BufferedReader(new InputStreamReader(input,StandardCharsets.UTF_8))) {
            if (!"preset,range_in,rpm,hood_deg,red_x_in,y_in,heading_deg,auto_pivot_deg".equals(rows.readLine()))
                throw new IOException("Check CSV header");
            String line;
            while ((line=rows.readLine())!=null) {
                if (line.trim().isEmpty()) continue;
                String[] fields=line.split(",",-1);
                if (fields.length!=8) throw new IOException("Expected eight columns");
                Preset p=Preset.valueOf(fields[0].trim());
                double inches=Double.parseDouble(fields[1]);
                int rpm=Integer.parseInt(fields[2].trim());
                double hood=Double.parseDouble(fields[3]);
                double x=Double.parseDouble(fields[4]), y=Double.parseDouble(fields[5]);
                double heading=Double.parseDouble(fields[6]), pivot=Double.parseDouble(fields[7]);
                if (!Double.isFinite(inches) || inches<=0 || rpm<1000 || rpm>6500
                        || !(x>=0 && x<=144 && y>=0 && y<=144)
                        || !(Math.abs(heading)<=360 && Math.abs(pivot)<=105)
                        || !Double.isFinite(hood) || hood<HoodMap.HOOD_MIN_DEG || hood>HoodMap.HOOD_MAX_DEG)
                    throw new IOException("Invalid settings for "+p);
                if (table.put(p,new Settings(p,inches,rpm,hood,x,y,heading,pivot))!=null)
                    throw new IOException("Duplicate "+p);
            }
        } catch (IllegalArgumentException e) {
            throw new IOException("Invalid preset name or number",e);
        }
        if (table.size()!=Preset.values().length) throw new IOException("Missing shot preset");
        return table;
    }

    /** Autonomous uses the same straight pollen row as a single G2 Y press. */
    public static Settings readAutoShot(InputStream input) throws IOException {
        Settings close=readSettings(input).get(Preset.POLLEN_CLOSE);
        if (close.headingDeg!=90 || close.autoPivot!=0 || close.inches!=22)
            throw new IOException("Expected straight 22-inch POLLEN_CLOSE");
        return close;
    }

    // Per OpMode, so an INIT experiment cannot leak into another match.
    public static final class Settings {
        final Preset preset;
        final double inches, headingDeg, autoPivot;
        public final double redX, y;
        int rpm;
        double hood;

        private Settings(Preset preset, double inches, int rpm, double hood,
                         double redX, double y, double headingDeg, double autoPivot) {
            this.preset=preset;
            this.inches=inches;
            this.rpm=rpm;
            this.hood=hood;
            this.redX=redX;
            this.y=y;
            this.headingDeg=headingDeg;
            this.autoPivot=autoPivot;
        }

        void adjust(int rpmSteps, int hoodSteps) {
            rpm=Math.max(1000,Math.min(6500,rpm+50*rpmSteps));
            hood=HoodMap.clampHood(hood+.5*hoodSteps);
        }

        @Override public String toString() {
            return preset+" "+inches+" in | "+rpm+" RPM | "+hood+" deg";
        }
    }

    private static final long BACK_MS=180, BRAKE_MS=150, READY_MS=120;
    private static final long SPIN_MS=9000, MAX_MS=20000;
    private static final int BACK_TICKS=65;
    private static final double BACK_POWER=.25;

    final Preset preset;
    final int rpm;
    final double hood;
    final long feedMs;
    private long start=-1, last, brake=-1, readySince=-1, feedingMs;
    private int originalTicks;
    double power;
    boolean finished, failed;
    String note="Starting";

    HiveVolley(Settings settings, long durationMs) {
        preset=settings.preset;
        rpm=settings.rpm;
        hood=settings.hood;
        feedMs=Math.max(150,Math.min(2500,durationMs));
    }

    void stop(String reason) {
        power=0;
        finished=failed=true;
        note=reason;
    }

    // Monotonic milliseconds. Only count time actually commanded forward.
    void step(long now, int ticks, boolean atSpeed) {
        if (finished) return;
        if (start<0) {
            start=last=now;
            originalTicks=ticks;
        }
        if (now<last || now-start>=MAX_MS) { stop("Shot timeout"); return; }
        if (power>0) feedingMs+=now-last;
        last=now;
        power=0;
        if (feedingMs>=feedMs) {
            finished=true;
            note="Timed feed complete";
            return;
        }
        if (brake<0) {
            if (now-start<BACK_MS && Math.abs((long)ticks-originalTicks)<BACK_TICKS) {
                power=-BACK_POWER;
                note="Backing indexer";
                return;
            }
            brake=now;
        }
        if (now-brake<BRAKE_MS) { note="Belt stopped"; return; }
        if (feedingMs==0 && now-start>=SPIN_MS) { stop("Spin timeout - check RPM"); return; }
        if (!atSpeed) {
            readySince=-1;
            note="Waiting for RPM";
            return;
        }
        if (readySince<0) readySince=now;
        if (now-readySince<READY_MS) { note="Confirming RPM"; return; }
        power=1;
        note="Feeding";
    }
}
