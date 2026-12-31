package org.firstinspires.ftc.teamcode.robot;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import org.firstinspires.ftc.teamcode.field.RedStations;

/** Explicit Pedro-pose trial commands. Blank result cells never count as hits. */
final class CellShotTable {
    private static final String SINGLE_HEADER="ball,mode,x,y,heading,hood,rpm,turret,"
            +"turret_meas,fired,missed,ticks_s,planned,volts_start,volts_min,actual_x,"
            +"actual_y,actual_heading,physical_confirmed,grades,notes,station,planned_p,planned_n";
    private static final String DUAL_HEADER="ball,mode,x,y,heading,p_hood,p_rpm,n_hood,n_rpm,"
            +"turret,p_fired,p_missed,n_fired,n_missed,planned_p,planned_n,volts_start,"
            +"volts_min,actual_x,actual_y,actual_heading,physical_confirmed,p_grades,"
            +"n_grades,notes,station";
    static final class Row {
        final String source, mode;
        final double x, y, heading, turret;
        final ShotPlanner.Shot pollen, nectar;
        final boolean confirmed,finalSeed;
        final int plannedP,plannedN;
        final int station;

        Row(String source, String mode, double x, double y, double heading, double turret,
            ShotPlanner.Shot pollen, ShotPlanner.Shot nectar, boolean confirmed,boolean finalSeed,
            int plannedP,int plannedN,int station) {
            this.source=source; this.mode=mode; this.x=x; this.y=y; this.heading=heading;
            this.turret=turret; this.pollen=pollen; this.nectar=nectar;
            this.confirmed=confirmed;this.finalSeed=finalSeed;
            this.plannedP=plannedP;this.plannedN=plannedN;
            this.station=station;
        }
    }

    private final List<Row> rows=new ArrayList<>();

    static CellShotTable load(InputStream single, InputStream dual) throws IOException {
        CellShotTable table=new CellShotTable();
        table.read(single, false);
        table.read(dual, true);
        return table;
    }

    private void read(InputStream input, boolean dual) throws IOException {
        try (BufferedReader reader=new BufferedReader(new InputStreamReader(input, StandardCharsets.UTF_8))) {
            String line;
            int number=0;
            boolean headerSeen=false;
            while ((line=reader.readLine())!=null) {
                number++;
                if (line.isEmpty() || line.startsWith("#")) continue;
                if (line.startsWith("ball,")) {
                    if (!line.equals(dual?DUAL_HEADER:SINGLE_HEADER))
                        throw new IOException("CellShot header differs from code at line "+number);
                    headerSeen=true;
                    continue;
                }
                if (!headerSeen) throw new IOException("CellShot header missing");
                try {
                    String[] c=fields(line);
                    if (dual) {
                        if (c.length!=26 || !"BOTH".equals(c[0]) || !"SIMULTANEOUS".equals(c[1]))
                            throw new IllegalArgumentException("dual columns");
                        double x=number(c[2]),y=number(c[3]),h=number(c[4]);
                        double ph=number(c[5]),pr=number(c[6]),nh=number(c[7]),nr=number(c[8]);
                        double t=number(c[9]);
                        boolean confirmed=complete(c[10],c[11],c[14])
                                && complete(c[12],c[13],c[15]) && yes(c[21]);
                        int pc=count(c[14]),nc=count(c[15]),station=station(c[25],x,y,h);
                        if (pc<1 || nc<1 || pc+nc>4 || nc>3)
                            throw new IllegalArgumentException("dual load");
                        rows.add(new Row("dual:"+number,"SIMULTANEOUS",x,y,h,t,
                                shot(t,ph,pr),shot(t,nh,nr),confirmed,finalSeed(c[24]),pc,nc,station));
                    } else {
                        if (c.length!=24 || !("POLLEN".equals(c[0]) || "NECTAR".equals(c[0]))
                                || !("MAGAZINE".equals(c[1]) || "SINGLE".equals(c[1])
                                    || "SEQUENTIAL".equals(c[1])))
                            throw new IllegalArgumentException("single columns");
                        if (c[5].isEmpty() || c[6].isEmpty() || c[7].isEmpty()) continue;
                        double x=number(c[2]),y=number(c[3]),h=number(c[4]);
                        double hood=number(c[5]),rpm=number(c[6]),t=number(c[7]);
                        boolean confirmed=c.length>18
                                && complete(c[9],c[10],c[12]) && yes(c[18]);
                        boolean pollen="POLLEN".equals(c[0]);
                        int pc=count(c[22]),nc=count(c[23]),station=station(c[21],x,y,h);
                        boolean loadValid="SEQUENTIAL".equals(c[1]) ? pc>0 && nc>0
                                : pollen ? pc>0 && nc==0 : pc==0 && nc>0;
                        if (pc+nc<1 || pc+nc>4 || nc>3
                                || !loadValid
                                || count(c[12])!=(pollen?pc:nc))
                            throw new IllegalArgumentException("single/sequential load");
                        rows.add(new Row("single:"+number,c[1],x,y,h,t,
                                pollen?shot(t,hood,rpm):null,pollen?null:shot(t,hood,rpm),confirmed,
                                finalSeed(c[20]),
                                pc,nc,station));
                    }
                } catch (NumberFormatException e) {
                    throw new IOException("Invalid CellShot number at line "+number, e);
                } catch (IllegalArgumentException e) {
                    throw new IOException("Invalid CellShot row at line "+number+": "+e.getMessage(), e);
                }
            }
            if (!headerSeen) throw new IOException("CellShot header missing");
        }
    }

    private static String[] fields(String line) {
        ArrayList<String> values=new ArrayList<>();
        StringBuilder value=new StringBuilder();
        boolean quoted=false;
        for (int i=0;i<line.length();i++) {
            char c=line.charAt(i);
            if (c=='"') {
                if (quoted && i+1<line.length() && line.charAt(i+1)=='"') {
                    value.append('"');i++;
                } else quoted=!quoted;
            } else if (c==',' && !quoted) {
                values.add(value.toString());value.setLength(0);
            } else value.append(c);
        }
        if (quoted) throw new IllegalArgumentException("unclosed CSV quote");
        values.add(value.toString());
        return values.toArray(new String[0]);
    }

    private static int count(String text) {
        double value=number(text);
        if (value<0 || value>4 || value!=Math.rint(value))
            throw new NumberFormatException("Invalid ball count "+text);
        return (int)value;
    }

    private static int station(String text,double x,double y,double heading) {
        if (text.isEmpty()) return 0;
        int station=countStation(text);
        if (!RedStations.matches(station,x,y,heading))
            throw new IllegalArgumentException("CSV station pose differs from code station "+station);
        return station;
    }

    private static int countStation(String text) {
        double value=number(text);
        if (value<1 || value>RedStations.size() || value!=Math.rint(value))
            throw new NumberFormatException("Invalid station "+text);
        return (int)value;
    }

    private static double number(String text) {
        double value=Double.parseDouble(text);
        if (!Double.isFinite(value)) throw new NumberFormatException(text);
        return value;
    }
    private static boolean complete(String fired,String missed,String planned) {
        if (fired.isEmpty() || missed.isEmpty() || planned.isEmpty()) return false;
        return number(fired)>=number(planned) && number(planned)>0 && number(missed)==0;
    }
    private static boolean yes(String text) { return "YES".equalsIgnoreCase(text.trim()); }
    private static boolean finalSeed(String notes) { return notes.startsWith("FINAL SEED "); }
    private static ShotPlanner.Shot shot(double turret,double hood,double rpm) {
        if (!(Math.abs(turret)<=105 && hood>=HoodMap.HOOD_MIN_DEG
                && hood<=HoodMap.HOOD_MAX_DEG && rpm>=100 && rpm<=6500))
            throw new IllegalArgumentException("command outside limits");
        return new ShotPlanner.Shot(true,turret,hood,rpm,0,0,0);
    }

    Row nearest(double x,double y,double heading,boolean dual,int lane,int pollen,int nectar) {
        return nearest(x,y,heading,dual,lane,pollen,nectar,null);
    }

    Row nearest(double x,double y,double heading,boolean dual,int lane,int pollen,int nectar,
                String preferredMode) {
        Row best=null;
        double bestScore=Double.POSITIVE_INFINITY;
        for (Row row:rows) {
            if (dual != "SIMULTANEOUS".equals(row.mode)) continue;
            if (!dual && (lane==0?row.pollen:row.nectar)==null) continue;
            double distance=Math.hypot(x-row.x,y-row.y);
            double turn=Math.abs(ShotPlanner.wrap180(heading-row.heading));
            if (distance>2 || turn>4) continue;
            double loadPenalty=(pollen>0 && row.plannedP!=pollen?1000:0)
                    +(nectar>0 && row.plannedN!=nectar?1000:0);
            double score=distance+turn*.25+loadPenalty+(row.confirmed?0:100)
                    +(preferredMode!=null && !preferredMode.equals(row.mode)?500:0);
            if (score<bestScore) { best=row; bestScore=score; }
        }
        return best;
    }

    /** One entry per distinct CSV target/load, in spreadsheet order. */
    List<Row> viewRows(boolean dual,int lane) {
        return viewRows(dual,lane,null);
    }

    List<Row> viewRows(boolean dual,int lane,String mode) {
        LinkedHashMap<String,Row> view=new LinkedHashMap<>();
        for (Row row:rows) {
            if (dual != "SIMULTANEOUS".equals(row.mode)) continue;
            if (!dual && (lane==0?row.pollen:row.nectar)==null) continue;
            if (!dual && mode!=null && !mode.equals(row.mode)) continue;
            String key=row.mode+":"+row.x+":"+row.y+":"+row.heading+":"
                    +row.plannedP+":"+row.plannedN;
            Row previous=view.get(key);
            if (previous==null || (!previous.confirmed && row.confirmed)) view.put(key,row);
        }
        return new ArrayList<>(view.values());
    }
}
