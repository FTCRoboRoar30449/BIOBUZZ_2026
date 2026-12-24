package org.firstinspires.ftc.teamcode.robot;

import java.io.File;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.nio.charset.StandardCharsets;
import java.util.zip.CRC32;

/** Optional RED practice checkpoint. Always require an explicit selection in INIT. */
final class PracticePose {
    final double x,y,heading;
    final long time;
    static final String INVALID="NO_STATIONARY_POSE";
    static File file(File root) { return new File(root,"last-pose.txt"); }

    PracticePose(double x,double y,double heading,long time) {
        this.x=x; this.y=y; this.heading=heading; this.time=time;
    }
    static boolean inField(double x,double y,double heading) {
        return x>=0 && x<=144 && y>=0 && y<=144 && Double.isFinite(heading);
    }
    String encode() {
        String data="RED1,"+x+","+y+","+heading+","+time;
        CRC32 sum=new CRC32();
        sum.update(data.getBytes(StandardCharsets.UTF_8));
        return data+","+sum.getValue();
    }
    static PracticePose read(File root) {
        File file=file(root);
        if (!file.isFile() || file.length()>256) return null;
        try (RandomAccessFile input=new RandomAccessFile(file,"r")) {
            byte[] bytes=new byte[(int)input.length()];
            input.readFully(bytes);
            String text=new String(bytes,StandardCharsets.UTF_8);
            String[] fields=text.split(",");
            if (fields.length!=6) return null;
            PracticePose p=new PracticePose(Double.parseDouble(fields[1]),Double.parseDouble(fields[2]),
                    Double.parseDouble(fields[3]),Long.parseLong(fields[4]));
            return inField(p.x,p.y,p.heading) && p.encode().equals(text)?p:null;
        } catch (IOException | NumberFormatException error) { return null; }
    }

    static final class Tracker {
        private long since=-1;
        private PracticePose last;
        private boolean invalid;
        String invalidate() {
            since=-1;
            last=null;
            if (invalid) return null;
            invalid=true;
            return INVALID;
        }
        String observe(long ms,double x,double y,double heading,boolean still) {
            if (!still || !inField(x,y,heading)) return invalidate();
            if (since<0) {
                String change=invalidate();
                since=ms;
                return change;
            }
            if (ms-since<500) return null;
            if (last!=null && Math.hypot(x-last.x,y-last.y)<.1
                    && Math.abs(Math.IEEEremainder(heading-last.heading,360))<.2) return null;
            invalid=false;
            last=new PracticePose(x,y,heading,System.currentTimeMillis());
            return last.encode();
        }
    }
}
