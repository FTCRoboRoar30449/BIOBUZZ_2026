package org.firstinspires.ftc.teamcode.robot;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.zip.CRC32;

/** Local residuals over the existing RED audience solution. One update per graded lane. */
final class AdaptiveShotModel {
    int revision;
    static final class Correction {
        double rpm, hood, turret, voltage, confidence;
        int recoveryMs;
    }

    private static final int MAX_NODES = 128, MAX_SPEED = 64;
    private static final class Node {
        int lane, visits, shots, hits, streak, trialSign, repeats, mixed;
        double x, y, yaw, rpm, hood, turret, previousRate;
        ShotRecoveryModel recovery = new ShotRecoveryModel();
        Node(int lane,double x,double y,double yaw) {
            this.lane=lane; this.x=x; this.y=y; this.yaw=yaw;
        }
        Node(Node src) {
            this(src.lane,src.x,src.y,src.yaw);
            visits=src.visits; shots=src.shots; hits=src.hits; repeats=src.repeats; mixed=src.mixed;
            streak=src.streak; trialSign=src.trialSign; previousRate=src.previousRate;
            rpm=src.rpm; hood=src.hood; turret=src.turret;
            recovery.extraMs=src.recovery.extraMs;
            recovery.cleanRepeats=src.recovery.cleanRepeats;
        }
        double distance2(double px,double py,double heading) {
            double dx=px-x,dy=py-y,dh=wrap(heading-yaw);
            return (dx*dx+dy*dy)/81 + dh*dh/100;
        }
        double weight() { return Math.min(4,Math.sqrt(visits)); }
    }
    private static double wrap(double d) { return Math.IEEEremainder(d,360); }
    private static double clamp(double v,double limit) { return Math.max(-limit,Math.min(limit,v)); }
    private static boolean pose(int lane,double x,double y,double yaw) {
        return (lane==0 || lane==1) && x>=0 && x<=144 && y>=0 && y<=144 && Double.isFinite(yaw);
    }
    private final ArrayList<Node> nodes = new ArrayList<>();
    // Rows contain lane, robot pose, pre-spin voltage, target RPM and first-feed RPM error.
    private final ArrayList<double[]> speed = new ArrayList<>();

    Correction predict(int lane,double x,double y,double yaw,double volts) {
        Correction c=new Correction();
        if (!pose(lane,x,y,yaw)) return c;
        double max=0,sum=0,extra=0;
        for (Node n:nodes) {
            if (n.lane!=lane) continue;
            double d=n.distance2(x,y,yaw);
            if (d>16) continue;
            double k=Math.exp(-.5*d), w=k*n.weight();
            max=Math.max(k,max);
            sum+=w;
            c.rpm+=w*n.rpm; c.hood+=w*n.hood; c.turret+=w*n.turret;
            extra+=w*n.recovery.extraMs;
        }
        if (sum==0) return c;
        c.confidence=max*Math.min(1,sum/4);
        c.hood=clamp(c.hood*max/sum,3);
        c.turret=clamp(c.turret*max/sum,4);
        c.recoveryMs=(int)Math.round(extra*max/sum);
        double base=clamp(c.rpm*max/sum,100);
        c.rpm=clamp(base+max*voltageOffset(lane,x,y,yaw,volts),100);
        c.voltage=c.rpm-base;
        return c;
    }

    /** Clockwise is positive. Unknown and failed launches never supply spatial labels. */
    boolean learn(int lane,double x,double y,double yaw,double volts,String[] outcomes,
                  boolean recoveryDip,boolean timingReliable,boolean aimReliable,
                  double targetRpm,double actualRpm) {
        return learn(lane,x,y,yaw,volts,outcomes,recoveryDip,timingReliable,aimReliable,
                targetRpm,actualRpm,false);
    }

    boolean learn(int lane,double x,double y,double yaw,double volts,String[] outcomes,
                  boolean recoveryDip,boolean timingReliable,boolean aimReliable,
                  double targetRpm,double actualRpm,boolean mixed) {
        if (!pose(lane,x,y,yaw) || outcomes==null || outcomes.length>(lane==0?4:3) || !aimReliable)
            return false;
        int made=0,count=0,dir=0,side=0;
        boolean laterShort=false,firstHit=false;
        for (String result:outcomes) {
            if (result==null || result.equals("UNKNOWN")) { timingReliable=false; continue; }
            if (result.equals("FAILED")) continue;
            switch (result) {
                case "HIT": made++; if (count==0) firstHit=true; break;
                case "SHORT": dir++; laterShort|=count>0; break;
                case "LONG": case "BOUNCE": dir--; break;
                case "LEFT": side++; break;
                case "RIGHT": side--; break;
                default:return false;
            }
            count++;
        }
        if (count==0) return false;
        Node n=anchor(lane,x,y,yaw);
        n.visits++; n.shots+=count; n.hits+=made;
        if (mixed) n.mixed++;
        else if (count>1) n.repeats++;
        double rate=(double)made/count;
        n.recovery.observe(timingReliable,recoveryDip,firstHit,laterShort,count,made);
        // No reliable sequence evidence means a later short cannot justify increasing launch power.
        if (firstHit && laterShort && (recoveryDip || !timingReliable)) {
            n.streak=0;
        } else if (n.trialSign!=0) {
            if (rate<=n.previousRate) n.hood-=n.trialSign*.25;
            n.trialSign=0;
            n.streak=0;
        } else if (side!=0 && Math.abs(side)>=Math.abs(dir)) {
            n.turret=clamp(n.turret+.25*side/count,4);
            n.streak=0;
        } else if (dir!=0) {
            int sign=Integer.signum(dir);
            n.streak=sign*(Integer.signum(n.streak)==sign?Math.abs(n.streak)+1:1);
            if (Math.abs(n.streak)>3 && Math.abs(n.hood+.25*sign)<=3) {
                n.trialSign=sign;
                n.previousRate=rate;
                n.hood+=.25*sign;
                n.streak=0;
            } else {
                n.rpm=clamp(n.rpm+5.0*dir/count,100);
                n.streak=sign*Math.min(3,Math.abs(n.streak));
            }
        } else n.streak=0;
        if (timingReliable && volts>=9 && volts<=15 && targetRpm>=2500 && targetRpm<=3500
                && Math.abs(actualRpm-targetRpm)<=250) {
            int samples=0,first=-1;
            for (int i=0;i<speed.size();i++) if (speed.get(i)[0]==lane) {
                if (first<0) first=i;
                samples++;
            }
            if (samples>=MAX_SPEED) speed.remove(first);
            speed.add(new double[]{lane,x,y,wrap(yaw),volts,targetRpm,actualRpm-targetRpm});
        }
        revision++;
        return true;
    }

    private Node anchor(int lane,double x,double y,double yaw) {
        Node best=null,oldest=null;
        int count=0;
        double nearest=.09; // merge repeats within ~2.7 inches or 3 degrees
        for (Node n:nodes) if (n.lane==lane) {
            count++;
            if (oldest==null) oldest=n;
            double d=n.distance2(x,y,yaw);
            if (d<=nearest) { nearest=d; best=n; }
        }
        if (best==null) {
            if (count>=MAX_NODES) nodes.remove(oldest);
            best=new Node(lane,x,y,wrap(yaw));
            Correction old=predict(lane,x,y,yaw,Double.NaN);
            best.rpm=old.rpm; best.hood=old.hood; best.turret=old.turret;
            best.recovery.extraMs=old.recoveryMs;
        } else nodes.remove(best);
        nodes.add(best);
        return best;
    }

    // A local linear voltage correction must beat a constant-error predictor on held-out
    // attempts. Use only similar poses and commands. Never extrapolate past observed voltage.
    private double voltageOffset(int lane,double x,double y,double yaw,double volts) {
        if (!(volts>=9 && volts<=15) || speed.size()<20) return 0;
        int count=0;
        double lo=16,hi=0,sumV=0,sumE=0,v2=0,ve=0,minRpm=4000,maxRpm=0;
        for (double[] q:speed) {
            if (!comparable(q,lane,x,y,yaw)) continue;
            double v=q[4],e=q[6];
            lo=Math.min(lo,v); hi=Math.max(hi,v);
            minRpm=Math.min(minRpm,q[5]); maxRpm=Math.max(maxRpm,q[5]);
            count++; sumV+=v; sumE+=e; v2+=v*v; ve+=v*e;
        }
        if (count<20 || hi-lo<1 || maxRpm-minRpm>100) return 0;
        double meanV=sumV/count,meanE=sumE/count,ss=v2-sumV*meanV;
        if (ss<=1e-6) return 0;
        double slope=(ve-sumV*meanE)/ss;
        if (slope<=0) return 0;
        double flat=0,corrected=0;
        for (double[] q:speed) {
            if (!comparable(q,lane,x,y,yaw)) continue;
            double dv=q[4]-meanV,de=q[6]-meanE,lev=1./count+dv*dv/ss;
            if (lev>.95) return 0;
            flat+=Math.abs(de)/(1-1./count);
            corrected+=Math.abs(de-slope*dv)/(1-lev);
        }
        return corrected<flat*.9 ? clamp(slope*(meanV-Math.max(lo,Math.min(hi,volts))),30) : 0;
    }
    private static boolean comparable(double[] q,int lane,double x,double y,double yaw) {
        return q[0]==lane && Math.abs(wrap(q[3]-yaw))<=5 && Math.hypot(q[1]-x,q[2]-y)<=6;
    }

    double coverageCost(int lane,double x,double y,double yaw) {
        double cost=0;
        for (Node n:nodes) if (n.lane==lane) {
            double reliability=(n.hits+1.)/(n.shots+1.);
            cost+=Math.exp(-.5*n.distance2(x,y,yaw))*reliability*(n.visits+n.repeats*.25);
        }
        return cost;
    }

    String suggestedLoad(int lane) {
        int single=0, repeated=0, mixed=0;
        for (Node n:nodes) if (n.lane==lane) {
            single+=n.visits-n.repeats-n.mixed;
            repeated+=n.repeats;
            mixed+=n.mixed;
        }
        if (single<=repeated && single<=mixed) return lane==0?"1 pollen":"1 nectar";
        if (repeated<=mixed) return lane==0?"4 pollen":"3 nectar";
        return "2 pollen + 1 nectar";
    }

    boolean needsVoltageRange(int lane) {
        double lo=16,hi=0;
        for (double[] q:speed) if (q[0]==lane) {
            lo=Math.min(lo,q[4]);
            hi=Math.max(hi,q[4]);
        }
        return hi>0 && hi-lo<1;
    }

    // Copy on confirm, keeping JSON generation and verification off the control loop.
    AdaptiveShotModel copy() {
        AdaptiveShotModel result=new AdaptiveShotModel();
        result.revision=revision;
        for (Node n:nodes) result.nodes.add(new Node(n));
        // Observation arrays are immutable after creation. Each model owns its own list.
        result.speed.addAll(speed);
        return result;
    }

    private static long checksum(String text) {
        CRC32 crc=new CRC32();
        crc.update(text.getBytes(StandardCharsets.UTF_8));
        return crc.getValue();
    }

    // Fixed numeric rows allow checkpoints without reflection or Android-only classes.
    String toJson() {
        StringBuilder b=new StringBuilder("{\"schema\":1,\"revision\":").append(revision).append(",\"nodes\":[");
        for (int i=0;i<nodes.size();i++) {
            Node n=nodes.get(i);
            if (i>0) b.append(',');
            b.append('[').append(n.lane).append(',').append(n.x).append(',').append(n.y)
                    .append(',').append(n.yaw).append(',').append(n.rpm).append(',').append(n.hood)
                    .append(',').append(n.turret).append(',').append(n.recovery.extraMs)
                    .append(',').append(n.visits).append(',').append(n.shots).append(',').append(n.hits)
                    .append(',').append(n.streak).append(',').append(n.trialSign).append(',').append(n.previousRate)
                    .append(',').append(n.recovery.cleanRepeats).append(',').append(n.repeats)
                    .append(',').append(n.mixed).append(']');
        }
        b.append("],\"speed\":[");
        for (int i=0;i<speed.size();i++) {
            if (i>0) b.append(',');
            b.append(java.util.Arrays.toString(speed.get(i)));
        }
        String body=b.append(']').toString();
        return body+",\"crc\":"+checksum(body)+"}";
    }

    static AdaptiveShotModel fromJson(String json) {
        if (json==null || json.length()>262144) throw new IllegalArgumentException("Bad model size");
        try {
            String s=json.trim();
            String prefix="{\"schema\":1,\"revision\":";
            if (!s.startsWith(prefix)) throw new IllegalArgumentException();
            AdaptiveShotModel a=new AdaptiveShotModel();
            int k=s.indexOf(",\"nodes\":[");
            a.revision=Integer.parseInt(s.substring(prefix.length(),k));
            int j=s.indexOf("],\"speed\":["),end=s.indexOf("],\"crc\":");
            String nodes=s.substring(k+10,j),speed=s.substring(j+11,end);
            if (!nodes.isEmpty()) for (String row:nodes.substring(1,nodes.length()-1).split("\\],\\[")) {
                String[] f=row.split(",");
                Node n=new Node(Integer.parseInt(f[0]),Double.parseDouble(f[1]),Double.parseDouble(f[2]),Double.parseDouble(f[3]));
                n.rpm=Double.parseDouble(f[4]); n.hood=Double.parseDouble(f[5]); n.turret=Double.parseDouble(f[6]);
                n.recovery.extraMs=Integer.parseInt(f[7]); n.visits=Integer.parseInt(f[8]);
                n.shots=Integer.parseInt(f[9]); n.hits=Integer.parseInt(f[10]); n.streak=Integer.parseInt(f[11]);
                n.trialSign=Integer.parseInt(f[12]); n.previousRate=Double.parseDouble(f[13]);
                n.recovery.cleanRepeats=Integer.parseInt(f[14]); n.repeats=Integer.parseInt(f[15]);
                n.mixed=Integer.parseInt(f[16]);
                if (!pose(n.lane,n.x,n.y,n.yaw) || !(Math.abs(n.rpm)<=100 && Math.abs(n.hood)<=3
                        && Math.abs(n.turret)<=4 && n.recovery.extraMs>=0 && n.recovery.extraMs<=250
                        && n.visits>0 && n.shots>=n.visits && n.hits>=0 && n.hits<=n.shots
                        && n.streak>=-3 && n.streak<=3 && n.trialSign>=-1 && n.trialSign<=1
                        && n.previousRate>=0 && n.previousRate<=1 && n.mixed>=0 && n.repeats>=0
                        && n.mixed<=n.visits-n.repeats && n.recovery.cleanRepeats>=0
                        && n.recovery.cleanRepeats<3)) throw new IllegalArgumentException();
                a.nodes.add(n);
            }
            if (!speed.isEmpty()) for (String row:speed.substring(1,speed.length()-1).split("\\],\\[")) {
                String[] fields=row.split(",");
                double[] q=new double[7];
                for (int i=0;i<7;i++) q[i]=Double.parseDouble(fields[i]);
                if (!pose((int)q[0],q[1],q[2],q[3]) || !(q[4]>=9 && q[4]<=15 && q[5]>=2500
                        && q[5]<=3500 && Math.abs(q[6])<=250)) throw new IllegalArgumentException();
                a.speed.add(q);
            }
            if (a.nodes.size()>2*MAX_NODES || a.speed.size()>2*MAX_SPEED || a.revision<0
                    || !a.toJson().equals(s)) throw new IllegalArgumentException();
            return a;
        } catch (RuntimeException e) {
            throw new IllegalArgumentException("Invalid adaptive checkpoint",e);
        }
    }
}
