package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.field.ShooterRed;
import org.firstinspires.ftc.teamcode.field.ShooterBlue;

/** Intersect the pitched camera rays with the tag-center height plane.
 * A pair symmetric about the cell center removes the unknown horizontal tag spacing.
 * All distances are Pedro field inches. Heading comes from Pinpoint.
 */
final class HiveTagFix {
    final double x,y;
    final int first,last;
    private HiveTagFix(double x,double y,int first,int last){
        this.x=x;this.y=y;this.first=first;this.last=last;
    }

    static final class Frame {
        private final double[] dx=new double[16],dy=new double[16];
        private int mask;
        private final double yaw,bore;
        Frame(double heading,double turret){
            yaw=Math.toRadians(heading);
            bore=Math.toRadians(heading-ShooterRed.AIM_SIGN*turret);
        }
        void add(int id,double tx,double ty){
            int i=id-30;
            if(i<0 || i>=16 || !Double.isFinite(tx) || !Double.isFinite(ty)
                    || Math.abs(tx)>RobotHardware.LIMELIGHT_HFOV_HALF
                    || Math.abs(ty)>RobotHardware.LIMELIGHT_VFOV_HALF) return;
            double pitch=Math.toRadians(RobotHardware.LIMELIGHT_PITCH_DEG);
            double up=Math.tan(Math.toRadians(ty)),right=Math.tan(Math.toRadians(tx));
            double z=Math.sin(pitch)+up*Math.cos(pitch);
            if(z<=0) return;
            double scale=(ShooterRed.TAG_Z-RobotHardware.LIMELIGHT_HEIGHT_IN)/z;
            double fwd=scale*(Math.cos(pitch)-up*Math.sin(pitch));
            dx[i]=fwd*Math.cos(bore)+scale*right*Math.sin(bore);
            dy[i]=fwd*Math.sin(bore)-scale*right*Math.cos(bore);
            mask|=1<<i;
        }

        HiveTagFix solve(ShooterAdapter.Alliance side,boolean initial){
            int start=side==ShooterAdapter.Alliance.RED?0:8;
            HiveTagFix result=null;
            for(int group=start;group<start+8;group+=4){
                boolean audience=group==4 || group==8;
                if(initial && !audience) continue;
                double tagX,tagY;
                if(start==0){
                    ShooterRed.Target t=ShooterRed.targetForTagId(group+30);
                    tagX=ShooterRed.tagX(t);tagY=ShooterRed.tagY(t);
                }else{
                    ShooterBlue.Target t=ShooterBlue.targetForTagId(group+30);
                    tagX=ShooterBlue.tagX(t);tagY=ShooterBlue.tagY(t);
                }
                for(int k=0;k<2;k++){
                    int a=group+k,b=group+3-k;
                    if((mask&(1<<a))==0 || (mask&(1<<b))==0) continue;
                    double width=Math.abs(dx[a]-dx[b]);
                    if(width<1 || width>24 || Math.abs(dy[a]-dy[b])>1.0+width*.14) return null;
                    double x=tagX-(dx[a]+dx[b])*.5+RobotHardware.LIMELIGHT_BACK_IN*Math.cos(yaw);
                    double y=tagY-(dy[a]+dy[b])*.5+RobotHardware.LIMELIGHT_BACK_IN*Math.sin(yaw);
                    if(!Double.isFinite(x) || !Double.isFinite(y) || x<0 || x>144 || y<0 || y>144
                            || (audience ? y>=tagY : y<=tagY)) return null;
                    if(result!=null && Math.hypot(result.x-x,result.y-y)>2) return null;
                    if(result==null) result=new HiveTagFix(x,y,a+30,b+30);
                }
            }
            return result;
        }
    }

    static final class Window {
        int count;
        double x,y;
        long stamp;
        void reset(){count=0;stamp=0;}
        boolean sample(HiveTagFix fix,long time){
            if(fix==null){reset();return false;}
            if(time<=stamp) return false;
            stamp=time;
            if(count>0 && Math.hypot(fix.x-x,fix.y-y)>1.25) count=0;
            if(count==0){x=fix.x;y=fix.y;}
            else {x+=(fix.x-x)/(count+1);y+=(fix.y-y)/(count+1);}
            return ++count>=3;
        }
    }
}

