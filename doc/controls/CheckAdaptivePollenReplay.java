package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
public class CheckAdaptivePollenReplay {
 public static void main(String[] files) throws Exception {
   for(String path:files) {
    System.out.println(Paths.get(path).getParent().getFileName());
    int exits=0,belt0=0,warm=0,old=0;
    boolean feeding=false;
    long start=-1,restart=-1,last=-9999,prev=-1;
    AdaptivePollenDip c=new AdaptivePollenDip();
    AdaptivePollenSpeed s=new AdaptivePollenSpeed();
    for(String row:Files.readAllLines(Paths.get(path))){
      String[] f=row.split(",",-1);
      if(!f[0].equals("1"))continue;
      long ms=Long.parseLong(f[1]);
      int belt=Integer.parseInt(f[21]);
      boolean feed=(Integer.parseInt(f[32])&1)!=0;
      // Replay recorded input only. A real wheel will respond to the new request.
      if (start<0 && Double.parseDouble(f[10])>0) {
          double measured=Double.parseDouble(f[9]),goal=Double.parseDouble(f[10]);
          double request=s.update(ms,measured,goal);
          if (feed) {
              boolean block=AdaptivePollenSpeed.overSpeed(measured,goal);
              System.out.println("At original feed: target "+Math.round(goal)+" measured "+Math.round(measured)+" over limit "+block);
              if (path.contains("1798070828116")) assert block && request<goal;
              if (path.contains("1798070611522")) assert block;
              if (path.contains("1798070295888")) assert !block;
          }
      }
      if(feed&&!feeding)restart=ms;
      feeding=feed;
      if(feed && start<0){start=ms;belt0=belt;}
      if(start<0)continue;
      int count=Integer.parseInt(f[28]);
      if(count!=old)System.out.println("logged "+ms+" count "+count);
      old=count;
      if(prev>=0 && ms-prev<20)continue;
      if(prev>=0 && ms-prev>250){c.reset();warm=0;}
      prev=ms;
      if(warm++<3)continue;
      if(c.sample(ms,feed,Double.parseDouble(f[9]),Double.parseDouble(f[10]),
           Double.parseDouble(f[30]),120,.5,ms-start>250 && ms-restart>120 && ms-last>250,belt-belt0,150,exits>0)){
        System.out.println("new "+ms+" #"+(++exits)+" "+c.event);
        belt0=belt;last=ms;
      }
    }
    System.out.println("legacy "+old+" simulation "+exits);
    if(path.contains("1798068303811")||path.contains("1798070295888"))assert exits==4;
    if(path.contains("1798070828116"))assert exits==1;
    if(path.contains("1798069508849")||path.contains("1798069988371"))assert exits==0;
   }
 }
}
