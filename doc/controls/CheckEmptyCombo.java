package org.firstinspires.ftc.teamcode.robot;
import java.nio.file.*;
import java.util.*;
public class CheckEmptyCombo {
  public static void main(String[] args)throws Exception{
    List<String> rows=Files.readAllLines(Paths.get(args[0]));
    int accepted=0;double prevNectar=0;int p=0,n=0,checks=0,steps=0;
    AdaptivePollenDip c=new AdaptivePollenDip();
    long last=-1,first=-1,resume=0;
    int prevP=0,prevN=0,step=-1,travel=0,base=0;
    boolean was=false,pend=false;
    double ref=0,low=0;
    double[][] hist=new double[2][3];
    for(String line:rows){
      if(!Character.isDigit(line.charAt(0)))continue;
      String[] x=line.split(",");
      int id=Integer.parseInt(x[2]),b=Integer.parseInt(x[5]),posP=Integer.parseInt(x[16]),posN=Integer.parseInt(x[17]);
      if(id<0)continue;
      boolean feed=Boolean.parseBoolean(x[6]);
      long ms=Long.parseLong(x[0]);
      if(id!=step){step=id;steps++;base=travel;}
      travel=base+b;
      if(feed&&!was)resume=ms;
      was=feed;
      if(first<0){first=last=ms;prevP=posP;prevN=posN;continue;}
      if(ms-last<20)continue;
      double[] vel={Math.abs(posP-prevP)*1000.0/(ms-last),Math.abs(posN-prevN)*1000.0/(ms-last)};
      prevP=posP;prevN=posN;last=ms;
      boolean eligible=ms-first>250 && ms-resume>120;
      for(int i=0;i<=1;i++){
        double[] h=hist[i],a=h.clone();Arrays.sort(a);
        double drop=a[1]-vel[i];
        h[0]=h[1];h[1]=h[2];h[2]=vel[i];
        if(checks<3)continue;
        if(i==0){
          if(c.sample(ms,feed,Double.parseDouble(x[7]),3030,drop,120,.5,eligible,travel,150,false))p++;
        }else if(pend){
          pend=false;
          if(ref-.5*(low+vel[1])>60 && travel>=180){n++;if(AdaptivePollenSpeed.nectarDipSpeed(prevNectar,Double.parseDouble(x[8]),3100))accepted++;System.out.println("N position-only candidate "+ms+" ms, rpm "+x[8]);}
        }else if(drop>120&&eligible){pend=true;prevNectar=Double.parseDouble(x[8]);ref=a[1];low=vel[1];}
      }
      checks++;
    }
    System.out.println("Empty-bench proxy replay, "+steps+" steps, "+checks+" samples, P "+p+" N "+n+" new N "+accepted);assert p==0 && accepted==0 && steps>=6;
  }
}
