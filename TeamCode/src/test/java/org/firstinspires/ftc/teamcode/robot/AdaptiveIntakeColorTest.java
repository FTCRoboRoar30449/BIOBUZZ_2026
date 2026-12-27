package org.firstinspires.ftc.teamcode.robot;
public final class AdaptiveIntakeColorTest {
 public static void main(String[] args) {
  AdaptiveIntakeColor c=new AdaptiveIntakeColor();
  assert c.sample(44855,true,42.01,51.43f,.5216f,1,486,0)==0;
  assert c.sample(44999,true,42.01,50.84f,.5137f,1,494,0)==2;
  assert c.sample(45110,true,36.94,46.09f,.5412f,1,533,0)==2;
  for(int i=0;i<9;i++) {
   c=new AdaptiveIntakeColor();
   assert c.sample(100,true,42,55,.50f,1,466,0)==0;
   int result=c.sample(i==0?501:i==1?100:150,i!=2,i==3?55:i==4?Double.NaN:42,
        i==5?100:55,i==6?.2f:.5f,1,i==7?100:466,i==8?3:0);
   assert result==(i==8?3:0):i;
  }
  c=new AdaptiveIntakeColor();
  assert c.sample(0,true,42,55,.5f,1,466,0)==0;
  assert c.sample(60,false,42,55,.5f,1,466,0)==0;
  assert c.sample(110,true,42,55,.5f,1,466,0)==2;
  assert c.sample(160,true,42,55,.5f,1,466,0)==2;
  assert c.sample(200,true,20,95,.7f,1,500,1)==1;
  // Recorded N2: matching glancing samples separated by an unsampled gap.
  c=new AdaptiveIntakeColor();
  assert c.sample(25489,true,43.60,56.59f,.4824f,1,466,0)==0;
  assert c.sample(25637,false,54.94,-1,0,0,0,0)==0;
  assert c.sample(25775,true,48.25,55.68f,.4902f,1,466,0)==2;
  assert c.sample(25882,false,56.77,-1,0,0,0,0)==0;
  c.reset();
  assert c.sample(26000,true,42,55,.5f,1,466,0)==0;
  assert c.sample(26100,true,20,95,.7f,1,500,1)==1;
  assert c.sample(26200,true,42,55,.5f,1,466,0)==0;
  assert c.sample(26700,true,42,55,.5f,1,466,0)==0;
  for(int ms=27000;ms<87000;ms+=100) {
   assert c.sample(ms,true,44,123,.34f,1,550,0)==0;
  }
  System.out.println("Recorded Nectar hue replay, repeated evidence, stale/dark/far/background/conflicting-class checks passed");
 }
}
