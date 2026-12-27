package org.firstinspires.ftc.teamcode.robot;
/** Synthetic feedback checks for interlocks; not a physical servo simulator. */
public final class CheckPreparedTurret {
 static void near(double a,double b){if(Math.abs(a-b)>1e-6)throw new AssertionError(a+" != "+b);}
 static double pulse(RobotHardware h){return (h.pos-TurretController.SERVO_AT_ZERO)*840;}
 static final class Fixture {
  final RobotHardware hw=new RobotHardware();final TurretController t;long now;
  Fixture(boolean nectar){TurretController.ZERO_SETTLE_MS=0;t=new TurretController(hw);t.zeroForPreparedPractice();t.update();t.setTunedHive(true,nectar);now=System.currentTimeMillis()+10000;}
  void command(double goal,boolean allow){t.setPreparedPracticeDeg(goal,allow,now);}
  void tick(double degrees,int duration){hw.ticks=-(int)Math.round(degrees*8192/360);for(int i=0;i<duration;i+=20){now+=20;t.update(now);}}
  void settle(double goal){command(goal,true);tick(goal-10,1200);tick(goal,1000);assert t.isSettled(now);}
  boolean correct(boolean n){return n?t.correctAdaptiveNectarDrift(now,true):t.correctAdaptivePollenDrift(now,true);}
 }
 static void recover(boolean n,int sign,boolean overshoot,boolean afterFeed){
  Fixture f=new Fixture(n);f.settle(20);if(afterFeed)f.t.markPreparedFeed(f.now);
  f.tick(20+sign*2.8,1200);double held=pulse(f.hw);
  assert !f.correct(n);f.tick(20+sign*2.8,320);assert f.correct(n);
  assert f.t.isWaitingPreparedMotion() && f.t.isPreparingPracticeAim();near(pulse(f.hw),held);assert !f.t.isSettled(f.now);
  f.command(20,false);f.tick(20+sign*2.8,1000);near(pulse(f.hw),held);assert f.t.isWaitingPreparedMotion();
  f.command(20,true);assert !f.t.isWaitingPreparedMotion();near(pulse(f.hw),PreparedTurretAim.pulse(20)-sign*2.5-10);
  f.tick(10-sign*2.5,1200);near(pulse(f.hw),PreparedTurretAim.pulse(20)-sign*2.5);
  double result=afterFeed?(n?22.08:21.98):20+(overshoot?-sign*2.8:sign*.6);f.tick(result,1000);
  if(afterFeed){assert !f.t.isSettled(f.now);return;}
  if(!overshoot){assert f.t.isSettled(f.now);return;}
  assert !f.correct(n);f.tick(result,320);assert f.correct(n);held=pulse(f.hw);
  f.command(20,false);near(pulse(f.hw),held);f.command(20,true);
  near(pulse(f.hw),PreparedTurretAim.pulse(20)-sign*1.5-10);assert f.t.isPreparingPracticeAim();
 }
 static void zeroReference(){
  RobotHardware h=new RobotHardware();TurretController t=new TurretController(h);TurretController.ZERO_SETTLE_MS=400;long b=System.currentTimeMillis();
  h.ticks=510;t.zeroForPreparedPractice();near(pulse(h),-12);t.setPreparedPracticeDeg(45,true);near(pulse(h),-12);
  t.update(b+500);near(pulse(h),-12);h.ticks=800;t.update(b+1000);near(pulse(h),-12);
  t.update(b+1300);near(pulse(h),0);assert t.isZeroing();h.ticks=530;t.update(b+2000);assert t.isZeroing();
  t.update(b+2600);assert !t.isZeroing();near(t.getMeasuredDeg(),0);
 }
 public static void main(String[] args){
  assert HiveGuard.singleAimLane(true,false,2,2)==ShotPlanner.Ball.POLLEN;
  assert HiveGuard.singleAimLane(false,true,2,2)==ShotPlanner.Ball.NECTAR;
  assert HiveGuard.singleAimLane(true,true,2,2)==null;
  assert HiveGuard.singleAimLane(false,false,2,2)==null;
  assert HiveGuard.singleAimLane(true,false,0,2)==null;
  assert HiveGuard.singleAimLane(false,true,2,0)==null;
  double previous=-106;for(int i=-920;i<=920;i++){double p=PreparedTurretAim.pulse(i/10.0);assert Double.isFinite(p)&&Math.abs(p)<=105&&p>=previous;previous=p;}
  assert Double.isNaN(PreparedTurretAim.pulse(92.01)) && Double.isNaN(PreparedTurretAim.pulse(-92.01));
  assert AdaptivePollenSpeed.lowLoadProfile(12.0) && !AdaptivePollenSpeed.lowLoadProfile(12.6) && !AdaptivePollenSpeed.lowLoadProfile(Double.NaN);
  assert AdaptivePollenSpeed.dualStartDelay(12.2)==300 && AdaptivePollenSpeed.dualStartDelay(12.0)==600 && AdaptivePollenSpeed.dualStartDelay(11.9)==800;
  for(boolean n:new boolean[]{false,true}){
   Fixture f=new Fixture(n);f.settle(20);assert !f.t.isSettled(f.now+151);
   double edge=n?22.08:21.98;
   f.tick(edge,600);assert !f.t.isSettled(f.now);f.t.markPreparedFeed(f.now);assert !f.t.isSettled(f.now);
   f.tick(20,600);f.t.markPreparedFeed(f.now);f.tick(edge,20);assert f.t.isSettled(f.now);
   assert !f.t.holdsPracticeFeedAim(f.now,f.t.getMeasuredDeg());f.t.resetPreparedAcquisition();f.tick(edge,600);assert !f.t.isSettled(f.now);
   f.tick(20,600);double held=pulse(f.hw);f.command(-20,false);near(pulse(f.hw),held);assert !f.t.isSettled(f.now);
   f.command(-20,true);near(pulse(f.hw),PreparedTurretAim.pulse(-20)-10);f.t.cancelPreparedAim();assert !f.t.isPreparingPracticeAim();
   f.command(104,true);assert Math.abs(pulse(f.hw))<=105.000001;f.command(-200,true);assert Math.abs(pulse(f.hw))<=105.000001;
   for(int sign:new int[]{-1,1}){recover(n,sign,false,false);recover(n,sign,true,false);}
  }
  Fixture recorded=new Fixture(true);recorded.settle(20.14004089680865);
  recorded.tick(18.28125,600);assert recorded.t.isSettled(recorded.now);
  assert !recorded.correct(true);recorded.tick(21.708984375,600);assert recorded.t.isSettled(recorded.now);
  recorded.tick(22.32421875,600);assert !recorded.t.isSettled(recorded.now);
  Fixture z=new Fixture(true);z.settle(0);z.tick(2.5,1200);assert !z.correct(true);z.tick(2.5,320);assert z.correct(true);assert z.t.isWaitingPreparedMotion();
  recover(true,1,false,true);zeroReference();
  System.out.println("Prepared profile, coast interlocks, stable/fresh feedback, acquisition, corrections and legacy bounds PASS");
 }
}
