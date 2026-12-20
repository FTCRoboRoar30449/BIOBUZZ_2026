"""Run with python tools/simulate_hive.py and a JDK. No Android device required.

Exercise the production solver, feed guard and continuous-fire / exit-count
methods. Extract the latter from the Android controller for this host-only
fixture. Mock clock, actuators, pose, target and wheel samples. This tests
feed decisions and counts, not motor dynamics, localization or ball flight.
"""
from pathlib import Path
import os
import re
import subprocess
import tempfile

tools = Path(__file__).resolve().parent
robot = tools.parent / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot'
m = (robot / 'MechController.java').read_text(encoding='utf8')
drive = (robot / 'HiveDrive.java').read_text(encoding='utf8')
setup = (robot / 'RobotSetup.java').read_text(encoding='utf8')
hardware = (robot / 'RobotHardware.java').read_text(encoding='utf8')

# Every intake command must pass through the same autonomous motor lockout.
assert len(re.findall(r'intakeMot\s*\.\s*setPower\(', m)) == 1


def part(a, b):
    start = m.index(a)
    return m[start:m.index(b, start)]


def drive_part(a, b):
    start = drive.index(a)
    return drive[start:drive.index(b, start)].replace('@Override ', '')


s="""package org.firstinspires.ftc.teamcode.robot;
import java.util.EnumMap;
import org.firstinspires.ftc.teamcode.robot.HiveVolley.Preset;
import org.firstinspires.ftc.teamcode.robot.HiveVolley.Settings;
import org.firstinspires.ftc.teamcode.field.ShooterBlue;
import org.firstinspires.ftc.teamcode.field.ShooterRed;
import java.util.Locale;
class VolleySim {
 static long clock;
 static String csv;
 static EnumMap<Preset,Settings> readTable(String text) throws java.io.IOException {
  return HiveVolley.readSettings(new java.io.ByteArrayInputStream(text.getBytes(java.nio.charset.StandardCharsets.UTF_8)));
 }
 static EnumMap<Preset,Settings> table(){
  try { return readTable(csv); } catch(java.io.IOException error) { throw new AssertionError(error); }
 }
 static void checkCsv() {
  EnumMap<Preset,Settings> presets=table();
  assert presets.size()==4;
  for(Preset p:Preset.values()){
   Settings row=presets.get(p);
   boolean close=p==Preset.POLLEN_CLOSE || p==Preset.NECTAR_CLOSE;
   assert row.inches==(close?22:26.5);
   assert row.rpm==(p.nectar?(close?3083:3383):(close?2952:2962));
   assert row.hood==(p.nectar?(close?70:77):(close?62.3:58.1));
   assert row.redX==55.3 && row.y==(close?34.22:29.72) && row.headingDeg==90;
   assert row.autoPivot==(p==Preset.NECTAR_CLOSE?-21.8:0);
  }
  for(String bad:new String[]{csv.replace("2952","0"),csv.replace("58.1","NaN"),
          csv.replace("NECTAR_FAR","POLLEN_CLOSE"),csv.substring(0,csv.indexOf("NECTAR_FAR")),
          csv.replace("hood_deg","pivot_deg"),csv.replace("3383","oops"),
          csv.replace("-21.8","106"),csv.replace("34.22","NaN")}){
   try {readTable(bad);throw new AssertionError("Accepted a bad CSV");}
   catch(java.io.IOException expected){}
  }
  System.out.println("PASS Hive Drive CSV: four exact calibration rows and malformed inputs");
 }
 static class SetupClose {
  int csMode=1, csBall=0, csPreset=0;
  boolean csCustomPose;
  double csYaw=90;
  Settings csPollenClose=table().get(Preset.POLLEN_CLOSE);
  ShooterAdapter.Shot[] csManual=new ShooterAdapter.Shot[2];
  ShooterAdapter.Shot solved;
  ShooterAdapter.Shot csAutoShot(){return solved;}
  """ + setup[setup.index('private static final double[] CS_BACK_IN'):setup.index('// Hand corrections')] + """
  """ + setup[setup.index('private boolean csUsePollenClose()'):setup.index('private void csTune(')] + """
  void check(ShooterAdapter.Alliance alliance){
   ShooterAdapter shooter=new ShooterAdapter(alliance);
   ShooterAdapter.Target target=ShooterAdapter.Target.AUDIENCE_SIDE;
   double x=shooter.goalX(target)-ShooterRed.AXIS_LAT, y=shooter.goalY(target)-CS_BACK_IN[0];
   solved=shooter.solve(ShooterAdapter.Ball.POLLEN,target,x,y,csYaw);
   ShooterAdapter.Shot shortShot=csShot();
   assert shortShot.valid && shortShot.rpm==2952 && shortShot.hoodDeg==62.3 && shortShot.turretDeg==0;
   shooter.setupTrial(target,ShooterAdapter.Ball.POLLEN,shortShot);
   assert shooter.planForLoad(target,x,y,csYaw,4,0).pollen==shortShot;
   csMode=0;assert csShot()==solved;csMode=1;
   csBall=1;assert csShot()==solved;csBall=0;
   csPreset=1;assert csShot()==solved;csPreset=0;
   csCustomPose=true;assert csShot()==solved;csCustomPose=false;
   csYaw=80;assert csShot()==solved;csYaw=90;
   csManual[0]=solved;assert csShot()==solved;
   solved=ShooterAdapter.Shot.invalid();assert !csShot().valid;
   System.out.println("PASS CELLSHOT "+alliance+" R18 magazine 2952 RPM, 62.3 hood, 0 turret");
  }
 }
 static class Motor {
  int pos; double power;
  int getCurrentPosition(){return pos;}
  void setPower(double p){power=p;}
  int goal; boolean busy; void setMode(int n){} void setTargetPosition(int n){goal=n;} boolean isBusy(){return busy;}
  double velocity; void setVelocity(double v){velocity=v;}
  double position; void setPosition(double h){position=h;}
  double getPosition(){return position;}
 }
 static class DcMotor {static class RunMode {static int RUN_USING_ENCODER,RUN_TO_POSITION;}}
 static class Pinpoint {
  String status="READY"; String getDeviceStatus(){return status;}
 }
 static class Robot {
  Pinpoint pinpoint=new Pinpoint();
  Motor flowerIntake=new Motor(),intakeMot=new Motor();
  Motor conveyorMot=new Motor(),hoodPollen=new Motor(),hoodNectar=new Motor(),pollenShootingMot=new Motor(),nectarShootingMot=new Motor();
 }
 static class TurretController {
  static double TURRET_LIMIT_DEG=105;
  boolean settled=true;
  String getHomeMessage(){return "";} boolean isSettled(){return settled;} boolean isHomed(){return true;}
  double getCommandedDeg(){return angle;}
  double angle; void setTurretDeg(double d){assert Math.abs(d)<=105; angle=d;}
 }
 static class Vision {ShooterAdapter.Target getRaisedTarget(){return null;}}
 enum BallToShoot {POLLEN,NECTAR,BOTH,NONE}
 enum MechState {SHOOTING_HIVE,SHOOTING_FLOWER_POLLEN,SHOOTING_FLOWER_NECTAR,IDLE,INTAKE_FIELD,INTAKE_FLOWER,INTAKE_FLOWER_SHOOT_HIVE,INTAKE_FLOWER_SHOOT_FLOWER}
 boolean HIVE_CONTINUOUS=true;
 enum ShotPhase {IDLE,AIM,SPIN_UP,FEEDING,RECOVER}
 ShotPhase shotPhase=ShotPhase.IDLE;
 ConveyorType settleType=ConveyorType.NONE;
 long advanceUntil,preSpinHoldUntilMs;
 boolean deployDone=true,bedDropActive,stagingBelt,reversingWheels,cellTipped;
 IntakeProfile.ReverseHold reverseHold=new IntakeProfile.ReverseHold();
 enum OperationStatus {RUNNING,COMPLETED,NO_SHOT,FAILED,TIMED_OUT,FLOWER_EMPTY,ROBOT_FULL}
 enum ConveyorType {NONE,POLLEN,NECTAR}
 Robot robot=new Robot(); Vision vision=new Vision(); TurretController turret=new TurretController();
 MechState currentState=MechState.SHOOTING_HIVE;OperationStatus operationStatus;
 ConveyorType activeConveyor=ConveyorType.NONE;
 ShooterAdapter shooter=new ShooterAdapter(ShooterAdapter.Alliance.BLUE);
 boolean poseValid=true, REQUIRE_HOMED=true;
 double poseX=80.81,poseY=31.25,poseHeadingDeg=90;
 int countPollen,countNectar,shotsCompleted,cellNectarIn,cellPollenIn,conveyorTargetPosition;
 int TICKS_TO_SHOOT_NECTAR=300,TICKS_TO_SHOOT_BOTH=300,TICKS_TO_SHOOT_POLLEN=250;
 double FLOWER_AIM_TRIM_POLLEN,FLOWER_HOOD_DEG,FLOWER_POLLEN_RPM;
 double targetNectarTps,targetPollenTps,NECTAR_CONVEYOR_POWER=1,CONVEYOR_POWER=.8,SHOOTER_READY_TOLERANCE=.95;
 double INTAKE_POWER=IntakeProfile.CRUISE, NECTAR_INTAKE_POWER=IntakeProfile.NECTAR_CRUISE/100.0;
 boolean checkCellTipped(ShooterAdapter.Target t){return false;}
 boolean steadyOrDisabled(){return true;}
 boolean TIP_STOPS_INTAKE=false;
 """+part('    public static long DEPLOY_MS =', '    private boolean deployDone')+part('    public static boolean DEPLOY_AFTER_FIRST_PATH', '    public void initPositions()')+"""
 int pollenBed,nectarBed;
 void setBedsUp(){pollenBed=nectarBed=1;} void conveyorPollen(int x){pollenBed=x;} void conveyorNectar(int x){nectarBed=x;}
 int totalBalls(){return countPollen+countNectar;}
"""+part('    private void stopShooterMotors()', '    private void resetFieldReject')+part('    private ShooterAdapter.FirePlan lastPlan','    private long cycleStartMs')+part('    public static boolean PRE_SPIN_ENABLED =','    private void servicePollenCurrent')+part('    private boolean ampsBackThisDip','    private boolean checkCellTipped')+part('    private boolean shooterAtSpeed','    public String getShotNote')+"""
 BallToShoot activeShotBall=BallToShoot.NONE;
 long shotPhaseStartMs,cycleStartMs,lastAimMs,lastSpinMs,lastFeedMs,lastCycleMs;
 int feedTargetPosition,TICKS_INDEX_BOTH=300,TICKS_INDEX_NECTAR=300,TICKS_INDEX_POLLEN=250;
 boolean FEED_BY_TICKS=false,FIRE_ONLY_WHEN_STEADY=true;
 long FEED_RUN_MS=900,NECTAR_FEED_RUN_MS=1700;
 double speedInPerSec;
 void setState(MechState state){currentState=state;}
 void reAim(){throw new AssertionError("unexpected re-aim");}
 boolean steady=true;
 boolean isSteadyEnoughToFire(){return steady;}
 """+part('    private static final long SHOOTER_SPINUP_TIMEOUT_MS','    public static double SHOOTER_READY_TOLERANCE')+part('    private BallToShoot setupLane','    private void aimAndPrepareBoth')+part('    private void beginFeed(', '    // ---- CELL deposit estimate')+part('    private void stopEmptyShooters()', '    private void stopShooterMotors()')+"""
 static class Log {void event(String s){}}
 Log benchLog=new Log();
 void cancelPractice(){
  haltFlow(); stopFeedConveyor(); stopShooterMotors(); setBedsUp();
  activeConveyor=ConveyorType.NONE; matchVolley=null;
 }
 """+part('    private boolean explicitHiveShots', '    private BallToShoot setupLane')+"""
 void matchTick(double pollen, double nectar, int ticks){
  clock+=25; rawPosMs=clock;
  robot.conveyorMot.pos+=ticks;
  vPollenTps=targetPollenTps*pollen;
  vNectarTps=targetNectarTps*nectar;
  rawPosP+=Math.round(vPollenTps*.025); rawPosN+=Math.round(vNectarTps*.025);
  serviceMatchVolley(clock);
  if(autoShots)assert !deployDone && robot.intakeMot.power==0;
  stopEmptyShooters();
  serviceExitDetect();
 }

 void matchCheck(ShooterAdapter.Alliance side, HiveVolley.Preset preset, int p, int n) {
  clock=100; shooter=new ShooterAdapter(side);
  countPollen=p;countNectar=n;
  poseValid=false; hivePoseAvailable=false; hiveDriveBusy=true;
  if(!autoShots)enableHiveDrive();
  HiveVolley.Settings settings=table().get(preset);
  assert startMatchVolley(settings)==null;
  HiveVolley v=matchVolley;
  assert startMatchVolley(settings)!=null && matchVolley==v;
  boolean nectar=preset.nectar;
  matchTick(0,0,0);
  assert robot.conveyorMot.power==-.25;
  assert (pollenBed==1)==!nectar && (nectarBed==1)==nectar;
  assert (nectar?robot.nectarShootingMot:robot.pollenShootingMot).velocity==RobotHardware.rpmToTicksPerSec(settings.rpm);
  assert (nectar?robot.pollenShootingMot:robot.nectarShootingMot).velocity==0;
  assert (nectar?robot.hoodNectar.position:robot.hoodPollen.position)
       ==(nectar?HoodMap.nectarPos(settings.hood):HoodMap.pollenPos(settings.hood));
  matchTick(0,0,-65);
  assert robot.conveyorMot.power==0;
  for(int i=0;i<30;i++)matchTick(nectar?1:.94,nectar?.94:1,0);
  assert robot.conveyorMot.power==0;
  for(int i=0;i<5;i++)matchTick(nectar?0:1,nectar?1:0,0);
  assert robot.conveyorMot.power==0;
  matchTick(nectar?0:1,nectar?1:0,0);
  assert robot.conveyorMot.power==1 && flowing;
  assistFeed();
  assert robot.intakeMot.power==(autoShots?0:.90);
  matchTick(.70,.70,2); assert robot.conveyorMot.power==0 && !flowing;
  int forward=25;
  for(int i=0;i<120 && !v.finished;i++){
   if(flowing) forward+=25;
   matchTick(1,1,flowing?12:0);
   assert robot.conveyorMot.power>=0 && turret.angle==0;
  }
  assert v.finished && !v.failed && forward==(nectar?1700:900):forward;
  assert !flowing && robot.conveyorMot.power==0 && targetNectarTps==0 && targetPollenTps==0;
  assert totalBalls()==p+n && shotsCompleted==0;
 }
 void matchExitCheck(boolean nectar){
  countPollen=1;countNectar=1;
  enableHiveDrive();
  assert startMatchVolley(table().get(nectar?Preset.NECTAR_CLOSE:Preset.POLLEN_CLOSE))==null;
  for(int i=0;i<45;i++)matchTick(1,1,flowing?20:0);
  assert flowing;
  matchTick(.75,.75,20);matchTick(.75,.75,0);matchTick(1,1,0);
  assert shotsCompleted==1 && totalBalls()==1 && (nectar?countPollen:countNectar)==1;
  assert !matchVolley.finished;
  for(int i=0;i<90 && !matchVolley.finished;i++)matchTick(1,1,flowing?20:0);
  assert matchVolley.finished && !matchVolley.failed && robot.conveyorMot.power==0;
 }
 void matchFaultCheck(){
  enableHiveDrive();
  HiveVolley.Settings settings=table().get(Preset.POLLEN_CLOSE);
  deployDone=false;
  assert startMatchVolley(settings)!=null && matchVolley==null;
  deployDone=true;bedDropActive=true;
  assert startMatchVolley(settings)!=null && matchVolley==null;
  bedDropActive=false;
  assert startMatchVolley(settings)==null;
  for(int i=0;i<8;i++){
   matchTick(0,0,0);assert robot.conveyorMot.power==-.25;
  }
  for(int i=0;i<365;i++){
   matchTick(.90,1,0);assert robot.conveyorMot.power==0;
  }
  assert matchVolley.failed && targetPollenTps==0 && targetNectarTps==0;
  cancelPractice();
  settings.adjust(1,1);
  assert settings.rpm==3002 && settings.hood==62.8;
  assert startMatchVolley(settings)==null;
  settings.adjust(-1,-1);
  assert matchVolley.rpm==3002 && matchVolley.hood==62.8;
  for(int i=0;i<25;i++)matchTick(1,1,0);
  assert flowing;
  bedDropActive=true;
  matchTick(1,1,0);
  assert matchVolley.failed && robot.conveyorMot.power==0 && targetPollenTps==0;
 }
 void sample(long time,double fraction){
  vPollenTps=targetPollenTps*fraction;
  vNectarTps=targetNectarTps*fraction;
  serviceSetupSingle(time);
  stopEmptyShooters();
 }
 void slowWheelCheck(boolean nectar,boolean recovers){
  shooter.setupTrial(ShooterAdapter.Target.AUDIENCE_SIDE,
       nectar?ShooterAdapter.Ball.NECTAR:ShooterAdapter.Ball.POLLEN,null);
  startSetupSingle(nectar);
  sample(100,0);
  sample(6101,2614.0/3033);
  assert operationStatus==OperationStatus.RUNNING && robot.conveyorMot.power==0;
  if(recovers){
   sample(7200,.96); sample(7319,.96);
   assert robot.conveyorMot.power==0;
   sample(7320,.96);
   assert robot.conveyorMot.power==(nectar?NECTAR_CONVEYOR_POWER:CONVEYOR_POWER);
  }else{
   sample(9101,.86);
   assert operationStatus==OperationStatus.TIMED_OUT && robot.conveyorMot.power==0;
  }
  System.out.println("PASS slow wheel nectar="+nectar+" recovers="+recovers);
 }
 void singleCheck(boolean nectar,boolean stall,boolean other){
  shooter.setupTrial(ShooterAdapter.Target.AUDIENCE_SIDE,
      nectar?ShooterAdapter.Ball.NECTAR:ShooterAdapter.Ball.POLLEN,null);
  if(other){if(nectar)countPollen=2;else countNectar=2;}
  startSetupSingle(nectar);
  Motor wheel=nectar?robot.nectarShootingMot:robot.pollenShootingMot;
  sample(100,0);
  assert wheel.velocity>0 && robot.conveyorMot.power==0;
  assert (nectar?robot.pollenShootingMot:robot.nectarShootingMot).velocity==0;
  if(stall){
   sample(6101,0);
   assert operationStatus==OperationStatus.TIMED_OUT && robot.conveyorMot.power==0 && wheel.velocity==0;
   sample(6200,1);
   assert wheel.velocity==0 && robot.conveyorMot.power==0;
  }else{
   sample(300,.94);sample(500,1);sample(590,.94);sample(600,.95);sample(719,1);
   assert wheel.velocity>0 && robot.conveyorMot.power==0;
   sample(720,1);
   assert robot.conveyorMot.power==(nectar?NECTAR_CONVEYOR_POWER:CONVEYOR_POWER);
   long end=720+(nectar?NECTAR_FEED_RUN_MS:FEED_RUN_MS);
   sample(end-1,1);assert robot.conveyorMot.power>0;
   sample(end,1);sample(end+100,1);
   assert operationStatus==OperationStatus.COMPLETED && wheel.velocity==0 && robot.conveyorMot.power==0;
  }
  assert totalBalls()==(other?2:0) && shotsCompleted==0;
  System.out.println("PASS setup single nectar="+nectar+" stalled="+stall+" other="+other);
 }
 boolean INDEX_BY_TICKS=true;
 int TICKS_PER_POLLEN_STORAGE=250,TICKS_PER_NECTAR_STORAGE=300;
 long conveyorStartMs,INDEX_TIMEOUT_MS=1500,INDEX_RUN_MS=500;
 """+part('    private void serviceConveyorCompletion()', '    public static boolean DEPLOY_AFTER_FIRST_PATH')+part('    public boolean indexPollen()', '    private void beginFeed(')+part('    public boolean practiceIndexBusy()', '    void cancelPractice()')+part('    private boolean shotOwnsBelt()', '    private void updateConveyor()')+"""
 void practiceIndexCheck(){
  Motor belt=robot.conveyorMot;
  belt.pos=10; belt.busy=true;
  assert indexPollen() && !indexNectar() && practiceIndexBusy();
  assert belt.power==.8 && belt.goal==260 && pollenBed==1 && nectarBed==0;
  clock+=1499; serviceConveyorCompletion();assert belt.power==.8;
  clock++;serviceConveyorCompletion();assert belt.power==0 && !practiceIndexBusy();
  assert indexNectar() && belt.power==1 && belt.goal==310 && pollenBed==0 && nectarBed==1;
  belt.busy=false;serviceConveyorCompletion();assert !practiceIndexBusy() && belt.power==0;
  assert pollenBed==1 && nectarBed==1;
  shotPhase=ShotPhase.FEEDING;assert !indexPollen() && !indexNectar();
  System.out.println("PASS practice index lane selection, power, ticks, timeout and feed exclusion");
 }
 void standbyCheck(){
  currentState=MechState.IDLE;
  clock=100;
  countPollen=1;
  updateDriveStandby(false,false);assert !tryDriveStandby();
  updateDriveStandby(true,false);assert tryDriveStandby();
  assert robot.pollenShootingMot.velocity==1120 && robot.nectarShootingMot.velocity==0;
  countPollen=0;countNectar=3;assert tryDriveStandby();
  assert robot.pollenShootingMot.velocity==0 && robot.nectarShootingMot.velocity==1120;
  countPollen=1; assert tryDriveStandby();
  assert robot.pollenShootingMot.velocity==1120 && robot.nectarShootingMot.velocity==1120;
  assert robot.conveyorMot.power==0;
  clock+=2999;updateDriveStandby(false,false);assert tryDriveStandby();
  clock++;updateDriveStandby(false,false);assert !tryDriveStandby();stopShooterMotors();
  assert robot.pollenShootingMot.velocity==0 && robot.nectarShootingMot.velocity==0;
  updateDriveStandby(true,true);assert !tryDriveStandby();
  updateDriveStandby(true,false);assert !tryDriveStandby();
  updateDriveStandby(false,false);assert !tryDriveStandby();
  updateDriveStandby(true,false);assert tryDriveStandby();
  currentState=MechState.INTAKE_FIELD;
  stagingBelt=true;assert !tryDriveStandby();stagingBelt=false;
  reversingWheels=true;assert !tryDriveStandby();reversingWheels=false;
  reverseHold.begin(clock);assert !tryDriveStandby();clock+=500;assert tryDriveStandby();
  countPollen=0;assert !tryDriveStandby();
  currentState=MechState.IDLE;
  countNectar=0;assert !tryDriveStandby();
  countNectar=3;assert tryDriveStandby();
  currentState=MechState.SHOOTING_HIVE;
  for(int i=0;i<20;i++){
   clock+=25;vNectarTps=1120;serviceContinuousFire(clock,true);
   assert !flowing && robot.conveyorMot.power==0 && targetNectarTps>1120;
  }
  for(int i=0;i<6;i++)tick(false,false);
  assert flowing && !standbyActive;
  System.out.println("PASS standby lanes, stop, timeout, intake priority and ramp to shot");
 }
 void tick(boolean drop, boolean belt) {
  clock+=25; rawPosMs=clock;
  if (belt && robot.conveyorMot.power>0) robot.conveyorMot.pos+=18;
  vPollenTps=targetPollenTps*(drop?.75:1);
  vNectarTps=targetNectarTps*(drop?.75:1);
  rawPosP+=Math.round(vPollenTps*.025); rawPosN+=Math.round(vNectarTps*.025);
  serviceContinuousFire(clock,true); serviceExitDetect();
  if(drop || hiveDriveBusy) assert robot.conveyorMot.power==0;
 }
 void cycle(int p,int n,boolean dual){
  countPollen=p;countNectar=n;
  if(dual){poseX=91;poseY=29;poseHeadingDeg=-176;}
  hiveDriveBusy=true;for(int i=0;i<20;i++)tick(false,true);
  hiveDriveBusy=false;
  for(int i=0;i<25;i++)tick(false,false);
  assert flowing;
  tick(true,false);tick(true,false);tick(false,false);
  assert shotsCompleted==0;
  for(int k=0;k<(dual?Math.max(p,n):p+n);k++){
   for(int i=0;i<24;i++)tick(false,true);
   assert flowing;
   tick(true,true);tick(true,true);tick(false,true);
   assert !flowing;
   assert shotsCompleted==(dual?Math.min(k+1,p)+Math.min(k+1,n):k+1):shotsCompleted;
  }
  assert totalBalls()==0 && robot.conveyorMot.power==0 && pollenExits==p && nectarExits==n;
  System.out.println("PASS P="+p+" N="+n+" dual="+dual+" exits="+shotsCompleted+" belt stopped");
 }
 // Run the production gamepad loop against the same simulated wheel and belt.
 static class Gamepad {
  boolean a,b,x,y,start,left_bumper,right_bumper,left_stick_button,right_stick_button;
  boolean dpad_left,dpad_up,dpad_right,dpad_down;
  double left_trigger,right_trigger,left_stick_x,left_stick_y,right_stick_x;
 }
 static class Pose {
  double px,py,angle;
  Pose(double x,double y,double h){px=x;py=y;angle=h;}
  double x(){return px;} double y(){return py;} double heading(){return angle;}
 }
 static class Constants {
  static class Config {
   Config maxVelocityConstraint=this;
   double at(double v){return v;}
  }
  static Config foresightConfig=new Config();
 }
 static class Paths {
  Pose end;
  static Paths line(Pose a,Pose b){
   assert Math.hypot(b.x()-a.x(),b.y()-a.y())>0;
   Paths path=new Paths();path.end=b;return path;
  }
  Paths linear(Pose a,Pose b){assert b==end;return this;}
  Paths with(double speed){assert speed==20;return this;}
 }
 static class Follower {
  Pose p,target; double f,l,r;boolean moving;int paths;
  void manual(double x,double y,double t){moving=false;f=x;l=y;r=t;}
  void follow(Paths path){moving=true;target=path.end;paths++;}
  void hold(Pose pose){target=pose;}
  boolean following(){return moving;}
  void setPose(Pose pose){p=pose;} Pose pose(){return p;} void update(){}
 }
 static class MatchState {
  static int countPollen,countNectar,cellPollenIn,cellNectarIn;
  static double poseX,poseY,headingDeg;
  static boolean isFresh(boolean side){return false;}
  static String summary(boolean side){return "handoff";}
 }
 static class Red {static Pose START=new Pose(56,12,Math.PI/2);}
 static class Blue {static Pose START=new Pose(88,12,Math.PI/2);}
 static class Display {
  void addData(String a,String b){} void addLine(String s){} void update(){}
 }
 void practiceEvent(String msg){}
 void logControls(Gamepad a,Gamepad b){}
 boolean isOperationComplete(){return matchVolley!=null && matchVolley.finished;}
 String getShotNote(){return shotNote;}
 MechState getState(){return currentState;}
 boolean isDeployed(){return deployDone;}
 boolean receiving;
 double flowerRangeIn(){return Double.NaN;}
 double FLOWER_DEPLOY_IN=19.5,FLOWER_RETRACT_IN=20,FLOWER_INTAKE_IN=16.5;
 """+part('    public static double FLOWER_REST', '    // Gates pollen')+part('    private void scoopTo(', '    public boolean isDeployed()')+"""
 void updatePose(double x,double y,double h){}
 double wheelFraction=1;
 void update(){
  if(matchVolley!=null) matchTick(wheelFraction,wheelFraction,flowing?15:0);
  else clock+=25;
  serviceBedDrop(clock);
  serviceScoop();
 }
 """+part('    public static long BED_DROP_MS', '    // ---- settle pulse').replace('    private boolean bedDropActive = false;', '')+"""
 static class Manual extends VolleySim {
  VolleySim mech=this;
  Gamepad gamepad1=new Gamepad(),gamepad2=new Gamepad();
  Follower follower=new Follower();
  Display telemetry=new Display();
  boolean team(){return blue;}
  String alliance(){return blue?"Blue":"Red";}
  void show(){}
  @Override void setState(MechState state){
   super.setState(state);
   if(state==MechState.IDLE) cancelPractice();
  }
  @Override void cancelPractice(){
   super.cancelPractice(); currentState=MechState.IDLE;bedDropActive=false;
  }
  """+drive_part('    private boolean blue,','    private MatchState.Alliance team()')+drive_part('    @Override public void init_loop()', '    private void show()')+"""
  void frames(int count){for(int i=0;i<count;i++)loop();}
  void prepare(boolean isBlue){
   blue=isBlue;enableHiveDrive();shots.putAll(table());start();
   assert Math.abs(goal.x()-(blue?80.816:55.30))<.001 && goal.y()==34.22 && goal.heading()==Math.PI/2;
  }
  void stopped(){
   assert auto==AutoStep.OFF && !follower.following() && !mech.hasMatchVolley();
   assert robot.conveyorMot.power==0 && targetPollenTps==0 && targetNectarTps==0 && turret.angle==0;
  }
  void runAuto(boolean isBlue,int load){
   prepare(isBlue);countPollen=load&1;countNectar=load>>1;
   gamepad1.right_bumper=true;loop();assert currentState==MechState.INTAKE_FIELD;
   gamepad1.right_bumper=false;gamepad1.a=true;loop();
   assert auto==AutoStep.APPROACH && currentState==MechState.IDLE;
   assert follower.target==goal && follower.paths==1;
   follower.p=goal;frames(16);
   assert auto==AutoStep.APPROACH && targetPollenTps==0;
   follower.moving=false;steady=false;frames(15);
   assert auto==AutoStep.SETTLE && !mech.hasMatchVolley();
   steady=true;frames(10);assert !mech.hasMatchVolley();
  loop();assert auto==AutoStep.POLLEN && mech.matchVolley.rpm==2952 && mech.matchVolley.hood==62.3;
   assert turret.angle==0 && robot.conveyorMot.power<0;
   int feedP=0,feedN=0;
   for(int i=0;i<130 && auto==AutoStep.POLLEN;i++){
    if(mech.flowing){assert pollenBed==1 && nectarBed==0;feedP++;}
    loop();
   }
   assert feedP==36 && auto==AutoStep.NECTAR && turret.angle==-21.8;
   assert mech.matchVolley.rpm==3083 && mech.matchVolley.hood==70 && targetPollenTps==0;
   turret.settled=false;frames(36);assert targetNectarTps>0 && robot.conveyorMot.power==0;
   turret.settled=true;
   for(int i=0;i<110 && auto==AutoStep.NECTAR;i++){
    if(mech.flowing){assert pollenBed==0 && nectarBed==1;feedN++;}
    loop();
   }
   assert feedN==68;frames(12);stopped();
   assert follower.paths==1 && follower.pose()==goal && status.equals("Both timed feeds complete");
  }
  void autoAbort(int fault){
   prepare(false);
   if(fault==0)robot.pinpoint.status="OFFLINE";
   if(fault==1)follower.p=new Pose(55,103,Math.PI/2);
   if(fault==2)gamepad1.start=true;
   if(fault==3)gamepad1.left_stick_x=.5;
   if(fault>=9)follower.p=goal;
   gamepad1.a=true;loop();
   if(fault<4){assert follower.paths==0;stopped();return;}
   if(fault==4){frames(265);assert status.contains("timeout");}
   if(fault==5){gamepad1.b=true;loop();gamepad1.b=false;}
   if(fault==6){gamepad1.right_stick_x=.5;loop();assert follower.r==.5;}
   if(fault==7){robot.pinpoint.status="OFFLINE";loop();}
   if(fault==8){follower.moving=false;follower.p=new Pose(goal.x(),goal.y(),0);frames(265);}
   if(fault>=9){
    assert follower.paths==0;
    if(fault==9){wheelFraction=.5;frames(390);assert status.contains("Spin timeout");}
    else {
     frames(39);assert auto==AutoStep.POLLEN && mech.flowing;
     if(fault==10){gamepad2.b=true;loop();gamepad2.b=false;}
     if(fault==11){follower.p=new Pose(goal.x()+2,goal.y(),goal.heading());loop();}
     if(fault>=12){
      frames(55);assert auto==AutoStep.NECTAR && turret.angle==-21.8;
      if(fault==12)gamepad1.b=true;
      if(fault==13)robot.pinpoint.status="OFFLINE";
      if(fault==14)gamepad1.left_stick_y=.5;
      if(fault==15)gamepad2.left_stick_button=true;
      loop();gamepad1.b=gamepad2.left_stick_button=false;
     }
    }
   }
   stopped();frames(4);stopped();
  }
  void manualOrder(boolean isBlue, Preset lane, boolean padFirst){
   prepare(isBlue);
   robot.pinpoint.status="NOT_READY";
   countPollen=countNectar=0;
   boolean far=lane==Preset.POLLEN_FAR || lane==Preset.NECTAR_FAR;
   Gamepad g=gamepad2;
   if(padFirst){g.dpad_up=far;g.dpad_down=!far;}
   else if(lane.nectar)g.a=true;
   // Blue log: Up preceded Y by 639 ms, Down preceded Y by 624 ms.
   long delay=far?639:624;
   loop();clock+=delay-25;
   assert !mech.hasMatchVolley();
   g.dpad_up=far;g.dpad_down=!far && (padFirst || lane.nectar);g.y=!lane.nectar;g.a=lane.nectar;
   loop();
   assert mech.hasMatchVolley() && mech.matchVolley.preset==lane : alliance()+" "+lane+" padFirst="+padFirst;
   assert selected==lane && follower.paths==0 && turret.angle==0;
   assert (lane.nectar?targetNectarTps:targetPollenTps)==RobotHardware.rpmToTicksPerSec(shots.get(lane).rpm);
   assert (lane.nectar?targetPollenTps:targetNectarTps)==0;
   // A tap must latch through spin-up even if released immediately.
   if(padFirst)g.a=g.y=false;
   else g.dpad_up=g.dpad_down=false;
   frames(24);assert mech.flowing && robot.conveyorMot.power==1;
   frames(120);stopped();
   if(padFirst){g.y=!lane.nectar;g.a=lane.nectar;loop();stopped();}
  }
  void oneTap(boolean isBlue){
   Gamepad g=gamepad2;
   g.y=true;prepare(isBlue);loop();stopped();
   g.dpad_up=true;loop();stopped();
   g.dpad_up=g.y=false;loop();
   g.y=g.b=true;loop();g.b=false;loop();stopped();
   g.y=false;loop();g.y=g.a=true;loop();g.a=false;loop();stopped();
   g.y=false;loop();g.left_stick_button=g.y=true;loop();
   g.left_stick_button=false;frames(85);stopped();
   countPollen=countNectar=0; robot.pinpoint.status="NOT_READY";
   g.y=false;loop();g.y=true;loop();
   assert selected==Preset.POLLEN_CLOSE && mech.hasMatchVolley();
   assert mech.matchVolley.rpm==2952 && mech.matchVolley.hood==62.3 && turret.angle==0;
   g.y=false;frames(24);assert mech.flowing && robot.conveyorMot.power==1;
   g.y=true;frames(120);stopped(); // No deferred request from the active feed.
   g.dpad_up=true;loop();stopped();g.dpad_up=false;loop();stopped();
   g.y=false;loop();g.y=true;loop();assert mech.hasMatchVolley();
   gamepad1.b=true;loop();gamepad1.b=false;loop();stopped();
   g.y=false;loop();g.y=true;loop();assert mech.hasMatchVolley();
   frames(150);stopped(); // No automatic repeat when held for a whole cycle.
   g.y=false;loop();shots.clear();g.y=true;loop();stopped();
  }
  void driveResponse(boolean isBlue){
   prepare(isBlue);
   Gamepad a=gamepad1;
   for(double h:new double[]{Math.PI/2,0,-Math.PI/2,Math.PI}){
    follower.p=new Pose(56,12,h);
    for(double stick:new double[]{-1,-.8,-.4,.4,.8,1}){
     double full=Math.copySign(Math.min(1,Math.abs(stick)/.8),stick);
     if(isBlue)full=-full;
     for(double lt:new double[]{0,.5,.51,1}){
      a.left_trigger=lt;
      a.left_stick_y=-stick;a.left_stick_x=0;loop();
      assert Math.abs(follower.f-full*Math.cos(h))<1e-6 && Math.abs(follower.l+full*Math.sin(h))<1e-6;
      assert Math.abs(driveCommand-Math.abs(full))<1e-6;
      a.left_stick_y=0;a.left_stick_x=stick;loop();
      assert Math.abs(follower.f+full*Math.sin(h))<1e-6 && Math.abs(follower.l+full*Math.cos(h))<1e-6;
     }
    }
   }
   a.left_stick_x=.1;a.left_stick_y=0;loop();assert follower.f==0 && follower.l==0;
   a.left_stick_x=.8;a.left_stick_y=-.8;loop();
   assert Math.abs(Math.hypot(follower.f,follower.l)-1)<1e-6;
   a.left_stick_y=a.left_stick_x=0;a.right_stick_x=.65;
   for(double lt:new double[]{0,.5,.51,1}){
    a.left_trigger=lt;loop();assert follower.r==.65;
   }
  }
  void controls(boolean isBlue){
   blue=isBlue;
   enableHiveDrive();
   shots.putAll(table());
   assert shots.size()==4;
   Gamepad a=gamepad1,g=gamepad2;
   g.right_trigger=1;g.dpad_up=true;init_loop();
   assert selected==Preset.POLLEN_CLOSE;
   g.dpad_up=false;g.right_trigger=0;init_loop();g.dpad_up=true;init_loop();g.a=true;init_loop();
   assert selected==Preset.NECTAR_FAR;
   g.dpad_up=false;init_loop();g.dpad_left=true;init_loop();
   assert selected==Preset.NECTAR_FAR;
   g.dpad_left=false;init_loop();g.dpad_up=true;init_loop();
   g.right_bumper=true;g.left_stick_y=-1;init_loop();init_loop();
   assert shots.get(Preset.NECTAR_FAR).rpm==3433 && shots.get(Preset.NECTAR_FAR).hood==77.5;
   assert shots.get(Preset.POLLEN_FAR).rpm==2962;
   start();loop();assert mech.matchVolley==null && activeConveyor==ConveyorType.NONE;
   g.right_bumper=false;g.left_stick_y=0;g.a=false;g.dpad_up=false;
   a.left_stick_y=-1;a.right_stick_x=.7;a.left_trigger=1;loop();
   assert Math.abs(follower.l-(isBlue?1:-1))<1e-6 && Math.abs(follower.r-.7)<1e-6;
   a.y=true;a.dpad_right=true;g.y=true;g.a=true;g.right_stick_button=true;
   loop();assert currentState==MechState.IDLE;
   assert robot.flowerIntake.position==.435;
   // Align the first 25 ms loop with the start of a full 500 ms shake cycle.
   clock=(clock/500+2)*500-25;
   a.x=true;
   for(int elapsed=0;elapsed<=500;elapsed+=25){
    loop();
    assert mech.manualScoop && robot.flowerIntake.position==(elapsed%500<250?.310:.360);
   }
   a.x=false;loop();assert !mech.manualScoop && robot.flowerIntake.position==.435;
   a.right_bumper=true;loop();loop();assert currentState==MechState.INTAKE_FIELD;
   a.x=true;loop();assert robot.flowerIntake.position!=.435;
   a.x=false;loop();assert robot.flowerIntake.position==.435 && currentState==MechState.INTAKE_FIELD;
   a.right_bumper=false;g.x=true;loop();assert currentState==MechState.IDLE;
   g.x=false;loop();g.x=true;a.right_bumper=true;loop();assert currentState==MechState.INTAKE_FIELD;
   a.right_bumper=false;g.x=false;g.dpad_down=true;loop();assert mech.matchVolley==null;
   g.a=false;loop();assert mech.matchVolley==null;
   g.dpad_down=false;loop();g.dpad_up=true;g.dpad_right=true;loop();
   g.dpad_right=false;loop();assert mech.matchVolley==null;
   g.dpad_up=false;g.y=false;loop();
   for(boolean nectar:new boolean[]{false,true}){
    g.left_trigger=nectar?0:1;g.right_trigger=nectar?1:0;
    g.dpad_up=true;loop();assert mech.matchVolley==null;
    g.dpad_up=false;loop();
    g.dpad_down=true;loop();assert mech.matchVolley==null;
    g.dpad_down=false;loop();
    g.a=nectar;loop();assert mech.matchVolley==null;
    g.dpad_left=true;g.y=!nectar;loop();assert mech.matchVolley==null;
    g.dpad_left=false;loop();g.dpad_right=true;loop();assert mech.matchVolley==null;
    g.dpad_right=false;g.a=g.y=false;loop();
   }
   g.left_trigger=g.right_trigger=0;
   g.a=true;g.start=true;g.dpad_up=true;loop();g.start=false;loop();
   assert mech.matchVolley==null;g.dpad_up=false;loop();
   countPollen=countNectar=0; robot.pinpoint.status="NOT_READY";
   for(Preset p:Preset.values()){
    g.a=p.nectar;g.y=!p.nectar;
    g.dpad_down=p==Preset.POLLEN_CLOSE || p==Preset.NECTAR_CLOSE;
    g.dpad_up=p==Preset.POLLEN_FAR || p==Preset.NECTAR_FAR;
    loop();assert mech.matchVolley!=null && mech.matchVolley.preset==p && robot.conveyorMot.power<0;
    assert mech.matchVolley.rpm==shots.get(p).rpm && mech.matchVolley.hood==shots.get(p).hood;
    assert turret.angle==0 && follower.paths==0;
    for(int i=0;i<25;i++)loop();
    assert mech.flowing;
    if(p==Preset.POLLEN_CLOSE || p==Preset.NECTAR_CLOSE){
     a.b=p.nectar;g.b=!p.nectar;loop();
     assert targetPollenTps==0 && targetNectarTps==0 && robot.conveyorMot.power==0 && follower.r==0;
     a.b=g.b=false;
    }else if(p==Preset.POLLEN_FAR){
     g.left_stick_button=true;loop();g.left_stick_button=false;
     assert bedsDropped() && robot.conveyorMot.power==0 && targetPollenTps==0;
     for(int i=0;i<82;i++)loop();
     assert !bedsDropped() && pollenBed==1 && nectarBed==1;
    }else for(int i=0;i<100;i++)loop();
    loop();assert mech.matchVolley==null && robot.conveyorMot.power==0;
    g.a=g.y=g.dpad_down=g.dpad_up=false;loop();
   }
   shots.clear();g.a=true;g.y=false;g.dpad_down=true;loop();assert mech.matchVolley==null;
   System.out.println("PASS Hive Drive "+alliance()+" tuning, START, field drive, intake, scoop, B, jam and held inputs");
  }
 }
 public static void main(String[] args) throws java.io.IOException {
  csv=new String(java.nio.file.Files.readAllBytes(java.nio.file.Paths.get(args[0],HiveVolley.CSV)),java.nio.charset.StandardCharsets.UTF_8);
  checkCsv();
  for(ShooterAdapter.Alliance side:ShooterAdapter.Alliance.values())new SetupClose().check(side);
  for(boolean isBlue:new boolean[]{false,true})
   for(Preset lane:Preset.values())
    for(boolean padFirst:new boolean[]{true,false})
     new Manual().manualOrder(isBlue,lane,padFirst);
  for(boolean isBlue:new boolean[]{false,true}){
   new Manual().oneTap(isBlue);
   new Manual().driveResponse(isBlue);
  }
  System.out.println("PASS Hive Drive both alliances: Blue reverses both axes at 4 headings, unchanged turn, full command at 80% stick, LT disabled, Y alone, hold/rearm, 16 zero-count presets");
  for(boolean isBlue:new boolean[]{false,true})
   for(int load=0;load<4;load++)new Manual().runAuto(isBlue,load);
  for(int fault=0;fault<16;fault++)new Manual().autoAbort(fault);
  System.out.println("PASS Hive Drive G1 A: 8 Red/Blue runs, one pose, both feeds, pivot and recenter, 16 interlock/abort cases");
  new Manual().controls(false);new Manual().controls(true);
  for(ShooterAdapter.Alliance side:ShooterAdapter.Alliance.values())
   for(HiveVolley.Preset preset:HiveVolley.Preset.values())
    for(int load=0;load<4;load++)new VolleySim().matchCheck(side,preset,load&1,load>>1);
  for(ShooterAdapter.Alliance side:ShooterAdapter.Alliance.values()){
   VolleySim auto=new VolleySim();
   auto.deployDone=false;
   auto.robot.intakeMot.power=.9;
   auto.enableAutoShots();
   assert auto.robot.intakeMot.power==0;
   auto.armDeploy();
   for(long t=1;t<=DEPLOY_MS+DEPLOY_SCOOP_DELAY_MS+350;t+=25){
    auto.serviceDeploy(t);
    assert !auto.deployDone && auto.robot.intakeMot.power==0 && auto.robot.flowerIntake.position==0;
   }
   for(double power:new double[]{-1,-.9,0,.3,.6,.9,1}){
    auto.setIntakePower(power);
    assert auto.robot.intakeMot.power==0;
   }
   auto.turret.angle=21.8;
   assert auto.startMatchVolley(table().get(HiveVolley.Preset.NECTAR_CLOSE))!=null;
   auto.matchCheck(side,HiveVolley.Preset.POLLEN_CLOSE,4,0);
   VolleySim tele=new VolleySim();
   tele.deployDone=false;
   tele.enableHiveDrive();tele.armDeploy();tele.serviceDeploy(1);
   assert tele.robot.intakeMot.power==.60 && !tele.deployDone;
   long cutoff=1+DEPLOY_MS, ready=cutoff+DEPLOY_SCOOP_DELAY_MS;
   tele.serviceDeploy(cutoff-1);assert tele.robot.intakeMot.power==.60 && !tele.deployDone;
   tele.serviceDeploy(cutoff);assert tele.robot.intakeMot.power==0 && !tele.deployDone;
   tele.serviceDeploy(ready-1);assert !tele.deployDone;
   tele.serviceDeploy(ready);assert tele.deployDone && tele.robot.flowerIntake.position==.435;
  }
  System.out.println("PASS Close Park and all auto shots 0% intake, arm stowed, full belt feed, Hive Drive deploy and 90% assist");
  new VolleySim().matchExitCheck(false);
  new VolleySim().matchExitCheck(true);
  new VolleySim().matchFaultCheck();
  System.out.println("PASS Hive Drive: 32 combinations, no pose, selected lane only, RPM dip, timed feeds, exit counters, timeout and jam");
  for(boolean nectar:new boolean[]{false,true}){
   new VolleySim().slowWheelCheck(nectar,true);
   new VolleySim().slowWheelCheck(nectar,false);
   new VolleySim().singleCheck(nectar,false,false);
   new VolleySim().singleCheck(nectar,true,false);
   new VolleySim().singleCheck(nectar,false,true);
  }
  new VolleySim().practiceIndexCheck();
  new VolleySim().standbyCheck();
  for(ShooterAdapter.Alliance alliance:ShooterAdapter.Alliance.values()){
   for(ShooterAdapter.Ball ball:ShooterAdapter.Ball.values()){
    VolleySim trial=new VolleySim();
    trial.shooter=new ShooterAdapter(alliance);
    boolean pollen=ball==ShooterAdapter.Ball.POLLEN;
    trial.countPollen=pollen?1:0;trial.countNectar=pollen?0:1;
    if(alliance==ShooterAdapter.Alliance.RED)trial.poseX=63.19;
    ShooterAdapter.Target side=ShooterAdapter.Target.AUDIENCE_SIDE;
    ShooterAdapter.Shot manual=new ShooterAdapter.Shot(true,-7.5,65,3210,25,90,100);
    trial.shooter.setupTrial(side,ball,manual);
    assert !trial.shooter.planForLoad(side,trial.poseX,31.25,90,1,1).valid;
    assert !trial.shooter.planForLoad(side,0,0,90,trial.countPollen,trial.countNectar).valid;
    assert !trial.shooter.planForLoad(ShooterAdapter.Target.SCORING_SIDE,trial.poseX,31.25,90,
            trial.countPollen,trial.countNectar).valid;
    trial.tick(false,false);
    assert trial.robot.conveyorMot.power==0;
    for(int i=0;i<12;i++)trial.tick(false,false);
    assert trial.turret.angle==-7.5:trial.shotNote;
    assert (pollen?trial.robot.hoodPollen.position:trial.robot.hoodNectar.position)
             ==(pollen?HoodMap.pollenPos(65):HoodMap.nectarPos(65));
    assert (pollen?trial.robot.pollenShootingMot.velocity:trial.robot.nectarShootingMot.velocity)
             ==RobotHardware.rpmToTicksPerSec(3210);
    assert trial.flowing;
    trial.shooter.setupTrial(null,null,null);
    ShooterAdapter.FirePlan reset=trial.shooter.planForLoad(side,trial.poseX,31.25,90,trial.countPollen,trial.countNectar);
    assert reset.valid && (pollen?reset.pollen:reset.nectar).rpm!=3210;
    System.out.println("PASS CELLSHOT "+alliance+" "+ball+" turret, hood, wheel, feed");
   }
  }
  new VolleySim().cycle(0,3,false);new VolleySim().cycle(4,0,false);
  new VolleySim().cycle(1,2,false);new VolleySim().cycle(1,2,true);
  VolleySim v=new VolleySim();v.countNectar=3;v.poseHeadingDeg=-90;
  for(int i=0;i<60;i++)v.tick(false,true);
  assert !v.flowing && v.targetNectarTps==0 && v.robot.conveyorMot.power==0;
  System.out.println(v.shotNote);
 }
}
"""

def run():
    jdk = Path(os.environ['JAVA_HOME']) / 'bin' if os.environ.get('JAVA_HOME') else Path('')
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        fixture = tmp / 'VolleySim.java'
        fixture.write_text(s.replace('System.currentTimeMillis()', 'clock').replace('System.nanoTime() / 1000000L', 'clock').replace('System.nanoTime()/1000000L','clock'), encoding='utf8')
        constants = [line for line in hardware.splitlines() if re.search(
            r'public static (final )?double (LIMELIGHT_|SHOOTER_WHEEL_DIA_M|SHOOTER_EFF_|SHOOTER_TICKS_PER_REV)', line)]
        stub = tmp / 'RobotHardware.java'
        stub.write_text('package org.firstinspires.ftc.teamcode.robot;\npublic class RobotHardware {\n'
                        + '\n'.join(constants) + """
    public static double shooterEfficiency(boolean nectar) {
        return nectar ? SHOOTER_EFF_NECTAR : SHOOTER_EFF_POLLEN;
    }
    static double rpmToTicksPerSec(double rpm) { return rpm * SHOOTER_TICKS_PER_REV / 60; }
}
""", encoding='utf8')
        field = robot.parent / 'field'
        sources = [stub, fixture, robot / 'HiveVolley.java', robot / 'HoodMap.java', robot / 'ShooterAdapter.java', robot / 'BoxCalibration.java', robot / 'PracticeDrive.java', robot / 'HiveTagFix.java',
                   robot / 'HiveGuard.java', robot / 'DriveStandby.java', robot / 'IntakeProfile.java', field / 'ShooterRed.java', field / 'ShooterBlue.java', field / 'CellShotFit.java',
                   tools / 'TagChecks.java', tools / 'PracticeChecks.java', tools / 'CellShotChecks.java', tools / 'BoxChecks.java', tools / 'HiveShotChecks.java', tools / 'HiveGuardChecks.java']
        subprocess.run([str(jdk / 'javac'), '-encoding', 'UTF-8', '-d', tmp, *sources], check=True)
        for test in ('TagChecks','PracticeChecks','CellShotChecks','BoxChecks','HiveShotChecks', 'HiveGuardChecks', 'VolleySim'):
            subprocess.run([str(jdk / 'java'), '-ea', '-cp', tmp,
                            'org.firstinspires.ftc.teamcode.robot.' + test,
                            *([tools.parent / 'TeamCode/src/main/assets'] if test=='VolleySim' else [])], check=True)


if __name__ == '__main__':
    run()

