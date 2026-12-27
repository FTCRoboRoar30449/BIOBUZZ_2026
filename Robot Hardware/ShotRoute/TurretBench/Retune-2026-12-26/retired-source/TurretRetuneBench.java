package org.firstinspires.ftc.teamcode.robot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import java.util.*;
@TeleOp(name="Turret Retune Bench",group="calibration")
public final class TurretRetuneBench extends LinearOpMode {
 private List<DcMotor> motors;
 private Servo servo;
 private DcMotor encoder;
 private List<VoltageSensor> supplies;
 private double v0=Double.NaN,v1=Double.NaN;
 private String servoSetup="";
 private PrintWriter out;
 private int zero;
 private TurretController controller;
 private boolean controlMode,nectar;
 private boolean trims,loaded,combined,benchP,stationaryLoad,motorsRunning,forcePCombined,aimFirstLoad,simulatedFeed,autoStart;
 private DcMotorEx pWheel,nWheel,belt;
 private PIDFCoefficients oldP,oldN;
 private double[] overrideP,overrideN;
 private int startStagger;
 private final AdaptivePollenSpeed pSpeed=new AdaptivePollenSpeed(),nSpeed=new AdaptivePollenSpeed();
 private double rpmP,rpmN,commandP,commandN,ampsP,ampsN,ampsB,beltVelocity;
 private long loadStart=-1,currentAt=-1,lowSince=-1,highSince=-1,steadyHighSince=-1,beltStart=-1;
 private double current(DcMotorEx m){try{return m.getCurrent(CurrentUnit.AMPS);}catch(Exception e){return Double.NaN;}}
 private void configureLoad(){
  servoSetup="BEFORE\n"+ShootingBenchState.snapshot(hardwareMap);
  ShootingBenchState.apply(hardwareMap);
  servoSetup+="CONTROLLED P70 N72 both beds engaged\n"+ShootingBenchState.snapshot(hardwareMap);
  pWheel=hardwareMap.get(DcMotorEx.class,"pollenShootingMot");nWheel=hardwareMap.get(DcMotorEx.class,"nectarShootingMot");belt=hardwareMap.get(DcMotorEx.class,"conveyorMot");
  if(autoStart)startStagger=(int)AdaptivePollenSpeed.dualStartDelay(volts());
  oldP=pWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);oldN=nWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
  for(DcMotorEx m:new DcMotorEx[]{pWheel,nWheel}){m.setPower(0);m.setDirection(DcMotor.Direction.FORWARD);m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);m.setVelocityPIDFCoefficients(RobotHardware.SHOOTER_KP,RobotHardware.SHOOTER_KI,RobotHardware.SHOOTER_KD,RobotHardware.SHOOTER_KF);}
  combined=AdaptivePollenSpeed.combinedProfile(volts());benchP=AdaptivePollenSpeed.useBenchGains(volts());
  if(combined){pWheel.setVelocityPIDFCoefficients(3.2,.125,0,13.35);nWheel.setVelocityPIDFCoefficients(3.2,.135,0,13.95);}
  else if(benchP)pWheel.setVelocityPIDFCoefficients(AdaptivePollenSpeed.KP,AdaptivePollenSpeed.KI,AdaptivePollenSpeed.KD,AdaptivePollenSpeed.KF);
  if(forcePCombined)pWheel.setVelocityPIDFCoefficients(3.2,.125,0,13.35);
  if(overrideP!=null)pWheel.setVelocityPIDFCoefficients(overrideP[0],overrideP[1],overrideP[2],overrideP[3]);
  if(overrideN!=null)nWheel.setVelocityPIDFCoefficients(overrideN[0],overrideN[1],overrideN[2],overrideN[3]);
  android.util.Log.i("TurretRetune","actual gains P="+pWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)+" N="+nWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
  belt.setPower(0);belt.setDirection(RobotHardware.CONVEYOR_DIR);belt.setMode(DcMotor.RunMode.RUN_USING_ENCODER);belt.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
 }
 private void serviceLoad(int step) throws Exception {
  if(!loaded || step<=0){
   motorsRunning=false;off();loadStart=lowSince=highSince=steadyHighSince=beltStart=-1;pSpeed.reset();nSpeed.reset();commandP=commandN=0;
   if(pWheel!=null){rpmP=RobotHardware.ticksPerSecToRpm(pWheel.getVelocity());rpmN=RobotHardware.ticksPerSecToRpm(nWheel.getVelocity());beltVelocity=belt.getVelocity();}
   return;
  }
  motorsRunning=true;
  for(DcMotor m:motors)if(m!=pWheel && m!=nWheel && m!=belt)m.setPower(0);
  long now=System.currentTimeMillis();if(loadStart<0)loadStart=now;
  rpmP=RobotHardware.ticksPerSecToRpm(pWheel.getVelocity());rpmN=RobotHardware.ticksPerSecToRpm(nWheel.getVelocity());beltVelocity=belt.getVelocity();
  commandP=pSpeed.update(now,rpmP,3035,benchP);commandN=now-loadStart<startStagger?0:combined?nSpeed.update(now,rpmN,3245,true):3245;
  pWheel.setVelocity(RobotHardware.rpmToTicksPerSec(commandP));nWheel.setVelocity(RobotHardware.rpmToTicksPerSec(commandN));boolean beltOn=!aimFirstLoad || simulatedFeed;belt.setPower(beltOn?.95:0);
  if(beltOn && beltStart<0)beltStart=now;if(!beltOn)beltStart=-1;
  if(now-currentAt>=100){ampsP=current(pWheel);ampsN=current(nWheel);ampsB=current(belt);currentAt=now;}
  if(!Double.isFinite(volts()) || volts()<10.5){if(lowSince<0)lowSince=now;if(now-lowSince>250)throw new IllegalStateException("low supply");}else lowSince=-1;
  if(ampsP>8||ampsN>8||ampsB>8){if(highSince<0)highSince=now;if(now-highSince>300)throw new IllegalStateException("motor overcurrent");}else highSince=-1;
  if(rpmP>3035*1.15 || rpmN>3245*1.15)throw new IllegalStateException("wheel overspeed P="+rpmP+" N="+rpmN);
  if(now-loadStart>5000 && (ampsP>4.5||ampsN>4.5||ampsB>4.5)){if(steadyHighSince<0)steadyHighSince=now;if(now-steadyHighSince>500)throw new IllegalStateException("sustained empty-load current");}else steadyHighSince=-1;
  if(now-loadStart>3000 && (rpmP<500||rpmN<500||(beltStart>=0 && now-beltStart>1000 && Math.abs(beltVelocity)<10)))throw new IllegalStateException("load motor stalled P="+rpmP+" N="+rpmN+" belt="+beltVelocity+" amps="+ampsP+"/"+ampsN+"/"+ampsB+" ticks="+pWheel.getCurrentPosition()+"/"+nWheel.getCurrentPosition());
 }

 private int quietMin=Integer.MAX_VALUE,quietMax=Integer.MIN_VALUE;
 private long start;
 private double volts(){
  double min=Double.POSITIVE_INFINITY;
  for(int i=0;i<supplies.size();i++){double v=supplies.get(i).getVoltage();if(i==0)v0=v;if(i==1)v1=v;if(Double.isFinite(v)&&v>0)min=Math.min(min,v);}
  return Double.isFinite(min)?min:Double.NaN;
 }
 private void off(){for(DcMotor m:motors)m.setPower(0);}
 private long ms(){return (System.nanoTime()-start)/1000000L;}
 private boolean hold(int step,double goal,double pulse,int duration)throws Exception {
  if(!Double.isFinite(pulse)||Math.abs(pulse)>105||Math.abs(goal)>105)throw new IllegalArgumentException("limit");
  if(stationaryLoad && step>0) {
   off();long coast=ms();
   while(opModeIsActive() && (Math.abs(pWheel.getVelocity())>100 || Math.abs(nWheel.getVelocity())>100) && ms()-coast<8000) {
    if(gamepad1.b||gamepad2.b){requestOpModeStop();return false;}off();sleep(20);
   }
   if(Math.abs(pWheel.getVelocity())>100 || Math.abs(nWheel.getVelocity())>100)throw new IllegalStateException("wheel coast incomplete; no turret move");
  }
  if(controller!=null) { if(step>0)controller.setPreparedPracticeDeg(goal,true); }
  else servo.setPosition(.39335+(stationaryLoad && step>0?Math.max(-105,pulse-10):pulse)/840.0);
  long began=ms();boolean acquired=false,rawFinal=!(stationaryLoad && controller==null && step>0);long readySince=-1;
  while(opModeIsActive() && ms()-began<duration){
   if(gamepad1.b||gamepad2.b){off();requestOpModeStop();return false;}
   if(!rawFinal && ms()-began>=2000){servo.setPosition(.39335+pulse/840.0);rawFinal=true;}
   if(controller!=null && step>0)controller.setPreparedPracticeDeg(goal,!aimFirstLoad ||
           (Math.abs(pWheel.getVelocity())<=100 && Math.abs(nWheel.getVelocity())<=100));
   simulatedFeed=acquired;
   boolean waitLoad=stationaryLoad && step>0 && (aimFirstLoad?controller!=null&&controller.isPreparingPracticeAim():ms()-began<4000);
   serviceLoad(waitLoad?0:step);
   if(controller!=null){controller.update();if(step>0){long now=System.currentTimeMillis();
    boolean speed=!loaded || (nectar ? HiveGuard.nearTrialSpeed(rpmN,3245) && rpmN<=3245*1.02 : HiveGuard.nearTrialSpeed(rpmP,3035) && rpmP<=3035*1.02);
    if(!acquired && controller.isSettled() && speed){if(readySince<0)readySince=now;if(now-readySince>=150){controller.markPreparedFeed(now);acquired=true;}}else if(!acquired)readySince=-1;
    if(trims && !acquired){if(nectar)controller.correctAdaptiveNectarDrift(now,speed);else controller.correctAdaptivePollenDrift(now,speed);}
   }}
   int raw=encoder.getCurrentPosition();
   if(step==0 && ms()-began>=duration-1000){quietMin=Math.min(quietMin,raw);quietMax=Math.max(quietMax,raw);}
   double measured=controller==null?-(raw-zero)*360.0/8192:controller.getMeasuredDeg();
   if(step>0 && Math.abs(measured)>105)throw new IllegalStateException("encoder travel limit");
   if(ms()>240000)throw new IllegalStateException("time limit");
   out.printf(Locale.US,"%d,%d,%d,%.6f,%.6f,%.9f,%d,%.6f,%.3f,%s,%s,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%d,%.2f,%s,%d,%d,%s,%.3f,%.3f%n",step,ms(),ms()-began,goal,pulse,servo.getPosition(),raw,measured,volts(),controller!=null?controller.isPreparingPracticeAim():!rawFinal,controller!=null&&controller.isSettled(),commandP,commandN,rpmP,rpmN,ampsP,ampsN,ampsB,belt==null?0:belt.getCurrentPosition(),beltVelocity,motorsRunning,pWheel==null?0:pWheel.getCurrentPosition(),nWheel==null?0:nWheel.getCurrentPosition(),acquired,v0,v1);
   out.flush();if(out.checkError())throw new IOException("log write failed");
   telemetry.addData("Step",step);telemetry.addData("Goal",goal);telemetry.addData("Measured",measured);telemetry.addData("Error",measured-goal);telemetry.update();sleep(20);
  }
  return opModeIsActive();
 }
 public void runOpMode(){
  try {
   motors=hardwareMap.getAll(DcMotor.class);off();
   encoder=hardwareMap.get(DcMotor.class,"intakeMot");encoder.setDirection(DcMotor.Direction.FORWARD);
   servo=hardwareMap.get(Servo.class,"turretRot");
   if(servo instanceof ServoImplEx)((ServoImplEx)servo).setPwmRange(new PwmControl.PwmRange(500,2500));
   supplies=new ArrayList<>();for(VoltageSensor sensor:hardwareMap.voltageSensor)supplies.add(sensor);
   for(com.qualcomm.hardware.lynx.LynxModule hub:hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class))hub.setBulkCachingMode(com.qualcomm.hardware.lynx.LynxModule.BulkCachingMode.AUTO);
   File dir=new File(AppUtil.FIRST_FOLDER,"TurretRetune");dir.mkdirs();
   List<double[]> plan=new ArrayList<>();
   File planFile=new File(hardwareMap.appContext.getFilesDir(),"turret-retune-plan.csv");
   byte[] bytes=new byte[(int)planFile.length()];int read=0;
   try(FileInputStream in=new FileInputStream(planFile)) {
    while(read<bytes.length){int n=in.read(bytes,read,bytes.length-read);if(n<0)break;read+=n;}
   }
   String text=new String(bytes,0,read,java.nio.charset.StandardCharsets.UTF_8);
   for(String row:text.split("[\\r\\n]+")) {
    row=row.trim();if(row.startsWith("start,")){String st=row.split(",")[1];autoStart=st.equals("auto");startStagger=autoStart?0:Integer.parseInt(st);if(startStagger<0||startStagger>1000)throw new IllegalArgumentException("start stagger");continue;}if(row.startsWith("gains,p,") || row.startsWith("gains,n,")){
     String[] gains=row.split(",");if(gains.length!=6)throw new IllegalArgumentException("gains format");
     double[] values=new double[4];for(int k=0;k<4;k++){values[k]=Double.parseDouble(gains[k+2]);if(!Double.isFinite(values[k]))throw new IllegalArgumentException("nonfinite gains");}
     if(values[0]<0 || values[0]>5 || values[1]<0 || values[1]>.3 || values[2]!=0 || values[3]<0 || values[3]>16)throw new IllegalArgumentException("gain limits");
     if(gains[1].equals("p"))overrideP=values;else overrideN=values;continue;
    }if(row.equals("gains,pollen-combined")){forcePCombined=true;continue;}if(row.equals("load,aim-first")){loaded=stationaryLoad=aimFirstLoad=true;continue;}if(row.equals("load,stationary")){loaded=stationaryLoad=true;continue;}if(row.equals("load,both")){loaded=true;continue;}if(row.equals("trim,on")){trims=true;continue;}if(row.startsWith("mode,")){controlMode=true;nectar=row.endsWith("nectar");continue;}if(row.startsWith("goal")||row.isEmpty())continue;
    String[] x=row.split(",");double g=Double.parseDouble(x[0]),pulse=Double.parseDouble(x[1]);int t=Integer.parseInt(x[2]);
    if(!Double.isFinite(g)||!Double.isFinite(pulse)||Math.abs(g)>100||Math.abs(pulse)>105||t<1000||t>24000||plan.size()>=70)throw new IllegalArgumentException("invalid plan");
    plan.add(new double[]{g,pulse,t});
   }
   if(plan.isEmpty())throw new IllegalStateException("empty plan bytes="+read+" path="+planFile);
   if(loaded)configureLoad();
   telemetry.addData("TURRET TEST",plan.size()+" moves, drive OFF, load="+loaded+", B stops");telemetry.update();
   android.util.Log.i("TurretRetune","plan moves="+plan.size());
   waitForStart();if(isStopRequested())return;
   start=System.nanoTime();zero=encoder.getCurrentPosition();
   File log=new File(dir,"run-"+System.currentTimeMillis()+".csv");out=new PrintWriter(new FileWriter(log));
   try(PrintWriter meta=new PrintWriter(new FileWriter(log.getPath()+".meta.txt"))){
    meta.println("plan="+text.replace('\n',';'));meta.println("startStaggerMs="+startStagger);
    meta.println("P_PIDF="+(pWheel==null?"OFF":pWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)));
    meta.println("N_PIDF="+(nWheel==null?"OFF":nWheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)));
    meta.println(servoSetup);for(int i=0;i<supplies.size();i++)meta.println("voltage"+i+"="+hardwareMap.getNamesOf(supplies.get(i))+" "+supplies.get(i).getConnectionInfo());
    meta.println("scale=840 encoderSign=-1 ticksPerRev=8192 center=.39335");
   }
   out.println("step,ms,step_ms,goal_deg,pulse_deg,servo,raw_ticks,encoder_deg,volts,preparing,ready,command_p_rpm,command_n_rpm,p_rpm,n_rpm,p_amps,n_amps,belt_amps,belt_ticks,belt_tps,load_active,p_ticks,n_ticks,acquired,v0,v1");
   if(controlMode) {
    DigitalChannel sw=hardwareMap.get(DigitalChannel.class,"magneticLimitSwitch");sw.setMode(DigitalChannel.Mode.INPUT);
    controller=new TurretController(servo,encoder,sw);controller.requireCalibrationFeedback();
    controller.zeroForPreparedPractice();
    if(!hold(0,0,0,7000))return;
    if(controller.isZeroing())throw new IllegalStateException("controller zero incomplete");
    controller.setTunedHive(true,nectar);
   } else {
   if(!hold(-1,-12,-12,2000))return;
   boolean quiet=false;
   for(int attempt=0;attempt<4;attempt++) {
    quietMin=Integer.MAX_VALUE;quietMax=Integer.MIN_VALUE;
    if(!hold(0,0,0,attempt==0?7000:5000))return;
    android.util.Log.i("TurretRetune","center min="+quietMin+" max="+quietMax);
    if((quietMax-quietMin)*360.0/8192<=.25){quiet=true;break;}
   }
   if(!quiet)throw new IllegalStateException("center not quiet after extended hold");
   zero=encoder.getCurrentPosition();
   }
   int step=0;
   for(double[] x:plan){if(!hold(++step,x[0],x[1],(int)x[2]))break;}
  } catch(Exception e){android.util.Log.e("TurretRetune","bench exception",e);telemetry.addData("BENCH STOP",e.toString());telemetry.update();}
  finally {if(motors!=null)off();if(oldP!=null)pWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,oldP);if(oldN!=null)nWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,oldN);if(servo!=null && start!=0 && !loaded)servo.setPosition(.39335);if(out!=null)out.close();requestOpModeStop();}
 }
}
