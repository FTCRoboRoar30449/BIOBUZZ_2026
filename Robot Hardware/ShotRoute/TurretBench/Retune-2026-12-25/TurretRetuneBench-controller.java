package org.firstinspires.ftc.teamcode.robot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.*;
@TeleOp(name="Turret Retune Bench",group="calibration")
public final class TurretRetuneBench extends LinearOpMode {
 private List<DcMotor> motors;
 private Servo servo;
 private DcMotor encoder;
 private VoltageSensor battery;
 private PrintWriter out;
 private int zero;
 private TurretController controller;
 private boolean controlMode,nectar;
 private int quietMin=Integer.MAX_VALUE,quietMax=Integer.MIN_VALUE;
 private long start;
 private double volts(){return battery.getVoltage();}
 private void off(){for(DcMotor m:motors)m.setPower(0);}
 private long ms(){return (System.nanoTime()-start)/1000000L;}
 private boolean hold(int step,double goal,double pulse,int duration)throws Exception {
  if(!Double.isFinite(pulse)||Math.abs(pulse)>105||Math.abs(goal)>105)throw new IllegalArgumentException("limit");
  if(controller!=null) { if(step>0)controller.setPreparedPracticeDeg(goal,true); }
  else servo.setPosition(.39335+pulse/840.0);
  long began=ms();
  while(opModeIsActive() && ms()-began<duration){
   off();
   if(gamepad1.b||gamepad2.b)requestOpModeStop();
   if(controller!=null)controller.update();
   int raw=encoder.getCurrentPosition();
   if(step==0 && ms()-began>=duration-1000){quietMin=Math.min(quietMin,raw);quietMax=Math.max(quietMax,raw);}
   double measured=controller==null?-(raw-zero)*360.0/8192:controller.getMeasuredDeg();
   if(step>0 && Math.abs(measured)>105)throw new IllegalStateException("encoder travel limit");
   if(ms()>240000)throw new IllegalStateException("time limit");
   out.printf(Locale.US,"%d,%d,%d,%.6f,%.6f,%.9f,%d,%.6f,%.3f,%s,%s%n",step,ms(),ms()-began,goal,pulse,servo.getPosition(),raw,measured,volts(),controller!=null&&controller.isPreparingPracticeAim(),controller!=null&&controller.isSettled());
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
   battery=hardwareMap.voltageSensor.iterator().next();
   File dir=new File(AppUtil.FIRST_FOLDER,"TurretRetune");dir.mkdirs();
   List<double[]> plan=new ArrayList<>();
   File planFile=new File(hardwareMap.appContext.getFilesDir(),"turret-retune-plan.csv");
   byte[] bytes=new byte[(int)planFile.length()];int read=0;
   try(FileInputStream in=new FileInputStream(planFile)) {
    while(read<bytes.length){int n=in.read(bytes,read,bytes.length-read);if(n<0)break;read+=n;}
   }
   String text=new String(bytes,0,read,java.nio.charset.StandardCharsets.UTF_8);
   for(String row:text.split("[\\r\\n]+")) {
    row=row.trim();if(row.startsWith("mode,")){controlMode=true;nectar=row.endsWith("nectar");continue;}if(row.startsWith("goal")||row.isEmpty())continue;
    String[] x=row.split(",");double g=Double.parseDouble(x[0]),pulse=Double.parseDouble(x[1]);int t=Integer.parseInt(x[2]);
    if(!Double.isFinite(g)||!Double.isFinite(pulse)||Math.abs(g)>100||Math.abs(pulse)>105||t<1000||t>8000||plan.size()>=70)throw new IllegalArgumentException("invalid plan");
    plan.add(new double[]{g,pulse,t});
   }
   if(plan.isEmpty())throw new IllegalStateException("empty plan bytes="+read+" path="+planFile);
   telemetry.addData("TURRET ONLY",plan.size()+" moves, other motors OFF, B stops");telemetry.update();
   android.util.Log.i("TurretRetune","plan moves="+plan.size());
   waitForStart();if(isStopRequested())return;
   start=System.nanoTime();zero=encoder.getCurrentPosition();
   File log=new File(dir,"run-"+System.currentTimeMillis()+".csv");out=new PrintWriter(new FileWriter(log));
   out.println("step,ms,step_ms,goal_deg,pulse_deg,servo,raw_ticks,encoder_deg,volts,preparing,ready");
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
  finally {if(motors!=null)off();if(servo!=null && start!=0)servo.setPosition(.39335);if(out!=null)out.close();requestOpModeStop();}
 }
}
