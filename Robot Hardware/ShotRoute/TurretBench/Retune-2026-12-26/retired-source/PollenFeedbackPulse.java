package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.*;

/** Temporary, bounded, open-loop feedback check. No intake, belt, Nectar or drive power. */
@TeleOp(name="Pollen Feedback Pulse",group="calibration")
public final class PollenFeedbackPulse extends LinearOpMode {
    private List<DcMotor> motors;
    private List<VoltageSensor> supply;
    private DcMotorEx pollen;
    private DcMotor turretEncoder;
    private Servo turret;
    private PrintWriter csv;
    private int zero;
    private long started,highSince=-1,lowSince=-1;
    private int pulseMs=1000;
    private String kind="pair",state="PAIR";
    private File metadata;
    private void off(){if(motors!=null)for(DcMotor m:motors)m.setPower(0);}
    private long elapsed(){return (System.nanoTime()-started)/1000000;}
    private boolean sample(int phase,double pulse,double power,long until) throws IOException {
        while(opModeIsActive() && elapsed()<until) {
            if(gamepad1.b||gamepad2.b){off();requestOpModeStop();return false;}
            for(DcMotor m:motors)if(m!=pollen)m.setPower(0);
            pollen.setPower(power);
            long time=elapsed();double min=Double.POSITIVE_INFINITY,v0=Double.NaN,v1=Double.NaN;
            for(int i=0;i<supply.size();i++) {
                double v=supply.get(i).getVoltage();if(i==0)v0=v;if(i==1)v1=v;
                if(Double.isFinite(v)&&v>0)min=Math.min(min,v);
            }
            double amps=pollen.getCurrent(CurrentUnit.AMPS),rpm=RobotHardware.ticksPerSecToRpm(pollen.getVelocity());
            int raw=turretEncoder.getCurrentPosition();double angle=-(raw-zero)*360.0/8192;
            csv.printf(Locale.US,"%d,%d,%.2f,%.2f,%d,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%.6f,%s%n",
                    phase,time,pulse,power,pollen.getCurrentPosition(),rpm,amps,v0,v1,min,raw,angle,state);
            csv.flush();if(csv.checkError())throw new IOException("feedback log failed");
            if(phase>0 && Math.abs(angle)>105)throw new IllegalStateException("turret encoder limit");
            if(amps>3.5){if(highSince<0)highSince=time;if(time-highSince>=150)throw new IllegalStateException("pulse current");}else highSince=-1;
            if(!Double.isFinite(min)||min<10.5){if(lowSince<0)lowSince=time;if(time-lowSince>=200)throw new IllegalStateException("pulse supply");}else lowSince=-1;
            telemetry.addData("POLLEN ONLY",power>0?"20% PULSE - watch wheel":"motors OFF");
            telemetry.addData("Phase / turret pulse",phase+" / "+pulse);
            telemetry.addData("Setup",state);
            telemetry.addData("P RPM / ticks","%.1f / %d",rpm,pollen.getCurrentPosition());
            telemetry.addData("P amps / supply min","%.2f / %.2f",amps,min);telemetry.update();
            sleep(20);
        }
        return opModeIsActive();
    }
    private void stateCheck() throws IOException {
        turret.setPosition(.39335);
        if(!sample(0,0,0,elapsed()+3000))return;
        zero=turretEncoder.getCurrentPosition();
        turret.setPosition(.39335-90/840.0);
        if(!sample(0,-90,0,elapsed()+3000))return;
        for(int phase=1;phase<=4;phase++) {
            pollen.setPower(0);
            if(!sample(0,-90,0,elapsed()+3000))return;
            if(Math.abs(pollen.getVelocity())>100)throw new IllegalStateException("wheel still coasting; no servo change");
            if(phase==1||phase==4){state=phase==1?"BOTH_SPINUP":"BOTH_RETURN";ShootingBenchState.apply(hardwareMap);}
            else {state=phase==2?"P_ONLY_SPINUP":"P_ONLY_FEED";ShootingBenchState.pollenOnly(hardwareMap,phase==3);}
            try(PrintWriter meta=new PrintWriter(new FileWriter(metadata,true))){meta.println("phase"+phase+"="+state+"\n"+ShootingBenchState.snapshot(hardwareMap));}
            if(!sample(phase,-90,0,elapsed()+3000))return;
            for(int repeat=0;repeat<2;repeat++) {
                if(!sample(phase,-90,.20,elapsed()+pulseMs))return;
                pollen.setPower(0);
                if(!sample(phase,-90,0,elapsed()+2000))return;
            }
        }
        try(PrintWriter meta=new PrintWriter(new FileWriter(metadata,true))){meta.println("completedStates=4");}
    }
    private void sweepCheck() throws IOException {
        turret.setPosition(.39335);
        if(!sample(0,0,0,elapsed()+3000))return;
        zero=turretEncoder.getCurrentPosition();
        double[] goals={0,-45,0,45,0,-90,0,90,0};
        for(int i=0;i<goals.length;i++) {
            int phase=i+1;
            state="CABLE_SWEEP_"+phase;
            pollen.setPower(0);
            if(!sample(phase,goals[i],0,elapsed()+3000))return;
            double velocity=pollen.getVelocity();
            if(!Double.isFinite(velocity)||Math.abs(velocity)>100)
                throw new IllegalStateException("wheel not confirmed stopped; no turret move");
            turret.setPosition(.39335+goals[i]/840.0);
            if(!sample(phase,goals[i],0,elapsed()+2000))return;
            if(!sample(phase,goals[i],.20,elapsed()+pulseMs))return;
            pollen.setPower(0);
            if(!sample(phase,goals[i],0,elapsed()+2000))return;
        }
        try(PrintWriter meta=new PrintWriter(new FileWriter(metadata,true))){meta.println("completedSweep="+goals.length);}
    }
    @Override public void runOpMode() {
        DcMotor.RunMode original=null;
        try {
            motors=hardwareMap.getAll(DcMotor.class);off();
            File durationFile=new File(hardwareMap.appContext.getFilesDir(),"pollen-feedback-ms.txt");
            if(durationFile.isFile())try(BufferedReader reader=new BufferedReader(new FileReader(durationFile))){pulseMs=Integer.parseInt(reader.readLine().trim());}
            if(pulseMs<1000||pulseMs>3000)throw new IllegalArgumentException("pulse duration limit");
            File kindFile=new File(hardwareMap.appContext.getFilesDir(),"pollen-feedback-kind.txt");
            if(kindFile.isFile())try(BufferedReader reader=new BufferedReader(new FileReader(kindFile))){kind=reader.readLine().trim();}
            if(!kind.equals("pair")&&!kind.equals("states")&&!kind.equals("sweep"))throw new IllegalArgumentException("diagnostic kind");
            if(kind.equals("states")&&pulseMs!=1000)throw new IllegalArgumentException("state pulse limit");
            if(kind.equals("sweep")&&pulseMs!=2000)throw new IllegalArgumentException("sweep pulse limit");
            for(LynxModule hub:hardwareMap.getAll(LynxModule.class))hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            pollen=hardwareMap.get(DcMotorEx.class,"pollenShootingMot");original=pollen.getMode();
            pollen.setDirection(DcMotor.Direction.FORWARD);pollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            pollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretEncoder=hardwareMap.get(DcMotor.class,"intakeMot");turretEncoder.setDirection(DcMotor.Direction.FORWARD);
            turret=hardwareMap.get(Servo.class,"turretRot");RobotHardware.widen(turret);
            supply=new ArrayList<>();for(VoltageSensor sensor:hardwareMap.voltageSensor)supply.add(sensor);
            File dir=new File(AppUtil.FIRST_FOLDER,"PollenFeedback");dir.mkdirs();
            File log=new File(dir,"run-"+System.currentTimeMillis()+".csv");
            metadata=new File(log.getPath()+".meta.txt");
            try(PrintWriter meta=new PrintWriter(new FileWriter(metadata))) {
                meta.println("BEFORE\n"+ShootingBenchState.snapshot(hardwareMap));
                meta.println("mode="+pollen.getMode()+" powerLimit=.20 duration="+pulseMs+"ms kind="+kind);
                meta.println("kind="+kind);
                meta.println("motorType="+pollen.getMotorType().getName()+" ticksPerRev="+pollen.getMotorType().getTicksPerRev()+" maxRPM="+pollen.getMotorType().getMaxRPM());
                for(int i=0;i<supply.size();i++)meta.println("voltage"+i+"="+hardwareMap.getNamesOf(supply.get(i))+" "+supply.get(i).getConnectionInfo());
                ShootingBenchState.apply(hardwareMap);
                meta.println("CONTROLLED\n"+ShootingBenchState.snapshot(hardwareMap));
            }
            csv=new PrintWriter(new FileWriter(log));
            csv.println("phase,ms,turret_pulse_deg,p_power,p_ticks,p_rpm,p_amps,v0,v1,v_min,turret_ticks,turret_deg,state");
            telemetry.addData("Feedback diagnostic","P only 20%, bounded pulse forward then negative; B/STOP cancels");telemetry.update();
            waitForStart();if(isStopRequested())return;
            started=System.nanoTime();zero=turretEncoder.getCurrentPosition();
            if(kind.equals("states")){stateCheck();return;}
            if(kind.equals("sweep")){sweepCheck();return;}
            turret.setPosition(.39335);
            if(!sample(0,0,0,3000))return;
            zero=turretEncoder.getCurrentPosition();
            if(!sample(1,0,.20,3000+pulseMs))return;
            if(!sample(1,0,0,8000+pulseMs))return;
            turret.setPosition(.39335-90/840.0);
            if(!sample(2,-90,0,11000+pulseMs))return;
            if(!sample(2,-90,.20,11000+2*pulseMs))return;
            sample(2,-90,0,16000+2*pulseMs);
        } catch(Exception e){android.util.Log.e("PollenFeedback","diagnostic stopped",e);}
        finally {
            off();
            if(pollen!=null && original!=null && original!=DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
                pollen.setMode(original);pollen.setPower(0);
            }
            if(csv!=null)csv.close();requestOpModeStop();
        }
    }
}
