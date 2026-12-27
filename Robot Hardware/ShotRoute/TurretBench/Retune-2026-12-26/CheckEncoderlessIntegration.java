package org.firstinspires.ftc.teamcode.robot;
public class CheckEncoderlessIntegration { public static void main(String[] args) {
        // A null encoder makes any accidental read fail immediately.
        RobotHardware h=new RobotHardware();
        TurretController t=new TurretController(h.turretRot,null,h.magneticLimitSwitch);
        t.useEncoderlessCompetition();t.zeroForRedMap();long now=System.currentTimeMillis()+5000;
        t.update(now);t.update(now+1200);assert t.isHomed();
        t.setTunedHive(true,true);t.setPreparedPracticeDeg(20,true,now+1300);
        t.update(now+2100);assert t.isSettled(now+2100);
        assert Double.isNaN(t.getMeasuredDeg()) && Double.isNaN(t.getSlipDeg());
        assert t.angleForPlanCheck()==20;
        assert !t.correctAdaptiveNectarDrift(now+2500,true);
        assert !t.correctAdaptivePollenDrift(now+2500,true);
        boolean rejected=false;try{t.requireCalibrationFeedback();}catch(IllegalStateException expected){rejected=true;}
        assert rejected;
        t.setTurretDeg(-45);t.update(now+4000);t.update(now+5000);
        assert t.isSettled(now+5000) && Math.abs((h.pos-TurretController.SERVO_AT_ZERO)*840)<=105;

System.out.println("Null-encoder integration: no feedback reads, timed readiness and calibration separation PASS");
}}
