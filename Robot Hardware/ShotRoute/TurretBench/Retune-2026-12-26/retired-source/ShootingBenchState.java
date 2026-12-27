package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Temporary bench configuration matching the production spin-up mechanism state. */
final class ShootingBenchState {
    static void apply(HardwareMap map) {
        set(map,"hoodPollen",HoodMap.pollenPos(70),true);
        set(map,"hoodNectar",HoodMap.nectarPos(72),true);
        set(map,"gatePollen",MechController.pollenGatePosition,true);
        set(map,"conveyorPollen",MechController.BED_POLLEN_ENGAGED,false);
        set(map,"conveyorNectar",MechController.BED_NECTAR_ENGAGED,false);
    }
    static void pollenOnly(HardwareMap map,boolean feeding) {
        set(map,"hoodPollen",HoodMap.pollenPos(70),true);
        set(map,"hoodNectar",HoodMap.NECTAR_INIT_POS,true);
        set(map,"gatePollen",MechController.pollenGatePosition,true);
        set(map,"conveyorPollen",MechController.BED_POLLEN_ENGAGED,false);
        set(map,"conveyorNectar",feeding?MechController.BED_NECTAR_DISENGAGED:MechController.BED_NECTAR_ENGAGED,false);
    }
    private static void set(HardwareMap map,String name,double position,boolean wide) {
        Servo servo=map.get(Servo.class,name);
        servo.setDirection(Servo.Direction.FORWARD);
        if(wide)RobotHardware.widen(servo);
        servo.setPosition(position);
        if(servo instanceof ServoImplEx)((ServoImplEx)servo).setPwmEnable();
    }
    static String snapshot(HardwareMap map) {
        StringBuilder result=new StringBuilder();
        for(String name:new String[]{"hoodPollen","hoodNectar","gatePollen","conveyorPollen","conveyorNectar"}) {
            Servo servo=map.get(Servo.class,name);
            result.append(name).append(" requested=").append(servo.getPosition())
                    .append(" direction=").append(servo.getDirection());
            if(servo instanceof ServoImplEx) {
                ServoImplEx ex=(ServoImplEx)servo;
                result.append(" pwm=").append(ex.isPwmEnabled()).append(" range=")
                        .append(ex.getPwmRange().usPulseLower).append("..").append(ex.getPwmRange().usPulseUpper);
            }
            result.append(" controller=").append(servo.getController().getPwmStatus()).append('\n');
        }
        return result.toString();
    }
}
