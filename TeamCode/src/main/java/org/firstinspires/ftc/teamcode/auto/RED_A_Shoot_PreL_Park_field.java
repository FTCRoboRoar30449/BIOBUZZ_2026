package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Red;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "RED A preload shoot park", group = "Red")
public class RED_A_Shoot_PreL_Park_field extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
    @Override protected Pose startPose() { return Red.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Red.START, Red.SHOOT_CLOSE_AUD),
            travelTo(Red.PRE_AUD_PARK, null, null),
            driveTo(Red.PARK, null, MechState.IDLE),
        };
    }
}
