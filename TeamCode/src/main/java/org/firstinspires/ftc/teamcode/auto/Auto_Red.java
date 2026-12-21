package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Red;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto RED garden sweep park", group = "Red")
public class Auto_Red extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
    @Override protected Pose startPose() { return Red.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Red.START, Red.SHOOT_CLOSE_AUD),
            travelTo(Red.GARDEN_TURN, MechState.INTAKE_FIELD, null),
            travelTo(Red.GARDEN_VIA, null, null),
            travelTo(Red.GARDEN_SWEEP, null, null),
            sweep(),
            driveTo(Red.PARK, null, MechState.IDLE),
        };
    }
}
