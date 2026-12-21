package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Blue;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto BLUE garden park", group = "Blue")
public class Auto_B1_S_G_P extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected Pose startPose() { return Blue.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Blue.START, Blue.SHOOT_CLOSE_AUD),
            turnLeg(Blue.SHOOT_CLOSE_AUD, Blue.GARDEN_TURN),
            travelTo(Blue.GARDEN_TURN, MechState.INTAKE_FIELD, null),
            travelTo(Blue.GARDEN_VIA, null, null),
            travelTo(Blue.GARDEN, null, null),
            curveTangentTo(Blue.C_GARDEN_PARK, Blue.PARK, null, MechState.IDLE),
        };
    }
}
