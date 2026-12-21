package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Blue;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto BLUE S3 full cycle", group = "Blue")
public class Auto_BlueS3 extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected Pose startPose() { return Blue.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Blue.START, Blue.SHOOT_NEAR),
            turnLeg(Blue.SHOOT_NEAR, Blue.GARDEN_VIA),
            travelTo(Blue.GARDEN_VIA, MechState.INTAKE_FIELD, null),
            travelTo(Blue.GARDEN, null, null),
            sweep(),
            driveTo(Blue.GARDEN_VIA, null, null),
            turnTowards(Blue.SHOOT_NEAR),
            shootTo(Blue.SHOOT_NEAR),
            travelTo(Blue.FLOWER_NEAR_TURN, MechState.INTAKE_FLOWER, null),
            travelTo(Blue.FLOWER_NEAR, null, null),
            travelTo(Blue.FLOWER_NEAR_TURN, null, null),
            shootLeg(Blue.FLOWER_NEAR_TURN, Blue.SHOOT_NEAR),
            turnLeg(Blue.SHOOT_NEAR, Blue.PARK),
            curveTo(Blue.C_SHOOT_PARK, Blue.PARK, null, MechState.IDLE),
        };
    }
}
