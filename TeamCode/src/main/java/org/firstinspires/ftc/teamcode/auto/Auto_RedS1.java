package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Red;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto RED S1 garden run", group = "Red")
public class Auto_RedS1 extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
    @Override protected Pose startPose() { return Red.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Red.START, Red.SHOOT_NEAR),
            turnLeg(Red.SHOOT_NEAR, Red.GARDEN_VIA),
            travelTo(Red.GARDEN_VIA, MechState.INTAKE_FIELD, null),
            travelTo(Red.GARDEN_APPROACH, null, null),
            travelTo(Red.GARDEN, null, null),
            driveTo(Red.GARDEN_APPROACH, null, null),
            // Back up the west side: the direct garden-to-SHOOT_MID line
            // clips the hive corner near y = 91.
            turnTowards(Red.PRE_SCO_MID),
            travelTo(Red.PRE_SCO_MID, null, null),
            shootTo(Red.SHOOT_MID),
            turnTowards(Red.PARK),
            driveTo(Red.PARK, null, MechState.IDLE),
        };
    }
}
