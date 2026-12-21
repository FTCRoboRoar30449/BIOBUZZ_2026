package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Blue;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto BLUE S1 garden run", group = "Blue")
public class Auto_BlueS1 extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected Pose startPose() { return Blue.START; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Blue.START, Blue.SHOOT_NEAR),
            turnLeg(Blue.SHOOT_NEAR, Blue.GARDEN_VIA),
            travelTo(Blue.GARDEN_VIA, MechState.INTAKE_FIELD, null),
            travelTo(Blue.GARDEN_APPROACH, null, null),
            travelTo(Blue.GARDEN, null, null),
            driveTo(Blue.GARDEN_APPROACH, null, null),
            // Back up the east side: the direct garden-to-SHOOT_MID line
            // clips the hive corner.
            turnTowards(Blue.PRE_SCO_MID),
            travelTo(Blue.PRE_SCO_MID, null, null),
            shootTo(Blue.SHOOT_MID),
            // Back out east first: BLUE parks lower-right, and the direct
            // line from the scoring shot cuts the hive corner.
            travelTo(Blue.PRE_SCO_MID, null, null),
            driveTo(Blue.PARK, null, MechState.IDLE),
        };
    }
}
