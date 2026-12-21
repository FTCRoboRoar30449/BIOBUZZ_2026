package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Blue;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

// BLUE's garden is the top-right corner, right beside START_FAR, so unlike
// RED's far cycle this one can collect from it.
@Autonomous(name = "Auto BLUE S2 far cycle", group = "Blue")
public class Auto_BlueS2 extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected Pose startPose() { return Blue.START_FAR; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Blue.START_FAR, Blue.SHOOT_MID),
            turnLeg(Blue.SHOOT_MID, Blue.GARDEN_MID),
            travelTo(Blue.GARDEN_MID, MechState.INTAKE_FIELD, null),
            travelTo(Blue.GARDEN, null, null),
            sweep(),
            driveTo(Blue.GARDEN_MID, null, null),
            turnTowards(Blue.SHOOT_MID),
            shootTo(Blue.SHOOT_MID),
            turnTowards(Blue.FLOWER_FAR),
            travelTo(Blue.FLOWER_FAR, MechState.INTAKE_FLOWER, null),
            turnTowards(Blue.SHOOT_MID),
            shootTo(Blue.SHOOT_MID),
            travelTo(Blue.PRE_SCO_MID, null, null),
            driveTo(Blue.PARK, null, MechState.IDLE),
        };
    }
}
