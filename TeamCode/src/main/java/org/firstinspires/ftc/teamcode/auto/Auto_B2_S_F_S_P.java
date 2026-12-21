package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Blue;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

@Autonomous(name = "Auto BLUE far flower", group = "Blue")
public class Auto_B2_S_F_S_P extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected Pose startPose() { return Blue.START_FAR; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Blue.START_FAR, Blue.SHOOT_MID),
            turnTowards(Blue.FLOWER_FAR),
            travelTo(Blue.FLOWER_FAR, MechState.INTAKE_FLOWER, null),
            turnTowards(Blue.SHOOT_MID),
            shootTo(Blue.SHOOT_MID),
            travelTo(Blue.PRE_SCO_MID, null, null),
            turnTowards(Blue.PARK_FAR),
            driveTo(Blue.PARK_FAR, null, MechState.IDLE),
        };
    }
}
