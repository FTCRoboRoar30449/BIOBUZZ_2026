package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.calibration.field.Red;
import org.firstinspires.ftc.teamcode.calibration.robot.MechState;
import org.firstinspires.ftc.teamcode.calibration.robot.ShooterAdapter;

// RED's garden is the bottom-left corner, diagonally opposite START_FAR, so
// the far cycle collects with the camera sweep and the scoring flower
// instead of driving the length of the field for it.
@Autonomous(name = "Auto RED S2 far cycle", group = "Red")
public class Auto_RedS2 extends Auto_Base {

    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
    @Override protected Pose startPose() { return Red.START_FAR; }

    @Override
    protected Step[] buildSteps() {
        return new Step[] {
            shootLeg(Red.START_FAR, Red.SHOOT_MID),
            sweep(),
            turnTowards(Red.SHOOT_MID),
            shootTo(Red.SHOOT_MID),
            turnTowards(Red.FLOWER_FAR),
            travelTo(Red.FLOWER_FAR, MechState.INTAKE_FLOWER, null),
            turnTowards(Red.SHOOT_MID),
            shootTo(Red.SHOOT_MID),
            travelTo(Red.PRE_SCO_MID, null, null),
            turnTowards(Red.PARK),
            driveTo(Red.PARK, null, MechState.IDLE),
        };
    }
}
