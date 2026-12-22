package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.drive.DriveOpMode;

/** Stationary autonomous test. The origin is arbitrary because the target is captured at START. */
@Autonomous(name = "Hold Position", group = "V2")
public final class HoldPosition extends DriveOpMode {
    @Override
    protected Pose initialPose() {
        return new Pose(0, 0, Math.PI / 2);
    }

    @Override
    protected DrivePowers request(Pose pose) {
        return DrivePowers.zero();
    }
}
