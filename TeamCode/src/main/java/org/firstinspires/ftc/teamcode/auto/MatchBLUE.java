package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Autonomous(name = "Match BLUE Leave", group = "Match")
public final class MatchBLUE extends MatchAuto {
    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
}
