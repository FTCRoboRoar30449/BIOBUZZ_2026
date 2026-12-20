package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Autonomous(name = "Match RED Leave", group = "Match")
public final class MatchRED extends MatchAuto {
    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
}
