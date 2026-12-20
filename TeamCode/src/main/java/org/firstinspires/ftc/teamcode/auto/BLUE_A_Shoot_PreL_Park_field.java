package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.CloseParkAuto;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Autonomous(name = "BLUE 1 Scoring close park", group = "Close Park")
public final class BLUE_A_Shoot_PreL_Park_field extends CloseParkAuto {
    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected boolean routeOne() { return true; }
}
