package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.CloseParkAuto;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Autonomous(name = "RED 1 Audience close park", group = "Close Park")
public final class RED_A_Shoot_PreL_Park_field extends CloseParkAuto {
    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
    @Override protected boolean routeOne() { return true; }
}
