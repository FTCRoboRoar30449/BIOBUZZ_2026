package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.CloseParkAuto;
import org.firstinspires.ftc.teamcode.robot.ShooterAdapter;

@Autonomous(name = "BLUE 2 Audience close park", group = "Close Park")
public final class Auto_B1_S_G_P extends CloseParkAuto {
    @Override protected ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
    @Override protected boolean routeOne() { return false; }
}
