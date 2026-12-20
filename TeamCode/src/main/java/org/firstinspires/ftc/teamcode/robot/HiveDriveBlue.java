package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Hive Drive BLUE", group="Match")
public final class HiveDriveBlue extends HiveDrive {
    @Override ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.BLUE; }
}
