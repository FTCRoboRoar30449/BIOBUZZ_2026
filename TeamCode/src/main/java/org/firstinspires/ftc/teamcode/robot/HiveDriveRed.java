package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Hive Drive RED", group="Match")
public final class HiveDriveRed extends HiveDrive {
    @Override ShooterAdapter.Alliance alliance() { return ShooterAdapter.Alliance.RED; }
}
