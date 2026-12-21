package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleopMech RED", group = "V2")
public class Teleop_MechRed extends TeleopBase {
    @Override
    protected boolean blueAlliance() {
        return false;
    }
}
