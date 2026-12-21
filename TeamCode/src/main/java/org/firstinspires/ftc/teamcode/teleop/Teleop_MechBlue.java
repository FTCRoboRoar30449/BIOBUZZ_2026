package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleopMech BLUE", group = "V2")
public class Teleop_MechBlue extends TeleopBase {
    @Override
    protected boolean blueAlliance() {
        return true;
    }
}
