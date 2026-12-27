package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Candidate for physical validation; normal RED/practice keep feedback. */
@TeleOp(name="TeleopMech RED Encoderless TEST",group="V2 Test")
public class Teleop_MechRed_Encoderless extends Teleop_MechRed {
    @Override protected boolean encoderlessTurret() {return true;}
}
