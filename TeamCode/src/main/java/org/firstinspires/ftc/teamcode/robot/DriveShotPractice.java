package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Controller 1 drives and indexes. Controller 2 operates the shot trial. */
@TeleOp(name="Drive Shot Practice", group="calibration")
public final class DriveShotPractice extends HiveBoxTuner {
    @Override protected boolean driving() { return true; }
}

