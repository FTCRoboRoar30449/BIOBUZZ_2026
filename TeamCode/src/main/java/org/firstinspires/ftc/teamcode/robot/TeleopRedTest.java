package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Red-only drive and single-shot calibration with the shared match mechanisms. */
@TeleOp(name="teleopredtest", group="Test")
public final class TeleopRedTest extends HiveBoxTuner {
    @Override protected boolean driving() { return true; }
    @Override protected boolean redOnly() { return true; }
}
