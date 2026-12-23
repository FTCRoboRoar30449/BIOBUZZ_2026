package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.field.RedStations;

/** Fixed Red shooting with a driver-selected starting pose. No drive or hold. */
@TeleOp(name = "Shot Route Main", group = "calibration")
public final class ShotRouteMain extends ShotRouteOpMode {
    private final RedStations.Selector selector = new RedStations.Selector(5);

    @Override ShotRoute createRoute() { return new ShotRoute(false, selector.number()); }
    @Override boolean mainPresets() { return true; }
    @Override protected boolean useDrive() { return false; }

    @Override public void init_loop() {
        if (selector.update(gamepad1.dpad_left, gamepad1.dpad_right))
            selectFixedRedStation(selector.number());
        telemetry.addData("Red station", "%d/%d | D-pad left/right | START locks | Drive OFF",
                selector.number(), selector.size());
        telemetry.addLine("Calibration stops 5 > 7 > 9 > 11 > 14 | verify aim before loading");
        super.init_loop();
    }
}
