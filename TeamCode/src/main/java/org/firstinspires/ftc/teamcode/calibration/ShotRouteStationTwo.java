package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Red Pollen calibration, manually placed half a mat to the right of station 1. */
@TeleOp(name = "Shot Route 2 (60,24)", group = "calibration")
public final class ShotRouteStationTwo extends ShotRouteOpMode {
    @Override ShotRoute createRoute() {
        // A separate entry prevents a moving Dashboard layout from enabling drive.
        return new ShotRoute(false, 2);
    }
}
