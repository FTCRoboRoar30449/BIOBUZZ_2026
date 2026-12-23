package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.DriveOpMode;
import org.firstinspires.ftc.teamcode.robot.VisionController;

/** Stationary autonomous test. The origin is arbitrary because the target is captured at START. */
@Autonomous(name = "Hold Position", group = "V2")
public final class HoldPosition extends DriveOpMode {
    private VisionController vision;

    @Override public void init() {
        super.init();
        vision = VisionController.dashboardOnly(hardwareMap);
    }

    @Override public void init_loop() {
        super.init_loop();
        vision.serviceDashboardStream();
        telemetry.addData("Dashboard camera", vision.dashboardStatus());
    }

    @Override protected void updateMechanisms(boolean enabled) {
        if (vision != null) vision.serviceDashboardStream();
    }

    @Override public void stop() {
        super.stop();
        if (vision != null) vision.stop();
    }

    @Override
    protected Pose initialPose() {
        return new Pose(0, 0, Math.PI / 2);
    }

    @Override
    protected DrivePowers request(Pose pose) {
        return DrivePowers.zero();
    }
}
