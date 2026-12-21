package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.DriveController;
import org.firstinspires.ftc.teamcode.robot.DriveOpMode;

public abstract class TeleopBase extends DriveOpMode {
    private DriveController controller;
    private boolean resetHeld;

    protected abstract boolean blueAlliance();

    @Override
    protected Pose initialPose() {
        // V1 standalone TeleopMech starts. Both alliances face field +Y.
        return new Pose(blueAlliance() ? 88 : 56, 12, Math.PI / 2);
    }

    @Override
    public void init_loop() {
        super.init_loop();
        telemetry.addData("Alliance", blueAlliance() ? "Blue" : "Red");
    }

    @Override
    public void init() {
        super.init();
        controller = new DriveController(blueAlliance() ? Math.PI : 0.0);
        resetHeld = false;
    }

    @Override
    protected boolean brakeHeld() {
        return gamepad1.b;
    }

    @Override
    protected double powerLimit() {
        return DriveController.powerLimit(gamepad1.left_trigger);
    }

    @Override
    protected DrivePowers request(Pose pose) {
        telemetry.addData("Alliance", blueAlliance() ? "Blue" : "Red");
        if (gamepad1.y && !resetHeld) {
            controller.resetForward(pose.heading());
        }
        resetHeld = gamepad1.y;
        return controller.command(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, gamepad1.left_trigger, pose.heading());
    }
}
