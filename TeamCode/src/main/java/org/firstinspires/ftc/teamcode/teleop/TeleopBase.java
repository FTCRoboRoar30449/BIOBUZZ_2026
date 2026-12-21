package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.DriveController;
import org.firstinspires.ftc.teamcode.robot.DriveOpMode;
import org.firstinspires.ftc.teamcode.robot.intake.IntakeHardware;

public abstract class TeleopBase extends DriveOpMode {
    private DriveController controller;
    private IntakeHardware intake;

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
        telemetry.addLine("Start with intake deployed and holders empty. Hold RB to collect.");
    }

    @Override
    public void init() {
        super.init();
        controller = new DriveController(blueAlliance() ? Math.PI : 0.0);
        intake = new IntakeHardware(hardwareMap, blueAlliance());
    }

    @Override
    protected void updateMechanisms(boolean driveEnabled) {
        if (intake == null) return;
        if (driveEnabled) intake.update(gamepad1.right_bumper, telemetry);
        else intake.stop();
    }

    @Override
    protected boolean brakeHeld() {
        return gamepad1.b;
    }

    @Override
    protected DrivePowers request(Pose pose) {
        telemetry.addData("Alliance", blueAlliance() ? "Blue" : "Red");
        return controller.command(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, pose.heading());
    }
}
