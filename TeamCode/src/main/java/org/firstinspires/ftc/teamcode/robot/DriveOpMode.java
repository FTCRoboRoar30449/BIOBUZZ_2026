package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class DriveOpMode extends OpMode {
    private Mecanum drive;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private final ActiveHold hold = new ActiveHold();
    private long lastUpdate;
    private boolean poseInitialized;

    protected abstract Pose initialPose();
    protected abstract DrivePowers request(Pose pose);

    /** Give TeleOp one mechanism update per cycle, including brakes, faults and Stop. */
    protected void updateMechanisms(boolean driveEnabled) {}

    protected double powerLimit() {
        return 1.0;
    }

    protected boolean brakeHeld() {
        return false;
    }

    @Override
    public void init() {
        drive = new Mecanum(hardwareMap, Constants.DRIVE);
        drive.stop();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.PINPOINT.name.get());
        localizer = new PinpointLocalizer(hardwareMap, Constants.PINPOINT);
        poseInitialized = false;
        lastUpdate = 0;
        hold.reset();
    }

    @Override
    public void init_loop() {
        updatePose();
        telemetry.addLine("Face the shooter end toward field +Y. Keep still during calibration.");
    }

    private MotionState updatePose() {
        localizer.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint", status);
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            return null;
        }
        if (!poseInitialized) {
            localizer.setPose(initialPose());
            poseInitialized = true;
            return null; // Wait for a fresh Pinpoint sample in the new coordinate frame.
        }
        MotionState state = localizer.state();
        Pose pose = state.pose();
        Velocity velocity = state.velocity();
        telemetry.addData("Pose", "%.1f, %.1f in | %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())
                || !Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy)
                || !Double.isFinite(velocity.omega)) {
            return null;
        }
        return state;
    }

    @Override
    public final void loop() {
        MotionState state = updatePose();
        long now = System.nanoTime();
        double dt = lastUpdate == 0 ? 0 : (now - lastUpdate) * 1e-9;
        lastUpdate = now;
        if (state == null || brakeHeld() || dt > 0.25) {
            stopDrive();
            telemetry.addLine(state == null ? "Waiting for Pinpoint" :
                    brakeHeld() ? "Brake held" : "Drive paused after loop delay");
            return;
        }

        double limit = powerLimit();
        DrivePowers command = hold.update(drive, state, request(state.pose()), limit, dt);
        if (!Double.isFinite(command.forward()) || !Double.isFinite(command.strafe())
                || !Double.isFinite(command.turn())) {
            stopDrive();
            telemetry.addLine("Invalid drive command");
            return;
        }
        drive.drive(command, true);
        updateMechanisms(true);
        Pose target = hold.target();
        telemetry.addData("Hold target", "%.1f, %.1f in | %.1f deg",
                target.x(), target.y(), Math.toDegrees(target.heading()));
        telemetry.addData("Power limit", "%.0f%%", 100 * limit);
        telemetry.addData("FL / FR / BL / BR", "%.2f  %.2f  %.2f  %.2f",
                drive.wheelPowers[0], drive.wheelPowers[1], drive.wheelPowers[2], drive.wheelPowers[3]);
    }

    private void stopDrive() {
        drive.stop();
        hold.reset();
        updateMechanisms(false);
    }

    @Override
    public void stop() {
        if (drive != null) {
            stopDrive();
        }
    }
}
