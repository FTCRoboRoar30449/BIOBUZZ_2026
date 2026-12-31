package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class DriveOpMode extends OpMode {
    protected Follower follower;
    private Mecanum drive;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private final ActiveHold hold = new ActiveHold();
    private long lastUpdate;
    private boolean poseInitialized;
    private Pose latestPose;

    protected abstract Pose initialPose();
    protected abstract DrivePowers request(Pose pose);

    protected double powerLimit() {
        return 1.0;
    }

    // Pose controllers already close their own position loop and must receive their full command.
    protected boolean directPoseDrive() { return false; }

    protected boolean brakeHeld() {
        return false;
    }

    // Stationary calibration still needs Pinpoint, but must never start Pedro hold.
    protected boolean useDrive() { return true; }

    protected Follower createFollower() { return Constants.create(hardwareMap); }

    @Override
    public void init() {
        follower = createFollower();
        follower.holdEnd.set(true);
        drive = (Mecanum) follower.drivetrain;
        drive.stop();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.PINPOINT.name.get());
        localizer = (PinpointLocalizer) follower.localizer;
        poseInitialized = false;
        lastUpdate = 0;
        hold.reset();
    }

    @Override
    public void init_loop() {
        updatePose();
        telemetry.addLine(startInstructions());
    }

    protected String startInstructions() {
        return "Face the shooter end toward field +Y. Keep still during calibration.";
    }

    // INIT only. Wait for READY and a fresh sample when a stationary start changes.
    protected final void resetInitialPose() { poseInitialized = false; latestPose = null; }

    protected final Pose currentPose() { return latestPose; }

    private MotionState updatePose() {
        if (follower.holding() || follower.following()) follower.update();
        else localizer.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint", status);
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            latestPose = null;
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
            latestPose = null;
            return null;
        }
        latestPose = pose;
        return state;
    }

    @Override
    public final void loop() {
        MotionState state = updatePose();
        long now = System.nanoTime();
        double dt = lastUpdate == 0 ? 0 : (now - lastUpdate) * 1e-9;
        lastUpdate = now;
        if (state == null || brakeHeld() || dt > 0.25) {
            mechanismDisableReason=state==null?"POSE_INVALID":brakeHeld()?"BRAKE":"LOOP_DELAY";
            stopDrive();
            telemetry.addLine(state == null ? "Waiting for Pinpoint" :
                    brakeHeld() ? "Brake held" : "Drive paused after loop delay");
            return;
        }

        DrivePowers input = request(state.pose());
        if (!useDrive()) {
            drive.stop();
            updateMechanisms(true);
            return;
        }
        double limit = powerLimit();
        if (follower.following()) {
            updateMechanisms(true);
            return;
        }
        if (input.forward() == 0 && input.strafe() == 0 && input.turn() == 0) {
            if (!follower.holding()) {
                hold.reset();
                drive.stop();
                follower.hold(state.pose());
            }
            telemetry.addLine("Pedro position hold");
            updateMechanisms(true);
            return;
        }
        if (directPoseDrive()) {
            if (follower.holding()) follower.stop();
            hold.reset();
            drive.drive(input, true);
            updateMechanisms(true);
            telemetry.addData("CSV wheel power", "%.2f / %.2f / %.2f / %.2f",
                    drive.wheelPowers[0], drive.wheelPowers[1],
                    drive.wheelPowers[2], drive.wheelPowers[3]);
            return;
        }
        // Manual motion keeps V2's existing push compensation.
        if (follower.holding()) follower.stop();
        DrivePowers command = hold.update(drive, state, input, limit, dt);
        if (!Double.isFinite(command.forward()) || !Double.isFinite(command.strafe())
                || !Double.isFinite(command.turn())) {
            mechanismDisableReason="INVALID_DRIVE_COMMAND";
            stopDrive();
            telemetry.addLine("Invalid drive command");
            return;
        }
        drive.drive(command, true);
        // A pickup can reset hold during updateMechanisms.
        Pose target = hold.target();
        updateMechanisms(true);
        telemetry.addData("Hold target", "%.1f, %.1f in | %.1f deg",
                target.x(), target.y(), Math.toDegrees(target.heading()));
        telemetry.addData("Power limit", "%.0f%%", 100 * limit);
        telemetry.addData("FL / FR / BL / BR", "%.2f  %.2f  %.2f  %.2f",
                drive.wheelPowers[0], drive.wheelPowers[1], drive.wheelPowers[2], drive.wheelPowers[3]);
    }

    private String mechanismDisableReason="STOP";
    protected String mechanismDisableReason() {return mechanismDisableReason;}

    protected void updateMechanisms(boolean enabled) {}

    // Intake sensors are sampled after the drive command. Brake in that same loop.
    protected void stopSeekMotion() {
        drive.stop();
        hold.reset();
    }

    private void stopDrive() {
        follower.stop();
        drive.stop();
        updateMechanisms(false);
        hold.reset();
    }

    @Override
    public void stop() {
        mechanismDisableReason="STOP";
        if (drive != null) {
            stopDrive();
        }
    }
}
