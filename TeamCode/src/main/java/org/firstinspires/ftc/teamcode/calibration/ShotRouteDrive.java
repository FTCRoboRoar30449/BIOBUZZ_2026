package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.Locale;

/** Opt-in, driver-stepped Red route. No motion on INIT, START or grading. */
@TeleOp(name = "Shot Route Drive", group = "calibration")
public final class ShotRouteDrive extends ShotRouteOpMode {
    private Double priorPathSpeed;
    private double appliedLimit;
    private final DcMotorEx[] wheels = new DcMotorEx[4];
    private final int[] initialTicks = new int[4];
    private double restVolts, minVolts;

    @Override ShotRoute createRoute() { return ShotRoute.redDrive(); }

    @Override protected Follower createFollower() {
        // Cap only this calibration mode, before Pedro writes to the four motors.
        Mecanum drive = new Mecanum(hardwareMap, Constants.DRIVE) {
            @Override public void applyDrive(DrivePowers powers) {
                super.applyDrive(ShotRoute.limitDrivePower(powers));
            }
        };
        return new Follower(new PinpointLocalizer(hardwareMap, Constants.PINPOINT), drive,
                new Foresight(Constants.foresightConfig));
    }

    @Override public void init() {
        super.init();
        String[] names = { Constants.DRIVE.frontLeftName.get(), Constants.DRIVE.frontRightName.get(),
                Constants.DRIVE.backLeftName.get(), Constants.DRIVE.backRightName.get() };
        for (int i = 0; i < wheels.length; i++) {
            DcMotorEx motor = wheels[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            DcMotor.RunMode prior = motor.getMode();
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            logDrive(names[i] + " mode=" + prior + " -> " + motor.getMode()
                    + " enabled=" + motor.isMotorEnabled() + " direction=" + motor.getDirection());
        }
        // Pedro 3 uses a fraction of the directional top speed for this constraint.
        priorPathSpeed = Constants.foresightConfig.maxPathSpeed.get();
        appliedLimit = Math.min(priorPathSpeed, ShotRoute.CRUISE_LIMIT);
        Constants.foresightConfig.maxPathSpeed.set(appliedLimit);
        logDrive("max wheel power " + ShotRoute.MAX_WHEEL_POWER);
    }

    @Override void sampleDrive(boolean starting, double remaining) {
        double[] command = ((Mecanum) follower.drivetrain).wheelPowers;
        double volts = voltage();
        if (starting) restVolts = minVolts = volts;
        else if (Double.isFinite(volts) && (!Double.isFinite(minVolts) || volts < minVolts))
            minVolts = volts;
        StringBuilder row = new StringBuilder(String.format(Locale.US,
                "%s remaining=%.2f volts=%.3f startV=%.3f minV=%.3f FL/FR/BL/BR cmd,power,ticks,amps",
                follower.mode(), remaining, volts, restVolts, minVolts));
        for (int i = 0; i < wheels.length; i++) {
            int ticks = wheels[i].getCurrentPosition();
            if (starting) initialTicks[i] = ticks;
            row.append(String.format(Locale.US, " %+.3f,%+.3f,%d,%.2f",
                    starting ? 0 : command[i], wheels[i].getPower(), ticks - initialTicks[i],
                    wheels[i].getCurrent(CurrentUnit.AMPS)));
        }
        logDrive(row.append(" pathLimit=").append(appliedLimit).toString());
    }

    @Override protected void updateMechanisms(boolean enabled) {
        // Set the limit for the next Pedro update. A brake or arrival ends the higher setting.
        if (priorPathSpeed != null) {
            double limit = Math.min(priorPathSpeed, enabled ? travelLimit() : ShotRoute.CRUISE_LIMIT);
            if (limit != appliedLimit) {
                appliedLimit = limit;
                Constants.foresightConfig.maxPathSpeed.set(limit);
                logDrive("path speed limit " + limit);
            }
        }
        super.updateMechanisms(enabled);
        if (enabled) telemetry.addData("Drive cap", "%.0f%% wheel power | path %.2f",
                100 * ShotRoute.MAX_WHEEL_POWER, appliedLimit);
        if (enabled && restVolts > 0)
            telemetry.addData("Drive voltage", "start %.2f V | lowest sampled %.2f V", restVolts, minVolts);
    }

    @Override public void stop() {
        try {
            super.stop();
        } finally {
            if (priorPathSpeed != null) Constants.foresightConfig.maxPathSpeed.set(priorPathSpeed);
        }
    }
}
