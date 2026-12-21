package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public final class Constants {
    private Constants() {}

    public static final MecanumConfig DRIVE = new MecanumConfig(c -> {
        c.frontLeftName.set("LFMot");
        c.frontRightName.set("RFMot");
        c.backLeftName.set("LBMot");
        c.backRightName.set("RBMot");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
        // Write the requested endpoints even after a very small stick or trigger change.
        c.powerThreshold.set(0.0);
    });

    public static final PinpointConfig PINPOINT = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // The team confirmed both offset multipliers are intentional.
        c.xPodOffset.set(6.6407480315 * 2);
        c.yPodOffset.set(7.467519685 * 2);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
}
