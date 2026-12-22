package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
        // Write the requested endpoints even after a very small stick change.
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

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(3.008118886648733);
                Controller secondaryTranslationalForward = Controller.proportional(1.111419550199705);
                Controller primaryTranslationalLateral = Controller.proportional(2.9);
                Controller secondaryTranslationalLateral = Controller.proportional(1.0);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.047598835486000385));
                c.brake.set(Controller.proportionalFeedforward(0.04045901016310033));

                c.headingFeedback.set(Controller.proportional(4.9));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056943130245014385, 0.007070295177664639));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07322219300109772, 0.044374395639848546));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016881953541030567, 0.002132122963638851));

                c.maxAchievableForwardVelocity.set(46.86324120179631);
                c.maxAchievableStrafeVelocity.set(25.908131994135488);
                c.naturalForwardDeceleration.set(48.73200224543318);
                c.naturalStrafeDeceleration.set(99.09850638864432);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, PINPOINT),
                new Mecanum(h, DRIVE),
                new Foresight(foresightConfig)
        );
    }

}
