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

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LFMot");       // E2
        c.frontRightName.set("RFMot");      // C1
        c.backLeftName.set("LBMot");        // E1
        c.backRightName.set("RBMot");       // C2
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set((6.6407480315)*2);//-13.48120741956816
        c.yPodOffset.set((7.467519685)*2);//12.6648105411079
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static boolean USE_SOFT_HEADING = true;
    public static double HEADING_SOFT_GAIN = 5.0;
    public static double HEADING_SOFT_BAND_DEG = 10.0;
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(1.7690239059665873);
                Controller secondaryTranslationalForward = Controller.proportional(0.6536070640653174);
                Controller primaryTranslationalLateral = Controller.proportional(1.7690239059665873);//Controller primaryTranslationalLateral = Controller.proportional(-689431.8882337614);
                Controller secondaryTranslationalLateral = Controller.proportional(0.6536070640653174);//Controller secondaryTranslationalLateral = Controller.proportional(-254726.66074303916);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.03014464249135628));
                c.brake.set(Controller.proportionalFeedforward(0.02562294611765284));

                c.headingFeedback.set(Controller.proportional(19.58359389286902));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.061727089393190146, 0.005835793673436087));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08354797791295593, 0.05162456172879711));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019106684390369545, 0.002064767509219204));

                c.maxAchievableForwardVelocity.set(51.82595555574629);
                c.maxAchievableStrafeVelocity.set(29.496956279457926);
                c.naturalForwardDeceleration.set(49.574109861156195);
                c.naturalStrafeDeceleration.set(96.3250203884001);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}
