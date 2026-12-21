package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

public final class HoldTuning {
    private HoldTuning() {}

    // V2 starting values. Power is a fraction of full wheel power.
    public static final double MAX_CORRECTION_POWER = 1.0;
    public static final double REANCHOR_INCHES = 4.0;
    public static final double REANCHOR_RADIANS = Math.toRadians(20);

    // V1 measured speeds and Foresight gains. Give each OpMode its own controllers.
    public static final double FORWARD_IPS = 46.86324120179631;
    public static final double STRAFE_IPS = 25.908131994135488;

    public static ForesightConfig foresight() {
        return new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(1.111419550199705))
                    .put(2.5, Controller.proportional(3.008118886648733)));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(1.0))
                    .put(2.5, Controller.proportional(2.9)));
            c.coast.set(Controller.proportionalFeedforward(0.047598835486000385));
            c.brake.set(Controller.proportionalFeedforward(0.04045901016310033));
            c.headingFeedback.set(Controller.proportional(4.9));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056943130245014385, 0.007070295177664639));
            c.linearBrakeCoefficients.set(Matrix.diag(0.07322219300109772, 0.044374395639848546));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016881953541030567, 0.002132122963638851));
            c.maxAchievableForwardVelocity.set(FORWARD_IPS);
            c.maxAchievableStrafeVelocity.set(STRAFE_IPS);
            c.naturalForwardDeceleration.set(48.73200224543318);
            c.naturalStrafeDeceleration.set(99.09850638864432);
        });
    }
}
