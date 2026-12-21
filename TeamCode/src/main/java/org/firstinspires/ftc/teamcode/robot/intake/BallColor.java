package org.firstinspires.ftc.teamcode.robot.intake;

/** V1 hue and saturation windows after normalizing the strongest RGB channel to 255. */
public enum BallColor {
    UNKNOWN, POLLEN, RED_NECTAR, BLUE_NECTAR;

    public static BallColor classify(float hue, float saturation) {
        if (hue >= 80 && hue <= 110 && saturation >= .50f) return POLLEN;
        if (hue >= 15 && hue <= 35 && saturation >= .45f) return RED_NECTAR;
        if (hue >= 215 && hue <= 240 && saturation >= .60f) return BLUE_NECTAR;
        return UNKNOWN;
    }

    /** If both sensors identify different colors, prefer the closer reading. */
    public static BallColor choose(BallColor left, double leftMm, BallColor right, double rightMm) {
        if (left == UNKNOWN) return right;
        if (right == UNKNOWN) return left;
        return leftMm <= rightMm ? left : right;
    }
}
