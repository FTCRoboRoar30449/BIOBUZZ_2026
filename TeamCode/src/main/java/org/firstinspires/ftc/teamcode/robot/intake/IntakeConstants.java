package org.firstinspires.ftc.teamcode.robot.intake;

/** Shared Pollen and Nectar collection settings. Distances are millimeters, times milliseconds. */
public final class IntakeConstants {
    private IntakeConstants() {}

    public static final double CRUISE = 0.60;
    public static final double REJECT_POWER = 0.70;
    public static final double SLOW = 0.20;
    public static final double CONVEYOR = 1.0;
    public static final double SLOW_MM = 22, ENTER_MM = 18, CLEAR_MM = 24;
    public static final long SLOW_MS = 300, FINAL_ADVANCE_MS = 125;

    public static final double POLLEN_GATE = 0.3100, NECTAR_GATE = 0.5267;
    public static final long GATE_MS = 1000, REJECT_MS = 700, CLEAR_TIMEOUT_MS = 1800;
    public static final int TOTAL_CAPACITY = 4, NECTAR_CAPACITY = 3;

    // V1 bed geometry and servo calibration are specific to each tunnel.
    public static final double POLLEN_BED_MM = 13, NECTAR_BED_MM = 18;
    public static final double POLLEN_UP = 0.7800, POLLEN_DOWN = 0.5400;
    public static final double NECTAR_UP = 0.2900, NECTAR_DOWN = 0.4830;
    public static final int POLLEN_TICKS = 250, NECTAR_TICKS = 300;
    public static final long INDEX_TIMEOUT_MS = 1500;
}
