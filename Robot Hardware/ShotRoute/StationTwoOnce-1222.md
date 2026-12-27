# Station 2 move, 2026-12-22

[Log](StationTwoOnce-1222.log) and [temporary drive-only source](StationTwoOnce-1222.java.txt). After a battery change and the [wheel checks](Elevated-22.md), the driver confirmed setup and clearance for one rightward move. Assumed pose (48, 24, 90 degrees), goal (60, 24, 90 degrees). Direct Mecanum right command capped at 50 percent for departure, then 37 percent. This bypassed the route follower. No automatic retry.

Pinpoint reported READY. The no-progress guard stopped the drive at 324 ms. Final estimate (48.0126, 24.0061, 90.018 degrees). The driver reported a stationary chassis and barely turning wheels. The sampled minimum was 11.235 V from 12.961 V at rest. Highest sampled individual drive current was 4.33 A. The battery swap did not resolve the symptom. Do not infer a failed battery or individual motor from these data.

Station 2 was not reached. For calibration, with power disconnected move the center by hand to (60, 24), heading +Y, then use Shot Route 2 (60,24). Inspect roller freedom, clearance under chassis weight and drivetrain resistance before powered travel. Reverse wheel directions under command remain unverified. No permanent control or code changes.
