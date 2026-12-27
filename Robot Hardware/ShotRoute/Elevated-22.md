# Elevated drive check on 2026-12-22

[Hub log](Elevated-22.log) and [temporary test source](WheelCheck22.java.txt). See [earlier field test](Drive-review-1797994422500.md) for the different battery and load.

After the battery swap and clearance, a single test commanded +22% on one drive channel at a time with the wheels raised. All channels were set to zero between pulses. The current means use the four readings per motor taken at 150 ms or later. These are samples, not continuous measurements.

| Command order | Port | SDK direction | Duration (ms) | Peak sampled (A) | Later mean (A) | Minimum (V) |
|---|---|---|---:|---:|---:|---:|
| Left front | E2 | Reverse | 425 | 1.067 | 0.539 | 13.468 |
| Right front | C1 | Forward | 423 | 0.648 | 0.284 | 13.485 |
| Left rear | E1 | Reverse | 425 | 0.710 | 0.509 | 13.477 |
| Right rear | C2 | Forward | 422 | 0.769 | 0.693 | 13.468 |

The right rear drew 2.44 times the later current of the right front. A single pulse cannot diagnose binding. All four drive encoder counts were zero throughout. Those channels are separate from Pinpoint. Electrical response confirms a load on each port. Physical wheel identity and direction need visual confirmation. For a positive command the top of each tire should move toward the front. This run does not establish whether the replacement battery resolves the field symptom.

The Hub logged completion and all outputs zero. The original app was restored and verified by SHA-256 B2D2BBE14ABFEDF3FED263C7EC275AEED18D66B35F68ABE5BED760CAA4863D29. Dashboard reported idle with no warnings or errors. The one-use gate was absent. No changes to driver controls or V2 constants.

## Repeat after clearance

[Second Hub log](Elevated-22-repeat.log). Same test build, power and order. Each channel was commanded for 423 to 424 ms. All outputs returned to zero and the original APK was restored with the same verified hash.

| Drive channel | First mean after 150 ms (A) | Repeat mean after 150 ms (A) |
|---|---:|---:|
| Left front | 0.539 | 0.588 |
| Right front | 0.284 | 0.410 |
| Left rear | 0.509 | 0.489 |
| Right rear | 0.693 | 0.498 |

Minimum sampled voltage was 13.223 V. The first run's higher right rear current did not persist. The right front drew the least current in both trials. No individual motor fault is established. Drive encoder readings stayed at zero again. Confirm physical order and direction by observation before drawing conclusions about the strafe.

## Driver observation after repeat

The driver confirmed the sequence left front, right front, left rear, right rear with each tire's top moving toward the shooter end. Positive commands therefore match the four expected corners and forward rotation. The drive encoder readings stayed at zero even with observed rotation, so the zero readings from the field run cannot establish wheel stall. This does not verify reverse rotation or ground traction.

The earlier manual right strafe logged LF +0.50, RF -0.50, LB -0.50, RB +0.50. Keep the V2 directions. The CAD reference cylinders omit the roller angles. Inspect the real robot from above for the [mecanum X pattern](https://docs.revrobotics.com/duo-build/ftc-starter-kit-mecanum-drivetrain/mecanum-wheel-setup-and-behavior) and check roller clearance. A floor test with the replacement battery is still outstanding.
