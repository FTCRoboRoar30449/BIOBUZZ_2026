[V5 tests, belt and intake loads](V5.md)

# E3 turret tests, 23 Dec 2026

Turret only. Stationary chassis, empty path. Servo C4 at 500 to 2500 us and E3 on intakeMot, forward motor direction read only. Positive clockwise viewed from above. Establish local zero at pulse 0.39335 after settling. Raw row group 0 measures the initial move to center relative to the beginning of each test and is excluded. All following measurements are relative to the established encoder zero. External absolute aim remains unverified.

| Raw log | Purpose | Result |
|---|---|---|
| [Small arc](e3-1798072896079.csv) | 7, 14.59 and 22 degrees each side | Quiet check stopped the test on step 11 after late drift. |
| [Uncorrected](e3-1798073017731.csv) | 30 movements, up to +/-92 | 22/30 within 2 deg, mean absolute error 1.940 deg, peak 8.057 deg. |
| [Corrected](e3-1798073162076.csv) | Same first 30 movements, then six extras | 29/30 within 2 deg, mean absolute error 0.739 deg, peak 2.285 deg on a return to zero. |
| [Alternating approaches](e3-1798073292792.csv) | Independent 52 movements | 50/52 within 2 deg, mean absolute error 0.763 deg, peak 2.388 deg. +75 from +65 and -55 from -45 were outside. |

Each matching steps.tsv uses the median of the last nine samples per target. Stable time is one millisecond past the last sample outside 0.2 degrees of that median, a retrospective estimate. Matched medians were 652 ms before and 707 ms after. Reversal test median was 645 ms. Fine motion sometimes lasted over one second. The correction improves angular error. Faster loaded release has yet to be measured.

The same +75 command landed at +73.652 CW and +83.057 CCW before compensation. After compensation it landed at +74.751 CW and +76.597 CCW on the matched sweep. The first 5-degree reversal from either extreme showed almost no motion before correction. For the alternating test, all eight approaches to +/-14.59 fell within 2 degrees.

## Adaptive Shot Practice RED

Pollen alone uses a piecewise linear pulse offset selected at the start of each move from the encoder approach. See AdaptiveTurretAim.java. The pulse in degrees equals the planned target plus offset and bounded residual trim. Servo position is 0.39335 plus pulse degrees divided by 840. Commands remain limited to +/-105 deg. The calibration table applies through +/-92 without extrapolation. The nominal shot map and encoder zero are unchanged.

The heading check simulated all integer headings at x = 42, 48, 60, 72 and 84, y = 24. The solver and travel guard accepted 986/1800 Pollen solutions, including 841 outside the local map. This does not demonstrate scoring precision at new poses. CheckAdaptiveApproach.java reproduces all 88 compensated moves against the installed source. No hardware tests with drive, intake, shooter or conveyor. The temporary test OpMode was excluded from the deployment.

[Failed feed log](../AdaptivePractice/Session-1798072411596/field-review.md) and [driver guide](../AdaptivePractice.md)
