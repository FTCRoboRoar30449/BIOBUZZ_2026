[V5 retest and current gains](../NectarBench/README.md) supersede the original practice selection below.

# Pollen wheel test | 23 Dec 2026

Six unloaded trials at a target of 3030 RPM. Only pollenShootingMot was commanded. Each trial started from rest, ran for 5.5 seconds, cut power, and coasted down. Each coast log ends at zero RPM. The temporary OpMode restored the previous PIDF at the end of the sequence. No ball feed, turret, drive or other mechanism was commanded. The external speed correction was off during measurement.

## Results

Mean and mean absolute error (MAE) use Hub speed samples from 2.5 to 5.5 seconds. Peak uses the whole trial. Ready time is the earliest speed-only opportunity in replay with the 370 ms dwell, 98.5 to 102 percent near-speed window and at least target speed at release. Each row has a single physical run. Battery voltage during the measurement window was about 12.8 V. D was zero throughout.

| Trial | P | I | F | Mean RPM | MAE RPM | Peak RPM | Peak A | Ready s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A0 original | 1.53 | 0.150 | 14.08 | 3225.9 | 195.9 | 3257 | 6.32 | No window |
| A1 | 1.53 | 0.150 | 13.20 | 3111.6 | 81.6 | 3171 | 6.01 | 2.299 |
| A2 | 2.40 | 0.060 | 13.40 | 2999.5 | 40.0 | 3043 | 6.30 | 3.933 |
| B0 | 3.20 | 0.100 | 13.20 | 3045.4 | 30.9 | 3086 | 6.49 | 3.125 |
| B1 | 4.50 | 0.110 | 13.20 | 3057.5 | 28.2 | 3086 | 7.18 | 2.655 |
| **B2 selected** | **3.20** | **0.075** | **13.45** | **3035.4** | **19.4** | **3086** | **6.75** | **2.830** |

[Set A raw readings](rpm-1798071483640.csv) and [set B raw readings](rpm-1798071625633.csv) include measured PIDF, requested RPM, measured RPM, encoder ticks, current and voltage. Set B trial 2 had the lowest MAE. Position change independently yields 3034.6 RPM for the same window. The error reduction is specific to an unloaded wheel at this target and voltage. Measure again with a ball before judging scoring or recovery.

## Practice behavior

Only Adaptive Shot Practice RED selects B2 for Pollen at a pre-load reading of 12.6 V or higher. This provisional crossover separates the recent high-voltage and lower-voltage logs. It was not calibrated over a battery discharge. DEFAULT retains the original PIDF when voltage is lower or missing. Nectar retains its settings. Reverse storage and preload use the original gains. Forward Pollen spin uses the selected gains and logs POLLEN_PIDF. The 2 percent ceiling and bounded motor request remain active on both profiles. The shot map itself is unchanged.

With the BENCH profile and Pollen only, the code can reduce the first wait to 150 ms when four or more consecutive samples have at most 1.5 percent spread and stay inside the near-speed window with no gap above 100 ms. The B2 trace then qualifies at 2.481 s from spin command instead of 2.830 s. This is a speed-only replay. The separate 400 ms reverse preload, actual starting speed, aim, driver input and loop timing affect time from G2 A. The fast path does not override aim or release below target. Validate with one Pollen at Station 1.
