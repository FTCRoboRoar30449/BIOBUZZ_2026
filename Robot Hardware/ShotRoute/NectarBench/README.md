# V5 wheel tuning | 23 Dec 2026

Adaptive Shot Practice RED selects COMBINED at 12.60 through 12.90 V before load. This provisional window surrounds the tested supply around 12.65 V. Pollen above it uses its earlier BENCH profile. Both use original settings below it or with missing voltage. Nectar above it uses original settings. Reverse loading uses the original gains. The map targets stay fixed. Events record actual gains. The telemetry file records both wheel requests.

| Wheel | Target | P | I | D | F | Unloaded mean | Speed check |
|---|---:|---:|---:|---:|---:|---:|---:|
| Pollen | 3030 | 3.2 | 0.125 | 0 | 13.35 | 3043.9 | 2.994 s |
| Nectar | 3100 | 3.2 | 0.135 | 0 | 13.95 | 3126.4 | 2.074 s |

Means use 2.5 to 5.5 s. Speed checks replay the common 370 ms window within 98.5 to 102 percent and at least the target at release. An empty ready_ms means that trial never qualified. Each row is a single test from rest. Original Nectar measured 3089.4 and 3207.6 RPM in two tests. Battery, friction and temperature can change results. Pollen B2 measured 2886.2 at this battery in the retest. All wheels coasted to zero between trials.

* [Nectar A](rpm-1798074034319.tsv) and [raw](rpm-1798074034319.csv)
* [Nectar B](rpm-1798074188255.tsv) and [raw](rpm-1798074188255.csv)
* [Pollen retest](../PollenBench/rpm-1798074375351.tsv) and [raw](../PollenBench/rpm-1798074375351.csv)
* [Both wheels with belt, turret and intake](../TurretBench/V5.md)
