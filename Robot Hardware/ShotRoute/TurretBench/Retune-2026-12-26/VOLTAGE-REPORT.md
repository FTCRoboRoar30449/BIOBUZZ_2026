# Voltage and combined-test correlation

All trials are EMPTY mechanism tests, not ball-launch or scoring trials. Both hub readings are logged; table voltage is their minimum.
Baseline gains: P 3.2/.075/0/13.45; N 1.53/.15/0/14.08. Candidate: P 3.2/.25/0/14.5; N 3.2/.25/0/14.08. All runs stagger Nectar by300ms while turret/Pollen preparation overlaps.
Candidate harness also services pending turret corrections each loop; differences in aiming time cannot be attributed solely to PIDF or voltage.

| Profile | Goal | State | Minimum V | Steady V | P RPM | N RPM | Ready ms | Final angle error |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline gains | 20 | cold start | 10.942 | 11.746 | 2871 | 3257 | not acquired | +0.96 |
| Baseline gains | -45 | already spinning | 11.689 | 11.720 | 2957 | 3257 | not acquired | +1.89 |
| Baseline gains | 45 | already spinning | 11.646 | 11.678 | 3043 | 3257 | 3999 | +0.92 |
| Candidate gains | 20 | cold start | 10.671 | 11.770 | 3021 | 3300 | 3173 | +1.45 |
| Candidate gains | -45 | already spinning | 11.702 | 11.746 | 3043 | 3257 | 6155 | -0.09 |
| Candidate gains | 45 | already spinning | 11.685 | 11.720 | 3043 | 3257 | 4146 | +0.66 |
| Candidate wide angles | -92 | cold start | 10.658 | 11.746 | 3043 | 3300 | 3700 | -0.07 |
| Candidate wide angles | 92 | already spinning | 11.667 | 11.729 | 3043 | 3257 | not acquired | -3.63 (still moving) |
| Candidate wide angles | -50 | already spinning | 11.659 | 11.729 | 3043 | 3257 | not acquired | -1.22 (still moving) |
| Candidate wide angles | 20 | already spinning | 11.663 | 11.746 | 3043 | 3257 | 3164 | +0.96 |

## Interpretation

- The largest dips occur during combined startup. Compare minimum voltage with pre-spin voltage, rather than using idle voltage as delivered shooting voltage.
- Candidate cold-start Pollen first entered the target-speed band at1.705s; full selected-lane aim/speed acquisition occurred at3.173s. First entry is not a sustained-speed guarantee.
- Large-angle readiness remains separate from wheel speed: an eight-second hold can finish while turret correction is still moving. Do not score that final transient as a settled calibration error.
- No recent test reproduced the cable-dependent wheel stall after slack adjustment, despite startup supply dips. This does not establish a universal voltage model.
- Pearson coefficients in the CSV/JSON are descriptive, per test/pose, using samples after5s; omit where voltage variation is below0.02V or speed variation is negligible. Quantized RPM, autocorrelated samples, changing commands/gains, current and warm-up limit interpretation. Samples are not independent volleys.
- Do not pool startup and steady operation into a causal voltage fit. An RPM rise itself changes current and voltage. Different profiles and battery discharge confound cross-run comparisons.
- Next voltage validation: repeat matched settings/poses under multiple measured battery conditions, including real balls. Log actual release voltage, recovery dips and observed outcomes. Keep RPM regulation/feed readiness; do not apply an arbitrary inverse-voltage multiplier to requested RPM.

[Plot](voltage-rpm-comparison.png) | [CSV](voltage-test-summary.csv) | [JSON](voltage-test-summary.json)
