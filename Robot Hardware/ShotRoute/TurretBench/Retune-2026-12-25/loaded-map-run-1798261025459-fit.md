# Loaded relative turret inverse fit

Source: `loaded-map-run-1798261025459.csv`.

Complete planned run: **False**. Valid settled points: **0/9**.

Encoder zero is preserved. This is a pulse-compensation map relative to that reference, not a new chassis-forward calibration.

- missing or unexpected positive steps; run is partial
- valid measured-angle/pulse knots are not strictly monotone
- valid measured support does not bracket every desired knot; no extrapolation

| Step | Nominal label | Final pulse | E3 median | Tail spread | Tail slope deg/s | P mean/count RPM | N mean/count RPM | Valid |
| --- | ---: | ---: | ---: | ---: | ---: | --- | --- | --- |
| 1 | -92.00 | -90.000000 | -96.064453 | 0.175781 | 0.075557 | 35.510000/38.351653 | 0.000000/0.000000 | False |
| 2 | -70.00 | -66.710190 | missing | missing | missing | missing/missing | missing/missing | False |
| 3 | -45.00 | -41.719338 | missing | missing | missing | missing/missing | missing/missing | False |
| 4 | -20.00 | -18.637850 | missing | missing | missing | missing/missing | missing/missing | False |
| 5 | 0.00 | 0.761489 | missing | missing | missing | missing/missing | missing/missing | False |
| 6 | 20.00 | 20.025820 | missing | missing | missing | missing/missing | missing/missing | False |
| 7 | 45.00 | 45.951065 | missing | missing | missing | missing/missing | missing/missing | False |
| 8 | 70.00 | 72.141458 | missing | missing | missing | missing/missing | missing/missing | False |
| 9 | 92.00 | 94.000000 | missing | missing | missing | missing/missing | missing/missing | False |

Point rejection details and warnings

- Step1: incomplete hold
- Step1: load inactive during final window
- Step1: P mean wheel speed outside +/-2% of desired
- Step1: P count-derived wheel speed outside +/-2% of desired
- Step1: N mean wheel speed outside +/-2% of desired
- Step1: N count-derived wheel speed outside +/-2% of desired
- Step1: tail supply varies by more than0.25V
- Step1: P tail current sample exceeds4.5A
- Step2: missing step
- Step3: missing step
- Step4: missing step
- Step5: missing step
- Step6: missing step
- Step7: missing step
- Step8: missing step
- Step9: missing step

## Derived inverse table

Use only as a candidate for fresh physical validation. No extrapolation is performed.

Measured support: `None` degrees.

| Desired E3 angle | Requested pulse angle |
| ---: | ---: |

## Descriptive leave-one-internal-pose-out check

Forward-map MAE: missing deg; peak: missing deg. Endpoints are excluded because predicting them would extrapolate.

Interpolation fits training medians by construction. LOO is descriptive; new physical holdouts and real shots remain unvalidated.

Sample counts in each hold are correlated measurements. They are not independent trials, shots, or a confidence estimate of hit probability.
