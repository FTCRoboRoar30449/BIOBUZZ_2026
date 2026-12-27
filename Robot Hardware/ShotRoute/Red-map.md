# Red audience shooter calibration

[Measured settings and voltage](Red-tested.csv) · [One-inch grid](Red-gradient.csv) · [Held-out predictions minus saved settings](Red-holdout.csv)

Seven centers, two lanes, shooters facing +Y. Nominal Pedro inches and clockwise-positive turret degrees. The 100% field is driver-reported for saved settings only. Raw controller results and missing counts remain intact. RPM is the requested motor speed. The column rpm_feed records measured speed.

For each lane, use the measured difference from the CAD bearing at each station. Weight those differences by inverse squared distance in the field plane. For RPM and hood, first adjust each station for the difference in pivot-to-target distance using approximately +10 RPM/in and −0.4 degrees/in from the original table. Blend using the same weights. At the saved centers the original commands take precedence. The baseline validity checks still apply. Voltage is observed, with no battery correction fitted.

Full weighting covers x 42–84, y 19–29, heading 90 ±3 degrees. The correction fades to zero over 6 inches in X, 5 in Y, or 12 more degrees of heading. All measured Y values are 19 and 24. Values near Y 29 are extrapolated. Grid sources indicate base, map, blend or invalid. Derivatives use centered differences over ±0.1 inch at 90 degrees. The base table can step at range boundaries. A valid calculation does not imply chassis clearance or successful scoring.

Across 14 held-out lane predictions, mean absolute differences were 45.37 RPM, 2.01 degrees hood and 5.65 degrees turret. The uncorrected model gave 100.46 RPM, 3.00 degrees and 6.72 degrees. Largest turret error was 17.61 degrees at station 3 Pollen. Validate physically, especially near stations 3–5. Estimates for 11 and 14 remain untested.

TeleOp logs use HIVE START, FEED and END events. P and N fields are commanded RPM/hood/turret. Start and first feed voltages plus sampled minimum cover a lane attempt. A missing feed voltage does not indicate a miss.
