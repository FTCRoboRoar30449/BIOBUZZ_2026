> Calibration correction: early powered-load runs did not explicitly establish hood, bed and gate PWM positions. Their recorded observations remain valid, but they are NOT controlled replicas of teleop and cannot establish final PIDF or loaded-map acceptance. New runs use explicit production shooting setup and both identified hub voltages. The first controlled low-power attempt stopped on low supply before either pulse; a charged battery is pending.

# Turret retuning, 25 December 2026

Calibration is in progress. No Git commit or push is authorized. The user authorized turret-only tests, then both shooter wheels and the conveyor, and reconfirmed the mechanism clear after the first protection stop. Drive motor commands remain zero in every test.

## Method
The temporary bench maps only the turret servo/E3 feedback and, for powered-load trials, Pollen, Nectar and conveyor motors. It does not construct RobotHardware or move other servos. Plans are copied through adb run-as to app-private files/turret-retune-plan.csv. External FIRST plan reads were unreliable and are not used. Commands are clamped to +/-105 degrees; the inverse fit has support only within +/-92. Each valid raw CSV is pulled under a distinct run timestamp. The importer rejects reused run identities, missing targets and incomplete holds. Partial and stopped runs are never counted as completed validation.

Reference zero uses the stored raw servo center 0.39335, approached from -12 degrees, after quiet encoder feedback. CW is positive, raw E3 ticks decrease CW, 8192 ticks/revolution, calibrated practice scale840 degrees/servo-unit. The fit is monotone piecewise linear with no extrapolation beyond its support. The precursor takes up backlash10 pulse-degrees below the final pulse. Prepared-only bounded corrections repeat this approach, retaining trim/count caps. This calibrates relative encoder positioning, not independent physical chassis-forward alignment.

Powered trials run empty Pollen3035RPM, Nectar3245RPM and conveyor95%, using the existing voltage-selected wheel PIDF profiles. They log requested and measured RPM, raw wheel positions, sampled currents, belt speed/position, voltage, target, servo pulse, E3 angle, preparation, readiness and simulated acquisition. The selected lane determines the speed gate. Acquisition is simulated, not an actual ball launch or a replacement for MechController end-to-end testing. Current and low-speed guards stop the test. Either B or Driver Station STOP also cancels. Load runs leave the turret at its last position when stopping, avoiding a return sweep while the wheels coast.

## Results so far
| Trial | Final targets | Result |
| --- | ---: | --- |
| Baseline raw25 |25|MAE1.672deg, peak4.697;16 within2deg |
| Refined fast1798254359930 |26|MAE0.696deg, peak1.938; all26 within2deg |
| Actual controller P1798255002942 |26|25 within2deg; +45 missed at2.109deg and correctly stayed not ready |
| Actual controller N holdout1798255167670 |23|All within2.1deg, but -50 had only0.0004deg margin |
| Corrected unloaded P1798255522346 |29|All within2deg, MAE0.647, peak1.890 |
| Corrected unloaded N1798255696928 |16|14 ready; +45 failed twice, so the shared fit was not accepted from P results alone |
| First powered N1798256177127 |partial|P slowdown triggered motor guard; -50 and +45 later left tolerance after first ready bit |
| Stationary +20 powered1798256712964 |3 holds|20.127deg stable; steady median3043P/3257NRPM, current about1.30P/1.31N/1.42beltA |
| Recovery1798256967472 |partial|Stopped to correct harness trim behavior after simulated acquisition |
| Verified powered N1798257354632 |7|5 acquired; -50 correction started too late while waiting on the unselected P wheel; zero correction was skipped by an old near-zero rule |
| Selected powered N1798257728037 |7|All7 acquired; no later sample beyond2.1deg. Median acquisition5036ms, worst post-acquisition1.890deg |
| Selected powered P1798258168173 |partial|P motor guard at385.7RPM, about5.97A during negative-angle movement; N3214RPM and belt2120ticks/s |

The powered P slowdown is corroborated by raw wheel-count derivatives in the preceding N run. The physical cause is unresolved. Clear/free static inspection does not explain it. A stationary negative-angle spin test is the next isolation check. Do not label the whole combined-load sweep validated.

Final readiness now acquires within1.5deg with500ms encoder spread<=0.30deg, retains the existing brief quiet check, and rejects stale samples after150ms. Once actual feed is marked, the running2deg P/2.1deg N limits and freshness continue without restarting quiet dwell for harmless in-range vibration. New goals over0.25deg cumulatively, cancellation and corrections reset acquisition. Prepared-only corrections are allowed around zero. The old Pollen one-tick tolerance extension is disabled for this prepared profile, retained for legacy paths.

Raw measurements, plans, host logs, validation scripts/JSON and source snapshots are preserved here. Actual loaded launches, ball counts, scoring accuracy and absolute forward alignment still require field validation. Temporary bench sources must be excluded from the final practice APK. Deployment and final accepted results will be added after testing.
