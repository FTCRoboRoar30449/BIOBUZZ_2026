# RED shot surfaces

Open ShotSurfaces.html offline. The default experimental overlay includes trial targets. The original and reported fits let you see the influence of that choice. A trial is not a verified score. Nothing here automatically writes to TeamCode.

## Refresh after practice

1. Archive each RR-*-TeleopTuned_RED*.log under Teleop-<epoch> in this folder. Run python BuildShotSurfaces.py with numpy and plotly installed.
2. Review Surface-pending.csv for completed plans with a first feed. Match session suffix and attempt to driver observations. Never infer scores from button presses or exit counters.
3. Add one row per nearby group to Surface-outcomes.csv. Keep six-digit session suffixes as text. Separate attempt numbers with spaces. Use blank rpm_trial_delta for unconfirmed attempts, 0 for good reported commands, and a signed proposed adjustment for trials. Split different positions or headings. Retain the original observations.
4. Rerun python BuildShotSurfaces.py. It rebuilds both HTML views, the voltage CSV, model JSON, pending list and station holdout errors. Check errors by lane and output. A lower error against historical commands does not establish a better scoring rate.
5. At new positions, record independent launch and score counts, first-feed voltage and miss direction before promoting any trial. A useful comparison holds pose and hood fixed and alternates RPM settings.

The seven calibration points per lane are anchors. One summary per group limits repeat influence. A nine-inch Gaussian scale was selected after exploring 6, 9 and 12 inches on the same seven stations. Errors are exploratory. No voltage correction is fitted. Trial poses expand the plotted boundary without establishing reliable coverage there.
