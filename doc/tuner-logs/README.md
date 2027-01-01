# Shot Tuner RED — session logs, 1 Jan 2027

Extracted from 18 `ShotTuner_RED` runs on the Control Hub (about 14 MB of raw logs; only the
evidence is kept here). Raw sessions stay on the hub under `FIRST/RoboRoarLogs/`.

- **`shots.csv`** — 21 graded balls, one row each
- **`launch-speeds.csv`** — all 14 flywheel speed samples, one per feed

Every shot was NECTAR at pose 1, (48, 24) heading 90, range 32.5 in, turret ~20.1, hood 71.
No pollen has been fired yet.

## The flywheel speed reading is quantised

Every speed ever measured is one of exactly four values:

| rpm | 3043 | 3086 | 3129 | 3171 |
|---|---|---|---|---|
| gap |  | +43 | +43 | +42 |

That is a ~43 rpm step, so it is the resolution of the velocity reading, not real shot-to-shot
variation. **Ratios are quantised with it**: 0.9508, 0.9642, 0.9776, 0.9909 are the only values
possible near target, and they are 1.3 percentage points apart. Any threshold placed inside that
spacing — the band logic uses 0.98 — is deciding on a number that cannot land between its steps.

## The shooter is not capped at 3043 (correction)

Earlier in the session I concluded from four samples that the nectar wheel tops out near 3043 rpm and
that `NECTAR_V` was asking for unreachable speed. **The full set does not support that.** Within the
last session alone:

| order | rpm | target | ratio | volts | kF |
|---|---|---|---|---|---|
| 1 | 3043 | 3200 | 0.951 | 12.52 | 13.61 |
| 2 | 3129 | 3200 | 0.978 | 12.45 | 13.59 |
| 3 | 3171 | 3200 | **0.991** | 12.38 | 13.72 |
| 4 | 3086 | 3146 | 0.981 | 12.37 | 13.80 |

It reached 99.1% of target. And it did so **while the battery was falling**, 12.52 → 12.38 V, so
voltage is not the variable either. The pattern that fits is the velocity loop converging over
successive feeds — kF climbs 13.61 → 13.80 across the same sequence.

So the first shot after the wheel has been idle runs slow and later ones do not. That matters for the
band logic: `SHORTFALL` would blame the table on exactly the shot where the controller has simply not
caught up yet. **The threshold should probably be "after the first feed of a session" rather than a
voltage test**, but two sessions' worth of ordered samples is not enough to fix it on, and guessing
at this has already cost time twice.

## The tuning loop works end to end

Session `1798842445819` is the first evidence of the whole thing functioning:

```
graded "high"  ->  roff=-55  ->  next shot commanded 3146  ->  scored
```

A grade became a correction, the correction reached the shot, and the shot went in.

## Outcomes so far

21 graded balls: 7 scored, 14 missed. 10 of the misses were called "too low", and 6 of those are
balls 2 and 3 of a volley with no speed sample — the droop this tool was built to separate out.

## Turret slip

`turret never arrived` appears in 7 of the 18 sessions. Root cause found from the 10 Hz trace: the
turret slips about 2.2 deg during the feed and the offset stands, against a 2.0 deg arrival gate, so
the second shot of a session waits for an arrival that cannot happen and fails by 0.18 of a degree.
The tuner now widens the gate to 4.0 deg and logs the slip. **The slip itself is mechanical and
unfixed** — the robot's own note says "check slip and SERVO_MS_PER_TURRET_DEG".

## What these logs cannot tell us

- Nothing about POLLEN. Every sample is nectar.
- Nothing about range: all 21 shots are 32.5 in. The 12-pose spread exists in code but has not been
  walked, so there is still no slope data from the robot.
- Nothing about the scoring window's width, which needs repeats at one pose with the halved step.
