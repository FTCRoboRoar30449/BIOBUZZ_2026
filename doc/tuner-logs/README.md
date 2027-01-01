# Shot Tuner RED — session logs, 1 Jan 2027

*Updated after 22 sessions: 94 graded balls, 40 speed samples. `shots.csv` carries a `paced`
column - `no` is everything before the speed-gated feed, `yes` is after.*

Extracted from 18 `ShotTuner_RED` runs on the Control Hub (about 14 MB of raw logs; only the
evidence is kept here). Raw sessions stay on the hub under `FIRST/RoboRoarLogs/`.

- **`shots.csv`** — 61 graded balls, one row each
- **`launch-speeds.csv`** — all 28 flywheel speed samples, one per feed

Every shot was NECTAR at pose 1, (48, 24) heading 90, range 32.5 in, turret ~20.1, hood 71.
No pollen has been fired yet.

## The paced feed worked, and it moved the problem

One session has now run with the belt gated on wheel speed. The droop it was built to remove is gone,
and the evidence is the direction of the misses rather than the score:

| | too low | too high |
|---|---|---|
| before | **27** | 3 |
| paced | 5 | **7** |

Fisher exact, two-sided: **p = 0.0023**. That is not a small-sample accident. The systematic
"everything falls short" signature has been replaced by misses in both directions, which is what
scatter looks like once a systematic error is removed.

The speed samples say the same thing outright. **Every ball in the paced session left at or above
target** - ratios 1.0008 to 1.0273, against 0.951 to 0.991 for everything before it:

```
3257 of 3200   3343 of 3254   3300 of 3254   3214 of 3199   3214 of 3144
```

Note 3343 rpm. Whatever the nectar wheel's limit is, it is not 3043 - and that retires for good the
"shooter cannot reach target" conclusion drawn earlier from four samples.

**The score did not improve** - 36% paced against 43% before, on 33 balls against 61. The reason is
visible in the same numbers: the wheel now overshoots. The gate opens at 96% and the controller keeps
pushing, so by the time a ball is released it is at 100-103% of target. The droop had been partly
cancelling a table that is slightly hot, and removing the droop exposed it.

So the next thing to tune is the speed, downward, which is what the tool is for. The offsets it
learned in that session were still hunting - it tried -55, 0 and +55 - because 33 balls across three
commanded speeds is not enough repeats at any one of them.

## Was it the hood? No - and the tool cannot currently tell you

**The hood was commanded 71.0 or 71.1 deg on all 61 balls. It has never been varied.** So it cannot
explain why some of those balls scored and some did not: identical hood, both outcomes.

What the balls do separate by is position in the volley:

| | scored | rate |
|---|---|---|
| ball 1 | 18/27 | **67%** |
| ball 2 | 6/17 | 35% |
| ball 3 | 2/17 | **12%** |

(Pre-paced figures. With the gate on, the monotonic collapse is gone: 55% / 18% / 36%.)

And of 30 directional calls, **27 were "too low"** against 3 "too high".

That is a volley droop signature, not a hood signature. A hood a degree or two off would pull ball 1
down as well, and ball 1 scores two thirds of the time — including **6 of 6** at a commanded 3146 and
**5 of 5** at 3198. The balls that miss are the ones fired after the flywheel has already given up
energy and not recovered.

**But "the hood is not the cause of the variation" is not the same as "71 deg is right."** A
systematically wrong hood would depress every ball equally and would be invisible in this data,
because the hood has never moved. Testing it needs the hood varied deliberately, and
**the tuner has no hood control at all** - by design, since hood is a weak and sign-flipping lever
for arrival height (+22 mm/deg at 24 in, -7 at 30 and 36, -37 at 42) and driving it from a high/low
call would help at one range and fight the operator at another. That reasoning still holds for
*automatic* correction; it does not argue against a manual trim for exactly this question.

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
