# Shot Tuner RED — design

**Date:** 2026-12-31
**Status:** approved 2027-01-01
**Branch:** `version-10` (local, uncommitted)

## Intent

A calibration OpMode for dialling in shot values pose by pose, and for producing the field data
that corrects the simulator. The operator shoots, says where the ball crossed a vertical plane just
in front of the HIVE, and the OpMode immediately adjusts the shot so the next one can be judged.
Twelve poses, one controller, no path following.

Why now: a full day of simulator work established that the *shape* of the shot tables is right
(slope against range, hood against range) but the absolute values cannot be settled from simulation
— every attempt to do so was contradicted by the field. The absolute level has to come from the
robot. This is the instrument for collecting it efficiently.

## Goals

1. Walk twelve fixed poses, starting at (48, 24, 90 deg).
2. At each pose run the load sequence: **1 nectar → shoot → grade, 3 nectar → shoot → grade,
   1 pollen → shoot → grade, 4 pollen → shoot → grade.**
3. Grade each shot with up to two directional calls plus scored / not scored.
4. Apply the implied correction immediately, so the same pose can be re-shot until it is right.
5. Record every shot to the robot's existing run log - including the misses on the way to a working
   value - with the values used, the grade, battery voltage and achieved speed.
6. Advance to the next pose on a button.
7. Everything on gamepad 1.

## Non-goals

- Path following or auto-driving. The operator positions the robot.
- Replacing `CellShotPracticeRed`, `AdaptiveShotPracticeRed` or any competition OpMode.
- Changing `POLLEN_V`, `POLLEN_HOOD` or any live table. This tool *measures*; applying what it
  learns is a separate, deliberate step.
- Nectar table work beyond recording. Nectar was never swept in simulation and has no validated
  model; its rows are collected for later.

## Anti-goals

- **Growing into `CellShotPracticeRed`.** That file is 619 lines with four trial modes, CSV
  browsing, seed loading and dual-lane editing, and the operator's verdict is that it is
  overcomplicated and did not work. If this tool needs a mode selector, something has gone wrong.
- **Silently folding a voltage error into a geometry correction.** A shot taken on a sagging pack
  that leaves at 96% of target is not evidence about hood or speed. Those shots must be visibly
  flagged, not quietly tuned against.
- **Auto-applying corrections to the live tables.** The run log is the deliverable.

## Constraints

### The grading frame

The operator judges the ball where it crosses **a vertical plane immediately in front of the HIVE**
— "like a wall before entering the hive". That is the same quantity the simulator records as entry
lateral and entry height, so grades and simulation are directly comparable.

### Which knob each grade moves

Measured from the trajectory, not assumed. Displacement at that plane per unit of each control:

| Range | per 1 deg hood | per 50 rpm | per 1 deg turret |
|---|---|---|---|
| 24 in | +22 mm | +29 mm | 11 mm |
| 30 in | **-7 mm** | +45 mm | 13 mm |
| 36 in | **-7 mm** | +47 mm | 16 mm |
| 42 in | **-37 mm** | +64 mm | 19 mm |

**Hood is a weak and sign-flipping lever for arrival height** — positive at 24 in, negative beyond
30. Raising the hood starts the ball steeper but slows it horizontally and gives it longer to fall;
past about 30 in the falling dominates. **Speed is strong and consistent in sign everywhere.**

So:

- **too left / too right → turret**
- **too high / too low → rpm**
- hood is not driven by grades at all. It sets how steeply the ball drops in, which is a separate
  question from where it arrives, and wiring it to height would fight the operator at long range.

### Voltage

`RobotHardware.serviceShooterVoltageComp` already corrects the flywheel feedforward for pack
voltage (`kF * 12.0 / max(9.5, volts)`, hub write gated on change) and `MechController` already
records achieved-versus-commanded speed at each feed. Both are live. This tool consumes them; it
does not reimplement them.

Compensation asks for more duty but cannot create headroom. Shots observed at 11.2-11.8 V left at
96-97% of target, so the raw voltage evidence is logged per ball and the correction is adjusted for
it (see "Separating a slow wheel from a bad shot").

## Approaches

**A. New standalone OpMode (chosen).** About 250 lines. Target pose readout, operator positions the
robot, four-stage load sequence, grade, correct, log, advance. Reuses the intake and indexer
behaviour tuned on 30 Dec (`MechController.useAdaptivePracticeTuning`) and nothing else.
*Trades away* `CellShotTable`'s CSV tooling; the existing run log replaces it.

**B. A tuning mode inside `TeleopMech RED`.** Driving, intake and indexer come free.
*Rejected:* it puts calibration logic inside the competition OpMode, which is how the previous tool
reached 619 lines.

**C. Repair `CellShotPracticeRed`.** Keeps its CSV persistence and station selector.
*Rejected:* the operator reports it does not work and is overcomplicated; the four trial modes, CSV
browsing and seed loading are most of the reason. Fixing it means first understanding all of it.

## The design

### The twelve poses

Chosen to span range and turret angle, and deliberately split between inside and outside the
`RedShotMap` pocket — inside is where the robot currently scores, outside is where it fails, and the
difference between them is the thing being measured. All are within the solver's 15-46 in table and
the turret's +-105 deg limit.

| # | x | y | heading | range | turret | hood | pocket |
|---|---|---|---|---|---|---|---|
| 1 | 48 | 24 | 90 | 29.5 | +14.6 | 73 | in |
| 2 | 60 | 24 | 90 | 29.0 | -9.5 | 74 | in |
| 3 | 72 | 24 | 90 | 33.2 | -30.7 | 72 | in |
| 4 | 54 | 30 | 90 | 22.7 | +3.4 | 77 | in |
| 5 | 66 | 18 | 90 | 36.2 | -17.4 | 71 | in |
| 6 | 48 | 24 | 60 | 31.7 | -19.3 | 73 | outside |
| 7 | 60 | 24 | 120 | 27.3 | +25.5 | 75 | outside |
| 8 | 42 | 20 | 75 | 36.0 | +5.4 | 71 | outside |
| 9 | 78 | 26 | 105 | 33.7 | -25.4 | 72 | outside |
| 10 | 60 | 14 | 90 | 38.9 | -7.0 | 70 | outside |
| 11 | 56 | 36 | 90 | 16.8 | +2.5 | 80 | outside |
| 12 | 40 | 12 | 90 | 43.4 | -20.9 | 68 | outside |

Pose 1 is the requested start. Poses 6 and 7 are the same spots as 1 and 2 rotated out of the
pocket, so the pocket correction can be isolated with range nearly unchanged.

**These range and turret figures are POLLEN's.** The barrels sit 200 mm apart across the robot, so
one floor position is two different shots: at pose 1, POLLEN is 29.6 in and NECTAR is 32.5. The first
field run logged exactly 32.5 for its NECTAR shot, which is how this was caught. The table is a
driving target and a POLLEN reference only - corrections and telemetry key off a live solve of
whichever lane is actually being fired, never off these numbers.

Poses 11 and 12 were added after checking coverage. The first ten span 22.7 to 38.9 in, but the
table spans 15 to 46, so a fit over them alone extrapolates over 7.7 in at the short end and 7.1 at
the long end - and extrapolation past the measured span is what produced the retracted conclusions
earlier in this work. 11 and 12 push the span to 16.8-43.4, covering nearly the whole table. They
are the limits of the practice region: the goal sits at (59.2, 56.2), so shorter than about 16 in
means driving past it, and longer than about 44 in runs out of floor or turret.

Largest interior gap in the twelve is 4.6 in, against a table that changes about 10 rpm per inch -
so no interior stretch is unconstrained by more than about 45 rpm.

The poses are data, not structure. They live in one array, and a later session can replace or extend
them and re-run without touching anything else.

### Controls, gamepad 1 only

| Control | Action |
|---|---|
| Left stick / right stick X | drive (field-relative, same as teleop) |
| **A** | shoot the current stage |
| **X** | intake / advance the load for this stage |
| **D-pad up / down** | grade: too high / too low |
| **D-pad left / right** | grade: too left / too right |
| **Y** | grade: scored |
| **B** | grade: not scored |
| **Right bumper** | confirm the grade, apply the correction, log the row |
| **Left bumper** | undo the last grade |
| **Start** | advance to the next pose |
| **Back** | re-shoot this stage without advancing |

Up to two directional calls may be active at once; pressing a third replaces the oldest. Direction
and scored/not-scored are independent: a ball can be scored and still have been high and left.

### Grading granularity

**One grade per ball, not per volley.** The 3-nectar and 4-pollen stages are graded four times, not
once. Averaging a volley would erase the single most informative thing observed so far - that the
first three balls score and the fourth does not, because the flywheel has not recovered - and that
per-ball difference is the point of running multi-ball stages at all.

### What a volley actually is (corrected 1 Jan, on the field)

The design assumed one ball per trigger, each with its own speed sample. **Both halves are wrong.**
The feed empties the whole lane in a single FEEDING phase: a 3-ball stage leaves as one volley, the
ball counter decrements once, and exactly one `LAUNCH_SPEED` is recorded for the cycle.

So grading walks the volley instead. One `A`, three balls in the air, then `RB` steps through grading
ball 1, 2 and 3 with no further `A` - their flight is already over.

**Only ball 1 carries a speed sample, and only ball 1 may move an offset.** For balls 2 and 3 the
speed is genuinely unknown: not zero, and not the same as ball 1's. Their grades are still recorded
with their ball index, because the positional evidence is real, but they must not be converted into
a correction - a ball that flew low for an unmeasured reason cannot be told from one the pack dragged
down, and guessing is the exact mistake this tool exists to avoid.

That restriction turns out to be the right behaviour on its own merits, not just a concession to the
missing data. When ball 1 scores and balls 2 and 3 fall short, the table is not wrong - the flywheel
has not recovered between feeds. Adding rpm for those two would push ball 1 long to chase a droop
that more speed does not fix. Ball 1 tunes the table; balls 2 and later measure the recovery, and the
`idx` field carries that apart in the log.

### Separating a slow wheel from a bad shot

Per-ball grading is only safe with this. A speed shortfall looks exactly like "too low":

| Range | ratio 0.99 | 0.98 | 0.97 | 0.96 |
|---|---|---|---|---|
| 24 in | -18 mm | -36 mm | -55 mm | -75 mm |
| 30 in | -28 mm | -57 mm | -86 mm | **-117 mm** |
| 36 in | -29 mm | -60 mm | -91 mm | -123 mm |
| 42 in | -40 mm | -81 mm | -124 mm | **-168 mm** |

A 100 mm "way too low" call at 30 in is fully explained by a 3.5% speed shortfall. Shots on the
field have been leaving at 96-97% of target at 11.2-11.8 V. Without this, the tool would tune the
battery rather than the robot, and worst on the last ball of each volley.

Every shot already carries what is needed: `MechController.recordLaunchSpeed` captures achieved
versus commanded flywheel speed at the instant of feed.

On confirm, compute the displacement attributable purely to the speed shortfall:

```
attributable_mm = plane_height(range, hood, rpm_achieved)
                - plane_height(range, hood, rpm_commanded)
```

then classify. **Ratio alone is not enough, and the first field run proved it within one shot:**

```
LAUNCH_SPEED lane=NECTAR rpm=3043 target=3200 ratio=0.9508 volts=12.14
```

95.1% of target on a **12.14 V** pack. On a ratio-only policy that reads as "partly the battery" and
about 150 mm of any low call would have been credited to a pack in perfect health. It is not sag -
the table is asking for speed the motor does not deliver, and adding rpm offset makes it worse by
commanding even more unreachable speed. So the band needs voltage too:

| Ratio | Pack | Band | What happens |
|---|---|---|---|
| >= 0.98 | any | `CLEAN` | full correction from the grade |
| < 0.98 | 10.5-11.5 V | `PACK_LOW` | subtract `attributable_mm`, correct the **residual** only |
| < 0.98 | under 10.5 V | `PACK_FLAT` | no vertical correction - change the battery |
| < 0.98 | **11.5 V or more** | `SHORTFALL` | no vertical correction - **the table or the mechanism is wrong** |

`PACK_FLAT` and `SHORTFALL` both correct nothing vertically, but they are kept apart because the
remedies are opposite: one is "charge it", the other is "the shooter cannot reach this speed at all".
Telemetry names which one it is.

An unmeasured voltage reads as healthy, so a shortfall is never silently blamed on a pack nobody
measured.

Lateral grades apply on every band: a slow wheel does not push a ball sideways.

The telemetry says why, per shot, so the operator can see it rather than trust it:

```
ball 3  2914/3041 = 95.8%   -> 117 mm of the 'low' is the pack, not the shot
```

### The correction

On confirm, for each active directional call:

```
too left   -> turret -= STEP_MM / mm_per_deg_turret(range)
too right  -> turret += STEP_MM / mm_per_deg_turret(range)
too low    -> rpm    += STEP_MM / mm_per_rpm(range)
too high   -> rpm    -= STEP_MM / mm_per_rpm(range)
```

`STEP_MM` defaults to 100 mm, the operator's "way too" being roughly a third of the 508 mm mouth
width. The per-range sensitivities come from the table above, interpolated. The vertical grade is
reduced by `attributable_mm` first, as above. Corrections are held as live offsets on top of the
solver's answer, never written into the tables.

**Offsets are keyed by range and turret angle, not by pose index.** Pose identity does not
generalise; range and turret do, and they are what the tables and the simulator are indexed on. This
is what lets the twelve poses - which deliberately span 60 to 120 degrees of heading - contribute to
one model rather than ten unrelated numbers. A correction learned at pose 6 is therefore available
at any other pose of similar range and turret, including one at a different heading.

### Why heading needs no axis of its own

Heading is not a third key, because its whole effect already arrives through the two that are keyed.
The aim triangle is struck from the shooter cage centre - 105 mm forward and 100 mm right of centre -
not from the robot's origin, so rotating in place swings the barrel around the origin and changes
both the barrel-to-target distance and the turret angle needed to close it. Nothing else about the
shot changes: the ball still leaves the same barrel at the same elevation into the same CELL.

Poses 1 and 6 are the test. Same x and y, 30 degrees apart:

| | range | turret |
|---|---|---|
| pose 1, 90 deg | 29.5 in | +14.6 |
| pose 6, 60 deg | 31.7 in | -19.3 |

2.2 in of range and 34 degrees of turret, from rotation alone. If heading carried an effect beyond
those two, poses 1 and 6 would still disagree after correcting for range and turret - and that
disagreement is precisely what the pose set is built to expose. Poses 2 and 7 repeat the test in the
other rotational direction.

This also predicts where the robot has been failing. Rotating out of the `RedShotMap` pocket loses
the hand-measured local correction those seven points carry, which is a pocket effect, not a heading
effect, and is why it looked like heading mattered.

### Closing in on the window edge

The correction step halves once a pose has scored, and stays halved.

This is not polish - it is what makes the window measurable. A 100 mm press is 111 rpm at 30 in and
78 at 42, so a full step alone brackets the scoring edge to about +-110 rpm. The simulator claims
windows between 56 and 634 rpm wide, which +-110 rpm cannot tell apart. Halving after the first
score brackets the edge to about +-55 rpm, which can.

### Logging: the existing run log, not a new file

No new writer and no new path. Each confirmed shot is one line in the run log the robot already
keeps, which is the same file this work has been pulling from all along.

`BenchLog` writes to `AppUtil.FIRST_FOLDER/RoboRoarLogs` as `RR-<wall>-<mode>-<n>.log`, started by
`MechController.startRunLog(mode)`; this OpMode calls it with `"ShotTuner"`. `BenchLog.event` also
mirrors to logcat under the `RoboRoar` tag, so a session can be read over `adb logcat` without
pulling anything.

`benchLog` is private, and the codebase already has the idiom for this - `logSeek` at
MechController:168 is a one-line passthrough. Add its twin:

```java
public void logShot(String message) { benchLog.event("SHOT " + message); }
```

That is the entire robot-side addition. The OpMode lives in the `robot` package alongside
`CellShotPracticeRed`, so it can reach it.

One line per confirmed shot, in the same `key=value` style as the existing `LAUNCH_SPEED` line:

```
SHOT pose=1 x=48.2 y=23.7 hdg=90.4 range=29.6 ball=POLLEN idx=3 turret=-14.6 hood=73.4
     rpm=3041 toff=-2.0 roff=+110 gv=low gh=none in=false volts=11.74 hit=2914
```

- `idx` is which ball of the volley, 1 to 4. The whole reason for multi-ball stages.
- `gv` is high/low/none and `gh` is left/right/none - a ball cannot be both high and low, so four
  booleans were two fields pretending to be four.
- `toff` and `roff` are the accumulated corrections, and are the deliverable.
- `volts` and `hit` are restated here rather than joined from the neighbouring `LAUNCH_SPEED` line,
  because the grade arrives seconds after the launch - the operator has to watch the ball land and
  press buttons - so the two are separated by intervening state and button lines, not adjacent.

Deliberately **not** recorded: `ratio` (= `hit/rpm`), any `suspect` flag (= ratio below 0.98),
`attributable_mm` (recomputed from the same inputs), ball count (fixed by stage) and stage itself
(fixed by `ball` and the volley length). Each is a function of fields already on the line, and a
stored derived field is one that can disagree with its own inputs.

**Every shot is recorded, including the misses on the way to a working value.** Those misses are what
locate the window edge; discarding them would discard the measurement.

Three things this buys over a separate CSV. `RunLog` already prunes old files and checks free space,
so that logic is not written twice. The rows land on one timeline interleaved with `LAUNCH_SPEED`,
state transitions and `BUTTON` events, so a surprising shot can be read in context instead of as a
summary row. And extraction is `grep '^SHOT ' RR-*.log`.

### Extracting the noise for the simulator

This is the real output. The simulator has no backspin, an estimated CELL restitution and no
shot-to-shot variation at all, so it is deterministic where the robot is not. What it needs is a
per-shot spread, in rpm, and this run can supply it by subtraction.

Four things move a shot, and three of them are measured, so they can be removed:

| Source | How it is removed |
|---|---|
| Pack voltage | `rpm_hit` vs `rpm_cmd`, per ball |
| Pose error | true pose is logged, not the nominal one |
| Flywheel recovery in a volley | `ball_index` with `rpm_hit` |
| Everything else | **the residual - this is the answer** |

What remains is ball-to-ball variation, how the ball sits against the wheel at feed, and backspin.
Pooling residuals across twelve poses after removing the range trend leaves roughly 48 degrees of
freedom, enough to put that spread within about 10% - a usable sigma for the simulator to inject.

The second output is **window width, real against simulated.** If the real scoring window is as wide
as the simulator claims, then the robot's misses are not marginal and the remaining error is
systematic - the pocket and hood correction. If the real window is far narrower, the simulator's
restitution is wrong and the shot has less margin than any table implies. Those two call for
completely different next steps, and nothing measured so far distinguishes them.

### Reused behaviour

`MechController.useAdaptivePracticeTuning()` — 200/175 tick storage travel, 500 ms nectar reverse,
closed-loop position indexing — the intake and indexer settings tuned on 30 Dec.

## What is left to the builder

- Whether a stage auto-advances on a successful grade or always waits for Back / Start.
- How close to the target pose counts as "at the pose", and whether being out of tolerance blocks
  shooting or only warns. Suggest warn, since the true pose is logged either way.
- Telemetry layout.
- Whether the per-pose offsets persist across a power cycle.
