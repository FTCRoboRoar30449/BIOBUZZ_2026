# Shooter settle characterization harness

**Date:** 2026-12-30
**Status:** accepted — owner directed implementation to begin without further review

Two remaining calls, made by the implementer:

- **Fork kept private initially**, as a sibling of this repo. The robot profile encodes gear ratios,
  barrel geometry and flywheel calibration, and the sweep consumes graded shot data. Engine work on
  the turret role is generic and can be offered upstream later as a separate branch carrying no
  robot-specific data.
- **Scope is the RED audience-side CELL only**, per the owner, with blue and the scoring-side CELL
  duplicated from the result afterwards by field symmetry rather than swept independently.
**Repo:** `C:\Users\samet\roboroar\BIOBUZZ_2026` (branch `refactor/robot-structure`)

## Intent and why

Shots currently reach the HIVE CELL at roughly the right distance but arrive too fast and too
flat, so the ball rebounds off the roof lip or the back of the CELL instead of coming to rest.
Scoring requires the ball to *settle*. We want to find the arrival condition that deadens a ball,
and then find every robot pose from which that condition can be produced — so a driver anywhere
inside a known region can shoot without reasoning about where they are standing.

The present solver cannot answer this. `ShooterRed` holds a range-indexed table (one row per inch
from 15 in to 46 in) solved for a **fixed 30 degree entry angle** at the CAD exit height, with
speeds scaled by 1.00982 for drag. Entry angle is therefore constant at every range and every
approach azimuth, and robot orientation never enters the hood solution at all — the turret absorbs
bearing. `RedShotMap` adds seven hand-measured points from the 22 December calibration, spanning
only x 42-84 in, y 19-29 in, yaw about 90 degrees, and `RedShotMap.weight()` fades to zero outside
that pocket. Everything beyond it falls through to the fixed-entry table.

Deadening a ball is governed by the energy it still carries at contact and the angle at which it
meets the surface. That makes the correct solve "minimize rebound", not "reach the target", and the
two pick different `(hood, RPM)` pairs for the same range. Steeper entry deadens better but costs
speed to hold range, and the hood is mechanically capped at 80 degrees, so an optimum band exists
and must shift with approach azimuth — off to the side the ball meets the roof lip and side wall at
a different attitude.

## Goals

1. Determine, per ball type, the **arrival condition band** (entry angle, entry point within the
   CELL, residual speed) in which the ball comes to rest instead of rebounding.
2. Produce the **field region** of poses `(x, y, yaw)` from which that band is reachable, for the
   RED audience-side CELL. **The pose region is not clipped to the red half of the field** — the
   owner expects to shoot that CELL from the blue side as well, so the sweep bounds are set by range
   (15-46 in), hood travel and turret reach, never by which half the robot is standing in.
3. Characterize **hood angle as a function of approach azimuth**, not range alone — the specific
   gap in the current model.
4. Cover cumulative loads: 1-4 POLLEN and 1-3 NECTAR, with the CELL filling as a volley proceeds.
5. Map the **simultaneous-fire locus**: the poses where POLLEN and NECTAR can be fired together.
6. Cover **moving shots**, where chassis velocity adds to exit velocity.
7. Account for **battery sag** across all of the above.
8. Emit results in a form that drops into `ShooterRed` and `RedShotMap` rather than a prose report
   alone.

## Non-goals

- Scoring, ranking, foul rules, or match simulation.
- Replacing the real-robot calibration workflow (`ShotLog`, `ShotFrames`, `ShotRoute`). The harness
  feeds it, not the reverse.
- HIVE tipping as an objective. Tipping is modeled because it changes which CELL is raised, but
  "the ball settles" is the target, confirmed with the owner, not "the HIVE settles".
- Autonomous path planning. Pedro paths are out of scope except as a source of poses.

## Anti-goals

Things that would make this a failure even if it ran:

- **Producing a table the robot trusts more than it should.** Two quantities are absent from the
  simulator and must never be presented as validated: see Constraints. A harness that emits
  confident absolute hood angles without flagging this would be worse than the seven points we have.
- **A sweep that cannot be rerun.** If the result is a one-off spreadsheet rather than a committed,
  reproducible job, it rots the first time the robot changes.
- **Diverging from the real control stack.** If the harness reimplements `ShotPlanner` instead of
  executing it, we characterize a model of the robot rather than the robot.

## Constraints

### Physical, from the robot

| Constraint | Value | Source |
|---|---|---|
| Turret travel | +-105 deg (`TURRET_LIMIT_DEG`), 745 deg of 1800 deg servo travel | `TurretController` |
| Turret slew | about 294 deg/s (`SERVO_MS_PER_TURRET_DEG` 3.40), per-shot recoil 0.27 deg | `TurretController` |
| Hood travel | 55-80 deg both barrels; gear ratios 158:20 POLLEN, 176:19 NECTAR, 5-turn servos | `HoodMap` |
| Barrel offsets | +-100 mm lateral from turret axis (`AXIS_LAT`), 105 mm forward (`AXIS_FWD`) | `ShooterRed` |
| Solver range | 15-46 in | `ShooterRed.TABLE_MIN_IN/MAX_IN` |
| Flywheel | 72 mm dia, 28 ticks/rev, max 3040 ticks/s, PIDF 1.53/0.15/0/14.08 | `RobotHardware` |
| Exit efficiency | 0.435 POLLEN, 0.432 NECTAR | `RobotHardware` |
| Simultaneous gate | `abs(gap) <= 3 deg`, `abs(center) <= 105`, both barrels within +-105 | `ShotPlanner.planHere` |

Note that the simultaneous gate additionally requires `RedShotMap.weight == 1` *and* practice mode,
so simultaneous fire is effectively disabled in a match today. Widening that gate is a likely output
of this work, not an input.

### Fidelity limits of the simulator

Two quantities the simulator does not provide. Both were raised with the owner and accepted.

- **No backspin.** The launcher injects a velocity at approximately half flywheel rim speed with no
  angular velocity. The real dual flywheels impart heavy backspin, which is a primary mechanism for
  killing rebound. The simulator will therefore systematically *under-credit* how dead real shots
  are.
- **Restitution is an estimated input.** Ball bounce is a `bounce` value in the season pack, flagged
  by its authors as an estimate; POLLEN and NECTAR are perforated, which makes it hard to guess.

Consequence, and the governing principle of this design: **the harness finds the shape of the
answer, not its absolute offset.** Which entry angles and speeds deaden, how the band moves with
range and azimuth, and where the feasible region closes are all structural and trustworthy. The
absolute threshold is pinned afterward by a small number of real shots, applied as an offset.

### Other

- Device names in the simulator must match the robot configuration exactly; the simulator never maps
  names or writes into the team project.
- The simulator does not model Limelight or OctoQuad. OpModes referencing them are skipped at build
  time with a reason.
- Shots carry no air drag in the simulator's launch model; loose balls do get drag in flight.

### Coordinate frames

The robot code works in "Pedro inches"; the simulator works in meters with the field centre at
`0, 0`. `ShooterRed.PEDRO_OFFSET_IN` is 72.0, with `diagramToPedro` / `pedroToDiagram` as the
conversion. Every pose crossing the boundary goes through one conversion helper in the harness, not
inline arithmetic. The season pack is the authority on field geometry; `Robot Hardware/BioBuzz
Field.step` is a cross-check for CELL dimensions, not an input the harness reads.

## Approaches

Three were considered. A fourth, using `Overture-7421/FTC-Sim` as-is, was dropped early: it models a
turret and hood, but its robot is hardcoded as team 23619's single-barrel machine with a
CR-servo turret, which this robot's dual-barrel positional-servo geometry does not fit, and its code
carries no license.

**A. Fork `Springphy-AI/ftc-sim` and do everything inside it.** Real contact physics, which is the
only thing that actually answers whether a ball settles; runs the team's unmodified TeamCode, so the
real `ShotPlanner` is under test. Trades away throughput: physics runs at 1 kHz in real time through
the Driver Station, so an exhaustive pose sweep is unaffordable. Requires engine work: a turret role,
a second launcher and hood pair, and extracting `Limelight3A` from `RobotHardware`.

**B. Offline ballistics and geometry harness in this repo, no 3D simulator.** Sweeps millions of
poses in seconds against CELL geometry taken from `../Robot Hardware/BioBuzz Field.step`, scoring an
analytic rebound estimate, and emits drop-in tables. Trades away the actual question: an analytic
model cannot represent a ball skipping off the roof lip into the back wall and out, nor shot four
landing on the pile that shots one to three built. Multi-contact and stacking are rigid-body
behavior.

**C. Hybrid: offline filter, simulator adjudicates.** Prune analytically, confirm with physics, pin
with the real robot.

**Chosen: a variant of C, built inside the fork (owner's call).** The owner elected to take an
existing simulator and build on it. Recon then removed A's throughput objection: the simulator's own
test suite (`HiveTipTest`, `GameElementsTest`, `DrivetrainPhysicsTest`) drives the engine headless
via `gradlew test`, with no browser and no Driver Station, so the engine is already usable as a
library and can run faster than real time. The analytic pre-filter and the physics sweep therefore
live in the same fork rather than in two codebases, and the pre-filter becomes an optimization of
the sweep rather than a separate deliverable.

## The design

### Base

Fork `Springphy-AI/ftc-sim` (MIT). Keep it as a sibling of this repo, not inside it, so the team
project stays clean and the fork can track upstream:

```
roboroar/
  BIOBUZZ_2026/        this repo, unchanged by the simulator
  ftc-sim/             the fork
  cad_robots/
    Robot.step         copied or linked from Robot Hardware/
    sim-profiles/
      biobuzz.json     the robot profile
```

### Engine changes to the fork

1. **Turret role.** Add a `turret` device role: a positional servo whose geared shaft angle rotates
   the launch direction, and the launcher exit position, about a vertical axis at a configurable
   point in the robot frame. This is the one genuinely new capability; the upstream engine fires
   along chassis heading. Model it from the real mechanism: 745 degrees of servo travel to the
   turret, clamped to +-105 degrees, slewing at 294 degrees per second.
2. **Second barrel.** Allow two independent `launcher` + `hood` pairs mounted at +-100 mm lateral
   from the turret axis, each with its own flywheel and hood servo, both carried by the turret.
3. **Configurable launch efficiency** per launcher, rather than the fixed half-rim-speed constant,
   so 0.435 and 0.432 can be supplied and later corrected.
4. **Headless sweep runner.** A batch entry point that constructs the engine directly, places the
   robot at a pose, sets turret/hood/flywheel, fires, and records the outcome — bypassing the
   Driver Station. Follow the existing headless tests for how to instantiate the world.
5. **Outcome instrumentation.** Per shot, record: entered the CELL or not; first contact surface;
   number of contacts; position at rest; whether at rest inside the CELL; residual speed at first
   contact; entry angle; whether the HIVE tipped.

### Team-project change

Extract `Limelight3A` out of `RobotHardware` so that files constructing the hardware map are not
skipped at build time. The `useCameras` flag already exists; the remaining problem is the direct
import. Move Limelight access behind a small interface implemented in `LimelightStream` /
`DashboardLimelight`. This is defensible on the real robot independently of the simulator and is the
only change this design makes to the team project.

### The sweep

Two stages inside the fork.

**Stage 1, analytic prune.** For each pose and candidate `(hood, RPM)`, reject anything that cannot
reach, needs hood outside 55-80 degrees, needs turret beyond +-105 degrees, or whose straight-line
trajectory cannot pass the CELL aperture at that azimuth. Cheap, exhaustive, and it also directly
yields the simultaneous-fire locus, since `gap` is closed-form from the two barrel offsets.

**Stage 2, physics adjudication.** Run survivors through the engine and score by the settle outcome.
Volleys are **stateful**: balls persist, so shot four lands on the pile shots one to three built, and
NECTAR counts start from the three staged in the CELL. This was the owner's accepted proposal.

Stage 2 runs in two modes, and both are required. The anti-goal against diverging from the real
control stack is not satisfied by the first alone.

- **Characterization.** Turret, hood and flywheel are commanded directly, bypassing `ShotPlanner`.
  This maps the physics — what arrival conditions settle — without the solver's assumptions in the
  way, and is what the sweep spends its samples on.
- **Closed-loop validation.** A smaller pass runs the real OpModes and the real `ShotPlanner`, and
  checks that the robot's own solver actually commands the values characterization found. A gap here
  is a solver bug, which is the outcome we most expect to find.

Reliability is reported as **margin** — how far an arrival condition sits from the rebound boundary —
rather than a pass/fail rate against a fixed threshold. The bar is set by the owner once the data
shows how wide the band is.

Sweep axes: pose `(x, y, yaw)`, ball type, cumulative count, fire mode (sequential and simultaneous),
chassis velocity, and battery state.

### Outputs

1. An **aim band** per ball type: the arrival conditions that settle.
2. A **feasible-region map** of poses, expected to be an annulus around the HIVE clipped where hood
   travel runs out, rather than a cone.
3. A **hood-versus-azimuth correction** to add the missing dimension to the current range-only table.
4. The **simultaneous-fire locus**.
5. Generated tables in the shape `ShooterRed` and `RedShotMap` already consume.

### Calibration tie-back

**A labelled validation set already exists, and the simulator is fitted to it before any sweep is
trusted.** `Robot Hardware/ShotRoute/Adaptive-confirmed.csv` holds 73 graded real shots — 43 POLLEN,
30 NECTAR — each with pose (`x_in`, `y_in`, `heading_deg`, `range_in`), the exact commands
(`target_rpm`, `hood_deg`, `turret_deg`, `encoder_deg`), per-shot voltage (`volts_start`,
`volts_feed`, `volts_min`), flywheel droop and recovery (`rpm_before`, `rpm_min`, `recovery_ms`),
and an outcome label.

Outcome distribution: 34 HIT, 15 SHORT, 10 FAILED, 5 LONG, 5 BOUNCE, 4 LEFT. Drop the 10 FAILED rows
(feed and mechanical faults, not ballistics) and 63 rows remain as a fitting set.

This replaces the earlier plan of "pin the offset with a handful of new real shots". The two unknowns
— ball restitution and the absent backspin — become **fitted parameters**: choose them so the
simulator reproduces these 63 labels, then let the simulator extrapolate to poses the robot has never
shot from. That is a far stronger footing than seven hand-measured points.

Three things the set tells us before any simulation runs, each a hypothesis the harness must test:

- **Only four distinct poses** are represented: `(48,24,90)`, `(56,12,90)`, `(56,22,85)`,
  `(59,25,88)`. Coverage, not instrumentation, is the gap. Of the 14 planned stations in
  `Red-Drive-Stations.csv`, 12 are still marked `estimate` and only station 1 is `driver_trial`.
- **SHORT outranks LONG three to one** (15 against 5). That is a systematic under-speed, pointing at
  exit efficiency below the assumed 0.435 or at uncompensated voltage sag — not at random spread.
- **Four of the five BOUNCE results are the first ball of a volley.** The first POLLEN lands on the
  three staged NECTAR rather than on a POLLEN pile, and NECTAR is the bouncier surface. If that is
  the mechanism, it is directly reproducible in the stateful volley model and is a strong argument
  for the stateful design.

### Outcome taxonomy

The harness emits the grading vocabulary the team already uses on the field (`HANDOFF.md`, review
controls): **HIT, BOUNCE, LONG, SHORT, LEFT, RIGHT, STAYED IN BED, UNKNOWN**, plus FAILED for feed
faults. Using the existing labels rather than inventing new ones is what makes simulated and real
outcomes directly comparable, and it is what allows the fit above to be scored at all.

### Voltage axis

Bounded by observed data rather than guessed: `volts_start` runs about 11.6-12.1 V, `volts_min`
down to about 10.07 V, with elevated-test minima of 13.2-13.5 V off the floor. Sweep the band the
robot actually sees, roughly 10.0 to 12.2 V under load.

### Robot mass

Not recorded anywhere in the project. The CAD export (`Robot parts.csv`) carries bounding boxes and
triangle counts only, with no mass or material, and the simulator does not read CAD material
properties. Until it is weighed, infer it the way the upstream project fits a drivetrain: choose
`chassis.mass_kg` so simulated sprint speed, strafe speed and coasting deceleration match the
robot's measured behaviour, using the Pedro constants and the drive-current logs in
`Robot Hardware/ShotRoute/`. Record it in the design as inferred, and flag it as the leading
calibration unknown — it affects turret recoil between shots and the chassis contribution to moving
shots. A single scale reading in competition configuration retires this item.

## Implementation log

### Built

- Fork of `Springphy-AI/ftc-sim` at `../ftc-sim`, building on JDK 25 and Gradle 9.1. Upstream's
  `HiveTipTest` passes 12/12 headless before and after the engine changes below, so the BIOBUZZ HIVE
  calibration is intact and the changes are backward compatible.
- Robot profile `../cad_robots/sim-profiles/biobuzz-pollen.json` with the real device names from
  `RobotHardware` and `pedro/Constants`.
- Engine: a **turret role** (`turret_travel_deg`, `turret_zero_position`, `turret_limit_deg`,
  `turret_axis_x_m`/`_y_m`) that swings both the launch direction and the launcher's exit point about
  a vertical axis; and a per-flywheel **`launch_efficiency`**, replacing the hardcoded 0.5, so the
  measured 0.435 is what the simulator uses.
- Sweep harness `engine/src/test/java/ftcsim/SettleSweep.java`, tagged `experiment`, writing a CSV
  with the team's own outcome vocabulary plus entry angle, entry speed, entry position, apex height
  and resting position in CELL-local coordinates.

### Measured, replacing earlier derivations

| Quantity | Value |
|---|---|
| Hood servo to elevation | `elevation = 50 deg + 300 deg x (position - 0.50)`, clamped 15-80 |
| Hood positions covering the robot's 55-80 deg | **0.5167 to 0.6000 only** |
| Red audience CELL mouth, floor | world `(-0.324, -0.490, 1.359)` |
| Red audience CELL mouth, wall top | world `(-0.324, -0.393, 1.526)` |
| CELL in hive frame | along arm 0.2393-0.5451 m, half width 0.254, floor z -0.035, wall 0.1935, peak 0.3555, open end outer |
| Red HIVE pivot | `(-0.32375, 0, 1.1165)`, axis x, stops +-30 deg |
| Launcher exit | world `(-0.320, -1.255, 0.493)` from pose `(-0.32, -1.2, 90 deg)` |
| Exit speed check | 1994 rpm gave 3.26 m/s; `omega x 0.036 x 0.435` predicts 3.27 |

**The ball must climb about 0.866 m** from a 0.493 m exit to a 1.359 m mouth, and arrive descending
into an opening 0.306 m deep. Requiring the apex to clear the mouth sets a hard floor on exit speed,
`v sin(elev) >= sqrt(2 g x 0.866) = 4.12 m/s`, which at this robot's calibration is roughly 2 680 rpm
at 80 degrees, 2 810 at 70, 3 080 at 60 and 3 380 at 55. **The bottom of the 55-80 degree hood range
is therefore close to unusable against this target**, which is consistent with `POLLEN_HOOD` never
going below 67 degrees.

### Faults found and fixed, each of which produced plausible but wrong data

1. **Hood grid saturated.** The first grid, `{0.60 ... 1.00}`, was six identical 80-degree shots
   because of the mapping above. The sweep now parameterises by elevation and converts.
2. **Open-loop power, not RPM.** Sweeping power gave 1 485-2 500 rpm, below the whole usable band.
   The harness now holds a commanded RPM so rows line up with the team's RPM-indexed table.
3. **Stale results read as fresh.** A killed run left a Windows file lock; Gradle failed immediately
   and the previous run's CSV was still on disk. Caught only because its outcome column held a label
   the new classifier cannot emit. The harness now deletes the CSV before each run.
4. **Entry detected as a bare plane crossing.** The original test fired the moment the ball crossed
   the mouth's depth, including far below the floor on the way up, so every shot looked like it had
   entered. It is now a true aperture test: inbound depth crossing while within the mouth's half
   width and below its peak.
5. **Turret fired into its own stop.** With the turret role active the servo sits at position 0
   until commanded, and this robot's calibration maps that to +105 degrees, hard against the limit.
   That displaced the exit point and destabilised ODE4j into an assertion failure on every shot. The
   harness now commands the turret explicitly, which it needs for the azimuth sweep regardless.

### Results, head-on settle sweep (36 shots)

9 HIT, 26 LONG, 1 LEFT, **0 BOUNCE**. Raw data in
`doc/sim/settle-sweep-headon-2026-12-30.csv`.

- **The settling band.** Arriving balls come to rest at one of two discrete positions along the arm,
  0.2748 m and 0.3453-0.3497 m, separated by 0.073 m, which is one POLLEN diameter (0.071 m). They
  are the first two queue positions behind the three staged NECTAR. The target is therefore
  **0.27-0.35 m along the arm, 0.20-0.27 m inside the mouth**, and it is discrete, not continuous.
- **Nothing bounced out.** Every ball that passed the mouth stayed. All 26 misses cleared the mouth's
  height and failed the aperture. In the simulator the binding constraint is aperture geometry, not
  rebound. Two readings, with different fixes, and they are separated by fitting restitution against
  `Adaptive-confirmed.csv`: either the simulated CELL is too soft and swallows bounces a real one
  rejects, or a meaningful share of field BOUNCE grades are balls clipping the lip or outer wall and
  deflecting, never properly inside. The team's own distribution, 15 SHORT and 5 LONG against 5
  BOUNCE, leans toward the second.
- **The usable RPM window is under 400 wide.** At a 400 rpm grid step most poses arrive at exactly
  one value. This is a direct explanation for why the hand-measured pocket holds and the twelve
  stations still marked `estimate` in `Red-Drive-Stations.csv` do not: interpolation will not survive
  that sensitivity.

### Results, minimum-power solver (16 searches, all solved)

`MinPowerSolver` searches the flywheel axis for the lowest RPM that still arrives with at least
`MIN_MARGIN_M` of clearance to the mouth's edges, coarse scan then bisection to 25 rpm, seeded from
the closed-form drag-free solution so the search starts near the answer. Raw data in
`doc/sim/min-power-map-1d-2026-12-30.csv`.

| Robot y | Cheapest RPM | Hood | Entry speed | Margin |
|---|---|---|---|---|
| -1.00 m | 2775 | 74 deg | 0.48 m/s | 0.037 m |
| -1.20 m | 2850 | 70 deg | 0.73 m/s | 0.054 m |
| -1.40 m | 2925 | 66 deg | 1.45 m/s | 0.044 m |
| -1.60 m | 3094 | 66 deg | 0.59 m/s | 0.082 m |

- **Minimum RPM is U-shaped in hood angle**, so an optimum exists rather than a monotone preference:
  too flat costs speed to reach the mouth, too steep costs speed to cover the ground.
- **The optimal hood angle falls as range grows** (74, 70, 66, 66 degrees), the same direction
  `POLLEN_HOOD` runs (81 down to 67). The simulator reproducing that structure from physics, without
  being shown the table, is the strongest validation signal so far for the whole setup.
- **Entry speeds at minimum power are 0.35-1.6 m/s** - the ball arrives nearly dead, which is the
  condition the project exists to find.
- **Least power and most tolerant are different operating points.** At y = -1.00 the cheapest shot
  clears the mouth edges by 0.037 m, while 66 degrees buys 0.078 m for 430 more rpm; at y = -1.60,
  78 degrees buys 0.146 m for 712 more rpm. Against a sub-400 rpm window, the cheapest shot is
  fragile. The objective should be minimum power **subject to a margin floor**, not raw minimum.
  `MIN_MARGIN_M` is that knob and is currently 0.02 m; the margin per row is recorded so a floor can
  be applied after the fact without re-solving.
- **The resting point is highly repeatable**: 0.347 m along the arm and 0.050 m off centre in 14 of
  16 solutions, independent of range and hood angle.

### Known gaps

- The stock engine carries one launcher, hood and feeder, so the NECTAR barrel and simultaneous fire
  still need the dual-barrel engine change.
- `feeder` is accepted only on a servo, so the real `conveyorMot` is stood in for by a synthetic CR
  servo. Settle geometry is unaffected; volley cadence is not yet the real conveyor's.
- Chassis mass is still the 13.0 kg placeholder, not fitted and not weighed.

## What is left to the builder

- Pose grid resolution, and the sampling strategy for the velocity and battery axes. The full cross
  product is astronomically large; the builder should choose a scheme that spends samples where the
  boundary is, not uniformly.
- The analytic rebound estimate used in stage 1. It only has to be conservative — it must not reject
  anything the physics would have accepted.
- Representation and storage of sweep results, and how generated tables are reviewed before they
  reach robot code.
- How the fork tracks upstream.
- Whether stage 1 and stage 2 share a pose enumerator or are separately driven.
