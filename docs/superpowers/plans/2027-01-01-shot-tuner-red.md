# Shot Tuner RED Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A one-controller OpMode that walks twelve fixed poses, grades every ball where it crosses the plane in front of the HIVE, corrects the shot immediately, and records each shot to the robot's existing run log.

**Architecture:** All arithmetic lives in `ShotTuneModel`, an SDK-free class with no imports, so it runs on the desktop under `java -ea` like `FeedProgressGuard`. `ShotTunerRed` is a thin OpMode shell that reads the gamepad, drives the stage machine, and calls the model. `MechController` gains one passthrough line.

**Tech Stack:** Java 8, FTC SDK 12.0.0. No test framework — desktop tests are `public static void main` with `assert`, per the 21 existing tests in `TeamCode/src/test/java/.../robot/`.

**Spec:** `docs/superpowers/specs/2026-12-31-shot-tuner-design.md`

## Global Constraints

- **`ShotTuneModel` has zero imports.** `PreparedTurretAim`, `CellShotTable` and `ShotLoadTravel` all transitively reach `RobotHardware` and so cannot compile on the desktop; their tests are dead weight. The model must not reference any SDK type, any `robot` class that does, or `java.io`.
- **Grading frame:** the vertical plane immediately in front of the HIVE mouth.
- **`STEP_MM = 100`**, halved to 50 permanently once a pose has scored.
- **Voltage bands:** ratio `>= 0.98` full correction; `0.95` to `0.98` correct on residual after subtracting the speed-attributable drop; `< 0.95` no correction.
- **Correction mapping:** left/right moves turret only; high/low moves rpm only; **hood is never moved by a grade.**
- **Offsets keyed by** range rounded to 2 in and turret rounded to 15 deg — not by pose index.
- **Everything on gamepad 1.**
- Do **not** commit. Do **not** modify `POLLEN_V`, `POLLEN_HOOD`, or any live table.

## Review Focus

1. **`rpmHit` absent for a ball** (no `LAUNCH_SPEED` recorded yet) — ratio is undefined; must not divide by zero or silently classify as 0% and suppress every correction. Test in Task 2.
2. **Confirm with no directional call and `scored=false`** — nothing to correct, but the row must still be logged. Test in Task 3.
3. **Range outside 15–46** (operator drove off the pose) — the solver returns invalid; a correction must not be applied against a NaN or clamped range. Test in Task 1.
4. **Same direction called twice** (`low`, `low`) — the spec says a third call replaces the oldest but is silent on a repeat. Settled as: a repeat is idempotent, not cumulative; pressing `low` twice is the same as once. Test in Task 3.
5. **Two poses in one offset bucket** — poses 3 and 9 both land in `(34, +30)`. This is intended: same range and turret at different headings *should* share a correction, and disagreement there falsifies the keying. Must not throw or double-apply. Test in Task 3.

---

### Task 1: `ShotTuneModel` — poses and sensitivities

**Files:**
- Create: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/ShotTuneModel.java`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/robot/ShotTuneModelTest.java`

**Interfaces:**
- Consumes: nothing.
- Produces:
  - `static final class Pose { final int index; final double x, y, headingDeg, rangeIn, turretDeg, hoodDeg; final boolean inPocket; }`
  - `static final Pose[] POSES` — 12 entries, index 1..12 in field order
  - `static double mmPerRpm(double rangeIn)` — mm of arrival height per 1 rpm
  - `static double mmPerDegTurret(double rangeIn)` — mm of arrival lateral per 1 deg
  - `static boolean rangeUsable(double rangeIn)` — false when NaN or outside 15–46

- [ ] **Step 1: Write the failing test**

```java
public final class ShotTuneModelTest {
    public static void main(String[] args) {
        assert ShotTuneModel.POSES.length == 12;
        assert ShotTuneModel.POSES[0].x == 48 && ShotTuneModel.POSES[0].y == 24
                && ShotTuneModel.POSES[0].headingDeg == 90;
        // span covers nearly the whole 15-46 table
        double lo = 99, hi = 0;
        for (ShotTuneModel.Pose p : ShotTuneModel.POSES) {
            lo = Math.min(lo, p.rangeIn); hi = Math.max(hi, p.rangeIn);
            assert ShotTuneModel.rangeUsable(p.rangeIn) : "pose off table: " + p.index;
            assert Math.abs(p.turretDeg) <= 105 : "turret limit: " + p.index;
            assert p.index == indexOf(p);
        }
        assert lo < 17.0 && hi > 43.0 : "span " + lo + "-" + hi;

        // sensitivities: table anchors exactly, interior interpolates monotonically
        assert close(ShotTuneModel.mmPerRpm(30) * 50, 45);
        assert close(ShotTuneModel.mmPerRpm(42) * 50, 64);
        assert ShotTuneModel.mmPerRpm(36) > ShotTuneModel.mmPerRpm(30);
        assert close(ShotTuneModel.mmPerDegTurret(24), 11);
        assert close(ShotTuneModel.mmPerDegTurret(42), 19);
        // outside the anchor span it clamps rather than extrapolating to nonsense
        assert ShotTuneModel.mmPerRpm(16) == ShotTuneModel.mmPerRpm(24);
        assert ShotTuneModel.mmPerRpm(46) == ShotTuneModel.mmPerRpm(42);

        // Review Focus 3: an off-table range is rejected, not clamped into use
        assert !ShotTuneModel.rangeUsable(Double.NaN);
        assert !ShotTuneModel.rangeUsable(12.0);
        assert !ShotTuneModel.rangeUsable(50.0);
        assert ShotTuneModel.rangeUsable(29.6);
        System.out.println("ShotTuneModelTest OK");
    }
    private static boolean close(double a, double b) { return Math.abs(a - b) < 0.5; }
    private static int indexOf(ShotTuneModel.Pose p) {
        for (int i = 0; i < ShotTuneModel.POSES.length; i++)
            if (ShotTuneModel.POSES[i] == p) return i + 1;
        return -1;
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
JDK="/c/Program Files/Android/Android Studio/jbr/bin"
OUT="$TMPDIR/tc"; rm -rf "$OUT"; mkdir -p "$OUT"
"$JDK/javac" -nowarn -d "$OUT" -sourcepath "TeamCode/src/main/java;TeamCode/src/test/java" \
  TeamCode/src/test/java/org/firstinspires/ftc/teamcode/robot/ShotTuneModelTest.java
```
Expected: FAIL — `cannot find symbol: class ShotTuneModel`.
Note the `;` sourcepath separator; `:` silently fails to resolve on Windows.

- [ ] **Step 3: Implement the pose table and sensitivities in `ShotTuneModel.java`**

Package `org.firstinspires.ftc.teamcode.robot`, `final class ShotTuneModel`, **no imports**.

Pose table, verbatim — range/turret/hood are the solver's own output for each pose and must not be recomputed:

| idx | x | y | hdg | range | turret | hood | pocket |
|---|---|---|---|---|---|---|---|
| 1 | 48 | 24 | 90 | 29.6 | -14.6 | 73.4 | in |
| 2 | 60 | 24 | 90 | 29.0 | +9.5 | 74.0 | in |
| 3 | 72 | 24 | 90 | 33.2 | +30.7 | 72.0 | in |
| 4 | 54 | 30 | 90 | 22.7 | -3.4 | 77.0 | in |
| 5 | 66 | 18 | 90 | 36.2 | +17.4 | 71.0 | in |
| 6 | 48 | 24 | 60 | 31.7 | +19.3 | 73.0 | out |
| 7 | 60 | 24 | 120 | 27.3 | -25.5 | 74.7 | out |
| 8 | 42 | 20 | 75 | 36.0 | -5.4 | 71.0 | out |
| 9 | 78 | 26 | 105 | 33.7 | +25.4 | 72.0 | out |
| 10 | 60 | 14 | 90 | 38.9 | +7.0 | 70.0 | out |
| 11 | 56 | 36 | 90 | 16.8 | +2.5 | 80.0 | out |
| 12 | 40 | 12 | 90 | 43.4 | -20.9 | 68.0 | out |

Sensitivity anchors at 24/30/36/42 in: rpm `{29, 45, 47, 64}` mm per 50 rpm; turret `{11, 13, 16, 19}` mm per deg. Linear between anchors, clamped flat outside.

`rangeUsable` rejects NaN first, then anything outside `[15, 46]`.

- [ ] **Step 4: Run test to verify it passes**

```bash
"$JDK/javac" -nowarn -d "$OUT" -sourcepath "TeamCode/src/main/java;TeamCode/src/test/java" \
  TeamCode/src/test/java/org/firstinspires/ftc/teamcode/robot/ShotTuneModelTest.java
"$JDK/java" -ea -cp "$OUT" org.firstinspires.ftc.teamcode.robot.ShotTuneModelTest
```
Expected: `ShotTuneModelTest OK`

- [ ] **Step 5: Do not commit** (user instruction: no commits on this branch)

---

### Task 2: Voltage attribution

**Files:**
- Modify: `ShotTuneModel.java`
- Test: `ShotTuneModelTest.java`

**Interfaces:**
- Consumes: Task 1's `mmPerRpm`.
- Produces:
  - `enum Band { CLEAN, PARTIAL, BATTERY }`
  - `static Band band(double rpmCmd, double rpmHit)` — `CLEAN` when `rpmHit` is unknown
  - `static double attributableMm(double rangeIn, double rpmCmd, double rpmHit)` — signed; negative means the slow wheel dropped the ball

- [ ] **Step 1: Write the failing test** — append to `main`:

```java
// a 4% shortfall at 30 in explains roughly a whole "way too low" call
assert ShotTuneModel.attributableMm(30, 3000, 2880) < -80;
assert ShotTuneModel.attributableMm(30, 3000, 2880) > -140;
// at 42 in the same shortfall costs more
assert ShotTuneModel.attributableMm(42, 3000, 2880)
     < ShotTuneModel.attributableMm(30, 3000, 2880);
// an on-target wheel explains nothing
assert Math.abs(ShotTuneModel.attributableMm(30, 3000, 3000)) < 1e-9;
// an overspeeding wheel lifts the ball
assert ShotTuneModel.attributableMm(30, 3000, 3100) > 0;

assert ShotTuneModel.band(3000, 2990) == ShotTuneModel.Band.CLEAN;
assert ShotTuneModel.band(3000, 2940) == ShotTuneModel.Band.PARTIAL;
assert ShotTuneModel.band(3000, 2800) == ShotTuneModel.Band.BATTERY;
// boundaries land on the documented side
assert ShotTuneModel.band(3000, 2940) == ShotTuneModel.Band.PARTIAL;   // exactly 0.98
assert ShotTuneModel.band(3000, 2850) == ShotTuneModel.Band.BATTERY;   // exactly 0.95

// Review Focus 1: no LAUNCH_SPEED yet for this ball must not mean "0% -> BATTERY forever"
assert ShotTuneModel.band(3000, 0)   == ShotTuneModel.Band.CLEAN;
assert ShotTuneModel.band(3000, Double.NaN) == ShotTuneModel.Band.CLEAN;
assert ShotTuneModel.attributableMm(30, 3000, 0) == 0;
assert ShotTuneModel.band(0, 2900)   == ShotTuneModel.Band.CLEAN;      // no command either
```

- [ ] **Step 2: Run to verify it fails** — same commands as Task 1. Expected: `cannot find symbol: Band`.

- [ ] **Step 3: Implement `band` and `attributableMm`**

`attributableMm` = `(rpmHit - rpmCmd) * mmPerRpm(rangeIn)`, returning 0 when either rpm is unusable.

"Unusable" means NaN or not greater than zero, for both arguments. A missing `rpmHit` is the absence of evidence, so it maps to `CLEAN`, never `BATTERY` — the opposite choice would freeze every correction the first time a reading is dropped.

Band thresholds on `rpmHit / rpmCmd`: `>= 0.98` CLEAN, `>= 0.95` PARTIAL, else BATTERY.

- [ ] **Step 4: Run to verify it passes.** Expected: `ShotTuneModelTest OK`

- [ ] **Step 5: Do not commit**

---

### Task 3: Corrections, offset store, step halving

**Files:**
- Modify: `ShotTuneModel.java`
- Test: `ShotTuneModelTest.java`

**Interfaces:**
- Consumes: Tasks 1 and 2.
- Produces:
  - `enum Vert { NONE, HIGH, LOW }`, `enum Horiz { NONE, LEFT, RIGHT }`
  - `static final class Offset { double turretDeg, rpm; }`
  - `Offset offsetFor(double rangeIn, double turretDeg)` — creates the bucket on first use
  - `static long bucket(double rangeIn, double turretDeg)` — range to nearest 2 in, turret to nearest 15 deg
  - `void grade(double rangeIn, double turretDeg, double rpmCmd, double rpmHit, Vert v, Horiz h, boolean scored)`
  - `double stepMm(double rangeIn, double turretDeg)` — 100, or 50 once that bucket has scored

- [ ] **Step 1: Write the failing test** — append to `main`:

```java
ShotTuneModel m = new ShotTuneModel();
double R = 30, T = -14.6;

// lateral grade moves turret only
m.grade(R, T, 3000, 3000, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.LEFT, false);
assert m.offsetFor(R, T).rpm == 0;
assert m.offsetFor(R, T).turretDeg < 0 : "left must steer negative";
double afterLeft = m.offsetFor(R, T).turretDeg;
assert Math.abs(afterLeft) > 5 && Math.abs(afterLeft) < 12;   // 100mm / 13mm-per-deg

// vertical grade moves rpm only, and in the right direction
m.grade(R, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert m.offsetFor(R, T).turretDeg == afterLeft : "low must not touch turret";
assert m.offsetFor(R, T).rpm > 90 && m.offsetFor(R, T).rpm < 130;  // 100mm / 45mm-per-50rpm

// Review Focus 4: repeating the same call is idempotent, not cumulative
ShotTuneModel rep = new ShotTuneModel();
rep.grade(R, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
double once = rep.offsetFor(R, T).rpm;
rep.grade(R, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert rep.offsetFor(R, T).rpm > once : "a second miss still corrects";

// BATTERY band applies nothing at all
ShotTuneModel bat = new ShotTuneModel();
bat.grade(R, T, 3000, 2800, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert bat.offsetFor(R, T).rpm == 0 && bat.offsetFor(R, T).turretDeg == 0;

// PARTIAL corrects only the residual: the wheel already explains most of the drop
ShotTuneModel par = new ShotTuneModel();
par.grade(R, T, 3000, 2940, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert par.offsetFor(R, T).rpm < once : "speed shortfall must absorb part of the call";
assert par.offsetFor(R, T).rpm >= 0;
// but a PARTIAL lateral call is untouched - speed does not move a ball sideways
ShotTuneModel lat = new ShotTuneModel();
lat.grade(R, T, 3000, 2940, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.LEFT, false);
assert Math.abs(lat.offsetFor(R, T).turretDeg - afterLeft) < 1e-9;

// Review Focus 2: confirming with no call and no score changes nothing, and does not throw
ShotTuneModel nil = new ShotTuneModel();
nil.grade(R, T, 3000, 3000, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, false);
assert nil.offsetFor(R, T).rpm == 0 && nil.offsetFor(R, T).turretDeg == 0;

// step halves once the bucket has scored, and stays halved
ShotTuneModel st = new ShotTuneModel();
assert st.stepMm(R, T) == 100;
st.grade(R, T, 3000, 3000, ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, true);
assert st.stepMm(R, T) == 50;
st.grade(R, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert st.stepMm(R, T) == 50 : "halving is permanent";

// keying: offsets follow range and turret, not pose identity
assert ShotTuneModel.bucket(29.6, -14.6) != ShotTuneModel.bucket(29.0, 9.5);   // poses 1,2
// Review Focus 5: poses 3 and 9 intentionally share a bucket
assert ShotTuneModel.bucket(33.2, 30.7) == ShotTuneModel.bucket(33.7, 25.4);
ShotTuneModel sh = new ShotTuneModel();
sh.grade(33.2, 30.7, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert sh.offsetFor(33.7, 25.4).rpm > 0 : "pose 9 must inherit pose 3's correction";

// Review Focus 3: an off-table range is ignored rather than bucketed
ShotTuneModel off = new ShotTuneModel();
off.grade(Double.NaN, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
off.grade(50.0, T, 3000, 3000, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE, false);
assert off.offsetFor(R, T).rpm == 0;
```

- [ ] **Step 2: Run to verify it fails.** Expected: `cannot find symbol: Vert`.

- [ ] **Step 3: Implement the offset store and `grade`**

`bucket` packs the two rounded keys into one `long` so offsets can live in a plain array-backed map without `java.util` imports — a fixed-capacity parallel-array store of 32 entries is sufficient for 12 poses and keeps the class import-free.

`grade` returns early when `!rangeUsable(rangeIn)` or when the band is `BATTERY`. Otherwise:
- lateral: `turretDeg += sign * stepMm / mmPerDegTurret(range)`, where LEFT steers negative.
- vertical: take `callMm = stepMm` signed by the call (LOW positive, meaning "needs more height"), subtract the speed-attributable drop when the band is `PARTIAL` (`callMm += attributableMm`, which is negative for a slow wheel and so shrinks the call), clamp at zero so the residual never reverses the sign of the operator's call, then `rpm += residualMm / mmPerRpm(range)`.
- `scored` latches the bucket's halved step.

- [ ] **Step 4: Run to verify it passes.** Expected: `ShotTuneModelTest OK`

- [ ] **Step 5: Do not commit**

---

### Task 4: The `SHOT` log line

**Files:**
- Modify: `ShotTuneModel.java` (formatter), `robot/MechController.java:168` (passthrough)
- Test: `ShotTuneModelTest.java`

**Interfaces:**
- Produces:
  - `static String shotLine(int pose, double x, double y, double hdg, double range, String ball, int idx, double turret, double hood, double rpm, Offset off, Vert v, Horiz h, boolean scored, double volts, double rpmHit)`
  - `MechController.logShot(String message)`

- [ ] **Step 1: Write the failing test** — append to `main`:

```java
ShotTuneModel.Offset o = new ShotTuneModel.Offset();
o.turretDeg = -2.0; o.rpm = 110;
String line = ShotTuneModel.shotLine(1, 48.2, 23.7, 90.4, 29.6, "POLLEN", 3,
        -14.6, 73.4, 3041, o, ShotTuneModel.Vert.LOW, ShotTuneModel.Horiz.NONE,
        false, 11.74, 2914);
assert line.startsWith("pose=1 ") : line;
for (String key : new String[]{"x=48.2","y=23.7","hdg=90.4","range=29.6","ball=POLLEN",
        "idx=3","turret=-14.6","hood=73.4","rpm=3041","toff=-2.0","roff=110",
        "gv=low","gh=none","in=false","volts=11.74","hit=2914"})
    assert line.contains(key) : "missing " + key + " in " + line;
assert !line.contains("ratio=") : "derived fields must not be logged";
assert !line.contains("suspect") : "derived fields must not be logged";
assert line.indexOf('\n') < 0 && line.indexOf(',') < 0 : "one line, key=value only";
// a ball with no speed reading still logs, with the absence visible
assert ShotTuneModel.shotLine(1, 48, 24, 90, 29.6, "POLLEN", 1, 0, 73, 3041, o,
        ShotTuneModel.Vert.NONE, ShotTuneModel.Horiz.NONE, true, 12.1, 0).contains("hit=0");
```

- [ ] **Step 2: Run to verify it fails.** Expected: `cannot find symbol: shotLine`.

- [ ] **Step 3: Implement `shotLine`, and add the passthrough**

`shotLine` formats with `String.format` using `java.util.Locale.US` — this is the one import the class needs; add it and nothing else. One decimal for poses/angles/hood, none for rpm, two for volts. Grades lower-cased.

In `MechController`, directly below `logSeek` at line 168:

```java
public void logShot(String message) { benchLog.event("SHOT " + message); }
```

- [ ] **Step 4: Run to verify it passes.** Expected: `ShotTuneModelTest OK`

- [ ] **Step 5: Do not commit**

---

### Task 5: `ShotTunerRed` OpMode

**Files:**
- Create: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/ShotTunerRed.java`

**Interfaces:**
- Consumes: all of `ShotTuneModel`; `MechController.logShot`, `startRunLog`, `useAdaptivePracticeTuning`, `lastLaunchRatio`, and the existing intake/shoot entry points `CellShotPracticeRed` uses.
- Produces: an `@TeleOp(name = "Shot Tuner RED", group = "tuning")` OpMode.

- [ ] **Step 1: Read how `CellShotPracticeRed` starts the robot and fires a lane**

Read its `init`/`loop` and the `MechController` calls it makes to load and shoot a lane. Reuse those exact calls; the design forbids reinventing the intake and indexer sequence. Do not copy its trial modes, CSV browsing, or seed loading.

- [ ] **Step 2: Implement the stage machine**

Four stages per pose in order: 1 NECTAR, 3 NECTAR, 1 POLLEN, 4 POLLEN. Within a stage, one grade per ball. State is `POSITION -> LOAD -> SHOOT -> GRADE`, returning to `SHOOT` while balls remain, then to `LOAD` for the next stage.

`init` calls `startRunLog("ShotTuner")` and `useAdaptivePracticeTuning()`, matching `TeleopBase`'s guarded call — catch `IllegalArgumentException` and `IllegalStateException`, surface the failure in telemetry, and continue.

Gamepad 1 only, per the design's table: A shoot, X load, d-pad grade, Y scored, B not scored, RB confirm, LB undo, Start next pose, Back re-shoot. Edge-detect every button.

On confirm: read `lastLaunchRatio`-derived `rpmHit` and the battery voltage, call `model.grade(...)`, then `mech.logShot(ShotTuneModel.shotLine(...))`.

Turret and rpm offsets from `model.offsetFor(...)` are added to the solver's answer before commanding. Hood is commanded unmodified.

- [ ] **Step 3: Telemetry**

Target pose and the live pose beside it; current stage and ball index; commanded turret/hood/rpm with the offsets shown separately; the pending grade; battery voltage; and for the last shot the band with its arithmetic, e.g. `ball 3  2914/3041 = 95.8% -> 117 mm of the 'low' is the pack`.

Being off the target pose warns but does not block shooting — the true pose is logged either way.

- [ ] **Step 4: Verify it compiles**

```bash
./gradlew :TeamCode:compileDebugJavaWithJavac
```
Expected: BUILD SUCCESSFUL. Desktop tests cannot cover this file; it is SDK-coupled by construction.

- [ ] **Step 5: Do not commit.** Report to the user that it is ready to deploy by ADB.

---

## Self-Review

**Spec coverage.** Twelve poses → Task 1. Four-stage sequence and per-ball grading → Task 5. Grading-to-correction mapping, hood untouched → Task 3. Voltage attribution and the three bands → Tasks 2 and 3. Step halving for window width → Task 3. Range/turret keying → Task 3. Run-log line and the `logShot` passthrough → Task 4. One controller, manual positioning, reused intake → Task 5. The noise-extraction section needs no task: it is offline analysis of the log this plan produces.

**Not covered, deliberately:** persistence of offsets across a power cycle, and whether a stage auto-advances on a good grade. Both were left to the builder by the design; both default to the simpler choice (in-memory, always wait for the button).

**Types.** `Offset` is mutable and returned by reference from `offsetFor` so `grade` and the caller see one object — the test relies on this. `Vert`/`Horiz`/`Band` are used with the same spellings in Tasks 2, 3 and 4. `bucket` returns `long` in both its definition and its test.

**Review Focus coverage.** 1 → Task 2 (`band(3000, 0)`, `band(3000, NaN)`). 2 → Task 3 (`nil`). 3 → Tasks 1 and 3 (`rangeUsable`, `off`). 4 → Task 3 (`rep`). 5 → Task 3 (`sh`).

**Proportion.** Five tasks against a 330-line spec. The code blocks are tests and the pose table; no function body is transcribed.
