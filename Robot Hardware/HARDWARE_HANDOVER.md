# BIOBUZZ 30449 — hardware and code handover

Written 20 Dec 2026. Every number below was read out of `D:\Claude\Robo\Code\` on
that date, not from memory or from an older document. Where the code and an
older note disagree, **the code wins** and this document follows the code.

Companion documents, all in `D:\Claude\Robo\`:

| File | What it is |
|---|---|
| `DRIVER_CARD.md` | gamepad bindings, shooting poses, auto start poses |
| `COMPETITION.md` | the pre-match checklist |
| `HANDOFF.md` | chronological log, Nov 2026 — history, partly stale |
| this file | the current hardware and code state |

---

# PART 1 — HARDWARE

## 1.1 Control system

REV Control Hub + REV Expansion Hub. Both set to
`LynxModule.BulkCachingMode.AUTO` in `RobotHardware`.

`AUTO`, not `MANUAL`, is deliberate: `RobotSetup` reads encoders without going
through `MechController`, and under `MANUAL` nothing would ever clear the cache
for it. `MechController.update()` still calls `robot.clearBulkCache()` once at
the top of every loop so the whole sample shares one timestamp — rate is a
derivative, and drift between the two hubs is the noise floor.

**I2C is not covered by bulk caching.** The six colour sensors are a real round
trip every time you read them.

## 1.2 Sourcing

**Every motor and every servo on this robot is goBILDA.** Two servo types are
in use, both 5-turn (1800°):

| | Servo |
|---|---|
| **5-turn torque** | `turretRot` |
| **5-turn speed** | `flowerIntake` |

The remaining five servo models are not recorded — see §1.12, which gives each
one's travel as the code declares it.

goBILDA Yellow Jacket motors carry **28 ticks per revolution at the motor
shaft**, so encoder CPR = 28 × gear ratio. That single fact resolves several
numbers below.

## 1.3 Port map

Ports are as labelled in `RobotHardware.java` and `Constants.java`. I checked
every bus for collisions: **none.** Four motors per hub, servos and I2C all
distinct.

### Motors

| Name | Port | Type | Direction | Mode | Zero power |
|---|---|---|---|---|---|
| `nectarShootingMot` | **C0** | DcMotorEx | FORWARD | RUN_USING_ENCODER | FLOAT |
| `RFMot` | **C1** | drivetrain | FORWARD | — | brake |
| `RBMot` | **C2** | drivetrain | FORWARD | — | brake |
| `conveyorMot` | **C3** | DcMotor | REVERSE | RUN_USING_ENCODER | BRAKE |
| `pollenShootingMot` | **E0** | DcMotorEx | FORWARD | RUN_USING_ENCODER | FLOAT |
| `LBMot` | **E1** | drivetrain | REVERSE | — | brake |
| `LFMot` | **E2** | drivetrain | REVERSE | — | brake |
| `intakeMot` | **E3** | DcMotor | FORWARD | RUN_WITHOUT_ENCODER | BRAKE |

`CONVEYOR_DIR = REVERSE` is belt-forward and is a named constant, not a literal.

### Servos

| Name | Port | PWM widened to 500–2500 |
|---|---|---|
| `hoodPollen` | servo **C0** | yes |
| `conveyorPollen` | servo **C2** | no |
| `turretRot` | servo **C4** | yes |
| `gatePollen` | servo **C5** | yes |
| `conveyorNectar` | servo **E0** | no |
| `flowerIntake` | servo **E2** | no |
| `hoodNectar` | servo **E5** | yes |

Only the four widened servos get the extended PWM range. The two conveyor bed
servos and the flower servo run the stock range.

### I2C and digital

| Name | Bus | Device |
|---|---|---|
| `imu` | I2C **C0** | internal hub IMU |
| `pinpoint` | I2C **C1** | goBILDA Pinpoint |
| `sensorPollenR` | I2C **C2** | RevColorSensorV3 |
| `sensorPollenL` | I2C **C3** | RevColorSensorV3 |
| `sensorIntakeR` | I2C **E0** | RevColorSensorV3 |
| `sensorIntakeL` | I2C **E1** | RevColorSensorV3 |
| `sensorNectarR` | I2C **E2** | RevColorSensorV3 |
| `sensorNectarL` | I2C **E3** | RevColorSensorV3 |
| `magneticLimitSwitch` | digital **C0** | turret home switch — **unreliable, see 2.6** |

### USB

| Name | Port |
|---|---|
| `Webcam 1` (Logitech C270) | USB 2 |
| `limeLight` (Limelight 3A) | USB 3 |

## 1.4 Drivetrain and odometry

Mecanum, PedroPathing 3.0.2, Pinpoint localiser. From `Constants.java`:

```
pod type      goBILDA_4_BAR_POD
xPodOffset    6.6407480315 * 2  =  13.281 in
yPodOffset    7.467519685  * 2  =  14.935 in
xPodDirection REVERSED
yPodDirection FORWARD
units         inches
```

The `*2` on both offsets is a **correction for a pod scale that was measured
wrong** — see the last section of `COMPETITION.md`. Do not "simplify" it away.

Foresight tuning, measured:

| Quantity | Value |
|---|---|
| max forward velocity | 46.863 in/s |
| max strafe velocity | 25.908 in/s |
| natural forward decel | 48.732 in/s² |
| natural strafe decel | 99.099 in/s² |
| heading feedback | P 4.9 |
| forward translational | P 1.111 under 2.5 in, P 3.008 over |
| strafe translational | P 1.0 under 2.5 in, **P 2.9** over |

⚠ The lateral gains (1.0 / 2.9) are close to the forward ones but were not
re-fitted after the pod-scale correction. Treat strafe-heavy paths with
suspicion.

## 1.5 Shooter

Two independent flywheels, one per ball type. **Both FORWARD.**

| Constant | Value |
|---|---|
| `SHOOTER_TICKS_PER_REV` | 28.0 (bare motor encoder) |
| `SHOOTER_MAX_TICKS_PER_SEC` | 3040.0 → 6514 rpm |
| `SHOOTER_WHEEL_DIA_M` | 0.072 m |
| `SHOOTER_KP / KI / KD / KF` | 1.53 / 0.15 / 0.0 / 14.08 |
| `SHOOTER_EFF_POLLEN` | **0.435** |
| `SHOOTER_EFF_NECTAR` | **0.432** |
| `SHOOTER_READY_TOLERANCE` | 0.95 of target |
| zero-power behaviour | FLOAT (coast, never brake a flywheel) |

Conversions live in `RobotHardware`:

```
ticks/s = rpm * 28 / 60
rpm     = ticks/s * 60 / 28
```

**Efficiency is the single most important shooting number.** It is the fraction
of wheel surface speed the ball actually takes:

```
rpm = 60 * v / (pi * 0.072 * eff)
```

rpm is inversely proportional to `eff`, so **lower eff → higher commanded rpm →
the ball flies further**. At eff 0.435 and ~2880 rpm, a 0.005 change is ≈ 33 rpm
and ≈ 2 % of carry. The comment in the code notes the pollen value is the
*streaming* figure and that hand-feeding one ball in step 29 reads higher — the
two are not the same measurement, so do not average them.

## 1.6 Hoods

Two independent hoods, geared differently, driven by widened servos.

| Quantity | Pollen | Nectar |
|---|---|---|
| gear ratio | 158/20 = 7.90 | 176/19 = 9.263 |
| servo travel | 1800° | 1800° |
| position per hood degree | 0.004389 | 0.005146 |
| position at 55° | 0.4579 | 0.5728 |
| mechanical stop position | 0.3460 | 0.7040 |
| direction sign | **−1** | **+1** |
| usable range | 55–80° | 55–80° |

Both hoods bottom out at exactly 80° (measured 6 Dec), and the "position at 55°"
figures are **back-solved from that stop**, not measured independently. If you
re-measure the stop you must re-solve both.

`HOOD_LASH_DEG = 0.5` is added to every commanded angle before conversion —
one-directional backlash take-up. `HOOD_INIT_DEG = 80.0`, so both hoods park at
the stop.

The two signs being opposite is correct — the hoods are mirrored on the robot.
If someone "fixes" one sign to match the other, both hoods will drive the wrong
way at once and it will look like a solver bug.

## 1.7 Turret

A 1800°-travel servo through a 2:1 reduction, with an 8192-tick through-bore
encoder for measurement only.

| Constant | Value | Note |
|---|---|---|
| `SERVO_TRAVEL_DEG` | 1800 | |
| `SERVO_PER_TURRET` | 2.0 | two servo degrees per turret degree |
| `TURRET_TRAVEL_DEG` | 745 | |
| `TURRET_LIMIT_DEG` | ±105 | software limit |
| `ENCODER_TICKS_PER_REV` | 8192 | |
| `SERVO_AT_ZERO` | **0.39335** | the stored zero — the single most important turret number |
| `SERVO_SIGN` | −1 | |
| `ENCODER_SIGN` | +1 | |
| `LASH_DEG` | 3.95 | `LASH_COMPENSATE = true` |
| `SERVO_MS_PER_TURRET_DEG` | 3.40 | drives the settle estimate |
| `SETTLE_BASE_MS` | 120 | |
| `ARRIVED_TOLERANCE_DEG` | 2.0 | |
| `SLIP_TOLERANCE_DEG` | 6.0 | encoder vs commanded |
| `CLOSED_LOOP` | **false** | open-loop servo; the encoder only reports |
| `ENCODER_COUPLED` | false | |
| `AUTO_SEARCH_ON_INIT` | **false** | |

**The turret encoder is read from `robot.intakeMot.getCurrentPosition()`.** The
through-bore encoder is wired into the intake motor's encoder port while that
port's motor output drives the intake. This is intentional and it works, but it
is the single most confusing line in the codebase. `intakeMot` is set
`RUN_WITHOUT_ENCODER` precisely so the SDK never tries to close a loop on an
encoder that is not measuring that motor.

**The magnetic limit switch is not trusted.** `AUTO_SEARCH_ON_INIT = false` and
every op mode instead calls `turret.zeroAtServoZero()`, which commands the servo
to `SERVO_AT_ZERO`, waits `ZERO_SETTLE_MS = 400` / `ZERO_SETTLE_TICKS = 3` for
it to arrive, and zeroes the encoder there. `isHomed()` goes true immediately;
`getMeasuredDeg()` stays NaN until the encoder settles.

## 1.8 Intake, conveyor and tunnels

One belt (`conveyorMot`) drives **both** tunnels at once. Each tunnel has its own
pitch because the balls differ in size.

| Constant | Value |
|---|---|
| `POLLEN_TUNNEL_CAPACITY` | **4** |
| `NECTAR_TUNNEL_CAPACITY` | **3** |
| `TICKS_PER_POLLEN_STORAGE` | 250 |
| `TICKS_PER_NECTAR_STORAGE` | 300 |
| `TICKS_INDEX_POLLEN / NECTAR / BOTH` | 250 / 300 / 300 |
| `TICKS_TO_SHOOT_POLLEN / NECTAR / BOTH` | 250 / 300 / 300 |
| `MAX_CONVEYOR_ROTATION` | 300 |
| `CONVEYOR_POWER` | 1.0 |
| `INTAKE_POWER` | 1.0 |
| `INDEX_BY_TICKS` | **true** — storage indexing uses the tick values |
| `FEED_BY_TICKS` | **false** — feeding uses `FEED_RUN_MS = 900` instead |
| `INDEX_RUN_MS` | 500 |
| `INDEX_TIMEOUT_MS` | 1500 |
| `REVERSE_INTAKE_TIME_MS` | 700 |

The three tick families are **not interchangeable** and each is live in a
different place. Traced through the whole folder:

| Family | What it means | Live? |
|---|---|---|
| `TICKS_PER_*_STORAGE` | belt travel for one storage index | **yes** — `INDEX_BY_TICKS = true` |
| `TICKS_INDEX_*` | belt travel for one feed | **no in the shot path** — `beginFeed` computes it, then `FEED_BY_TICKS = false` discards it and runs on `FEED_RUN_MS = 900`. Still used by the RobotSetup belt-test step. |
| `TICKS_TO_SHOOT_*` | belt travel **per ball leaving** | **yes, but not as a distance to run** — it is the denominator in `beltMovedEnough`, the gate that rejects a false exit dip when the belt did not actually move `DIP_MIN_BELT_FRAC` (0.60) of a ball's worth |

⚠ Tuning `TICKS_INDEX_*` expecting the volley to change does nothing while
`FEED_BY_TICKS = false`. Tuning `TICKS_TO_SHOOT_*` does **not** change feed
distance either — it changes how strict the shot counter is.

`countFlowByBeltTravel` is an alternative counter that also reads
`TICKS_TO_SHOOT_*`, but it is dead code while `COUNT_FLOW_BY_DIP = true`.

Where both tunnels advance together, the **slower pitch governs** — hence
`TICKS_INDEX_BOTH = 300`, the nectar value.

### Beds

Each tunnel has a servo-driven bed that drops to let a ball settle.

| | Engaged (up) | Disengaged (down) |
|---|---|---|
| `conveyorPollen` | 0.7800 | 0.5400 |
| `conveyorNectar` | 0.2700 | 0.4400 |

Note pollen drops **downward in position** and nectar **upward** — mirrored, same
as the hoods.

`BED_DROP_MS = 2000` is the normal drop. `SETTLE_PULSE_ENABLED` adds a longer
`SETTLE_DROP_MS = 3000` pulse as the 2nd-to-last and last ball of a tunnel are
counted: that bed alone drops, comes back up, then the belt runs one storage
pitch to seat the stack.

### Pollen gate

`gatePollen` keeps pollen out of the nectar tunnel.

| Constant | Value | Meaning |
|---|---|---|
| `pollenGatePosition` | 0.3100 | gated — held here all match |
| `pollenRestPosition` | 0.5267 | open |
| `pollenGateTimer` | 3000 ms | how long it stays open after an accepted nectar |
| `GATE_FORCE` | 0 | 0 = follow the sensed colour, 1 = hold gated, 2 = hold open |

`GATE_FORCE` is a **cell-shot-only override**. Step 29 sets it from the ball
knob and `csMechExit()` restores it. A match must leave it at 0.

## 1.9 Flower mechanism

| Constant | Value |
|---|---|
| `FLOWER_REST` | 0.0600 (scoop up, 0°) |
| `FLOWER_SCOOP` | 0.1640 (scoop down, 180°) |
| `FLOWER_TRAVEL_DEG` | 180 |
| `SCOOP_DITHER` | true, ±25° every 300 ms |
| `FLOWER_DEPLOY_IN` | 19.5 — range at which the scoop deploys |
| `FLOWER_INTAKE_IN` | 16.5 — range at which intake starts |
| `FLOWER_RETRACT_IN` | 20.0 — range at which it retracts |
| `FLOWER_COLLECT_IN` | 14.535 in (369.193 mm), in `RobotHardware` |
| `FLOWER_HOOD_DEG` | 75.3 |
| `FLOWER_POLLEN_RPM` | 1620.0 |
| `FLOWER_NECTAR_RPM` | 1618.0 |
| `FLOWER_AIM_TRIM_POLLEN` | **+19.7°** |
| `FLOWER_AIM_TRIM_NECTAR` | **−19.6°** |

The two aim trims are large and nearly equal-and-opposite because
`turretDegToPoint` aims from the robot centre while the barrels sit ±`AXIS_LAT`
(3.937 in) off it — about 20° each way at flower range. They are geometry, not
fudge factors. **Do not zero them.**

⚠ `flowerIntake`'s init position is deliberately left as-is. Do not change it.

The flower shot is a fixed solution (hood 75.3°, ~1620 rpm) solved for the
21.5 in rim at `FLOWER_COLLECT_IN` with a 70° arrival — it does **not** go
through the range table.

## 1.10 Sensors

### Six RevColorSensorV3

| Pair | Role |
|---|---|
| `sensorIntakeL` / `sensorIntakeR` | count and classify balls entering the intake |
| `sensorPollenL` / `sensorPollenR` | pollen tunnel bed |
| `sensorNectarL` / `sensorNectarR` | nectar tunnel bed |

Thresholds in `VisionController`:

| Constant | Value |
|---|---|
| `DISTANCE_INTAKE_MM` | **75.0** |
| `DISTANCE_BED_MM` | 13.0 |
| `MIN_LEVEL` | 0 |
| `POLLEN_H_LO / HI` | 80 / 110 |
| `NECTAR_R_H_LO / HI` | 15 / 35 |
| `NECTAR_B_H_LO / HI` | 215 / 240 |
| `POLLEN_S_MIN` | 0.50 |
| `NECTAR_R_S_MIN` | 0.45 |
| `NECTAR_B_S_MIN` | 0.60 |
| `REQUIRED_STABLE_FRAMES` | 4 |
| `LOST_FRAMES_TO_CLEAR` | 10 |

**75 mm is a colour-attempt gate, not a ball-present threshold.** The test is
one-sided:

```java
if (distMm >= DISTANCE_INTAKE_MM) return 0;
```

Anything nearer than 75 mm gets a colour read attempted. **There is no minimum
distance anywhere in the file** — every distance test in `VisionController` is
one-sided. If the intake ramp itself now reads under 75 mm when empty after the
sensor repositioning, the pass latch will never re-arm. Check this first if the
intake diagnostics look stuck.

Colour ids: `0` none, `1` pollen, `2` nectar red, `3` nectar blue.
`combineColors` ORs the two sensors, nearer wins on disagreement.

⚠ **`POLLEN_V_MIN` and both nectar `V_MIN`s are dead code.** `readColorAt`
normalises by the max channel:

```java
Color.RGBToHSV(r * 255 / max, g * 255 / max, b * 255 / max, hsv);
```

which pins `hsv[2]` at exactly 1.0, so every `V_MIN` test passes unconditionally.
The same integer division also quantises hue coarsely at low light. This is a
known defect, documented, **not yet fixed** — see 2.8.

### Cameras

| | Limelight 3A | Logitech C270 |
|---|---|---|
| mount | turret | chassis |
| pitch | +45° | −26.25° below horizontal |
| height | 17.375 in | 12.3146 in |
| offset | 0.5932 in behind | 1.7323 in right, 5.8615 in behind |
| FOV | ±27.25° H, ±21° V | 43.75° diagonal |
| poll rate | 100 Hz | — |
| pipeline | `HIVE_PIPELINE = 1` | — |
| AprilTag | yes | `ENABLE_C270_APRILTAG = false` |

The C270 pitch was fitted to step-14 readings at 24/36/48 in: rms 0.98 in over
7 points. It was raised from −40° for a longer seek reach.

### Other robot geometry

| Constant | Value |
|---|---|
| `AXIS_FWD` | 105 mm = 4.134 in — turret axis ahead of robot centre |
| `AXIS_LAT` | 100 mm = 3.937 in — each barrel off the axis |
| `INTAKE_BEHIND_IN` | 10.181 in |
| `INTAKE_HEIGHT_IN` | 3.797 in |
| `BUMPER_FWD_IN` | 8.786 in |
| `ROBOT_LEN_IN` / `ROBOT_WID_IN` | 18 × 18 (telemetry drawing only) |

## 1.11 Motor speed reference

All motors are goBILDA (§1.2). **No gear ratio is recorded in the code for the
intake, conveyor or drivetrain** — only the shooters can be pinned down, and
they can be pinned down exactly. Read the ratios off the motor labels and add
them here; with goBILDA's 28 ticks/rev at the motor shaft, CPR = 28 × ratio and
everything else follows.

### Shooter flywheels (`pollenShootingMot` E0, `nectarShootingMot` C0)

`SHOOTER_TICKS_PER_REV = 28` is goBILDA's bare motor-shaft count, so the
shooters are **1:1, no gearbox — the 6000 rpm bare Yellow Jacket**.

That identification is confirmed by the code itself. `RobotSetup` step 11's hint
line expects a free run of **~2800 ticks/s**, and

```
2800 ticks/s × 60 / 28 = 6000 rpm exactly
```

So 2800 ticks/s is the motor's nameplate speed, not a rule of thumb.

| | Value |
|---|---|
| nameplate free speed | 6000 rpm = **2800 ticks/s** |
| `SHOOTER_MAX_TICKS_PER_SEC` | 3040 ticks/s = 6514 rpm = **109 % of nameplate** |
| pollen operating band (from the table, eff 0.435) | **2856 – 3139 rpm** (1333 – 1465 ticks/s) |
| nectar operating band (from the table, eff 0.432) | **2848 – 3140 rpm** (1329 – 1465 ticks/s) |
| flower shot, fixed | pollen **1620 rpm** (756 ticks/s), nectar **1618 rpm** (755 ticks/s) |
| `ShooterCalibration` bench targets | pollen 3813 rpm, nectar 3123 rpm |

⚠ **`SHOOTER_MAX_TICKS_PER_SEC = 3040` is above the motor's nameplate free
speed**, at 109 % of 6000 rpm. It is a headroom figure for scaling, not a speed
the wheel can reach. Anything that treats it as achievable — a percentage-of-max
display, a feedforward ceiling — is quietly optimistic by about 9 %.

**The hive shot asks for at most 3140 rpm, about 52 % of nameplate.** Headroom
is not the constraint; spin-up time and recovery are. The band is also narrow —
roughly 2850 to 3140 rpm covers the entire 17–46 in range — so a wheel reading
far outside it means the solver picked a target you did not expect, not a motor
that is struggling.

Velocity PIDF is set per motor in `configureShooter`: **1.53 / 0.15 / 0.0 /
14.08**. Both are `FLOAT` at zero power — never brake a flywheel. Both are
`FORWARD`; there is no mirrored direction here, unlike the hoods and beds.

### Intake (`intakeMot` E3)

`RUN_WITHOUT_ENCODER`, `INTAKE_POWER = 1.0`, BRAKE. **Its encoder port is wired
to the turret**, so the SDK must never close a loop on it — that is why the mode
is `RUN_WITHOUT_ENCODER` and why no intake speed can be read back.

The only intake speed figure anywhere in the project is a comment at
`MechController.java:1613`:

> *SEEN stays at 1: at 1150 rpm the ball is in front of the sensor for one or two
> loops.*

So the design assumption is **~1150 rpm at the intake roller**, and the whole
`COUNT_SEEN_FRAMES = 1` / `COUNT_CLEAR_MS = 150` scheme is built on it. That
figure is unverified and uninstrumented — it cannot be read off the robot
because the encoder port belongs to the turret. It is also the speed at which
the pollen counting problem appears.

### Conveyor (`conveyorMot` C3)

`RUN_USING_ENCODER`, `CONVEYOR_POWER = 1.0`, BRAKE, `REVERSE`.

**Ticks per revolution are not declared anywhere**, so the belt cannot be
converted to rpm or to inches from the code alone. All belt motion is expressed
in raw ticks: 250 per pollen pitch, 300 per nectar pitch.

Because it is a goBILDA motor this is **one label away from being solved**:
CPR = 28 × gear ratio, so a 19.2:1 would be 537.6 ticks/rev and a pollen pitch
of 250 ticks would be 0.465 of a belt-pulley turn. Read the ratio, write it down
here, and the pitches become a real distance instead of a magic number.

### Drivetrain (`LFMot` E2, `RFMot` C1, `LBMot` E1, `RBMot` C2)

No rpm figure exists. The measured equivalents in `Constants.java` are at the
robot, not the motor:

| | Value |
|---|---|
| max achievable forward velocity | 46.863 in/s |
| max achievable strafe velocity | 25.908 in/s |
| natural forward deceleration | 48.732 in/s² |
| natural strafe deceleration | 99.099 in/s² |

Left side REVERSE, right side FORWARD, `manualBrakeMode = true`.

⚠ `RobotSetup` **step 11 (SHOOTER)** prints *"Note the BATTERY VOLTAGE: free
speed scales with"* it, and reports a measured `free-run max` in ticks/s. Its
own hint line expects **~2800 ticks/s at 28 cpr** — a little under the 3040
`SHOOTER_MAX_TICKS_PER_SEC` constant, which is the headroom figure rather than a
typical free run. Every speed figure above is only meaningful next to the pack
voltage it was taken at.

That step also suggests PIDF from what it measured: `F = 32767 / maxTps`,
`P = 0.1 * F`, `I = 0.1 * P`, `D = 0`. Working backwards from the shipped
`SHOOTER_KF = 14.08`, the free run at the time it was fitted was about
**2327 ticks/s** — well under the ~2800 the hint expects, which points at a tired
pack. `SHOOTER_KP = 1.53` does **not** match the 1.408 that `0.1 * F` would give,
so P was adjusted by hand afterwards. Re-run step 11 on a fresh pack before
trusting either.

## 1.12 Servo reference

Seven servos. Four get the widened 500–2500 µs PWM range in `configureServos`;
three run the stock range.

All seven are goBILDA. Two models are confirmed; the other five are not
recorded. What the code does record is each servo's travel in degrees, which is
the number that actually matters. Three different travel figures are in use.

| Servo | Port | PWM | Model | Declared travel | Where declared |
|---|---|---|---|---|---|
| `turretRot` | C4 | **widened** | **5-turn torque** | **745°** at the turret | `TurretController.TURRET_TRAVEL_DEG` |
| `flowerIntake` | E2 | stock | **5-turn speed** | **not declared** | — |
| `hoodPollen` | C0 | **widened** | not recorded | 1800° at the servo, 7.90:1 geared | `HoodMap.SERVO_TRAVEL_DEG` + `POLLEN_GEAR_RATIO` |
| `hoodNectar` | E5 | **widened** | not recorded | 1800° at the servo, 9.263:1 geared | `HoodMap.SERVO_TRAVEL_DEG` + `NECTAR_GEAR_RATIO` |
| `gatePollen` | C5 | **widened** | not recorded | 300° | `MechController.MAX_CONVEYOR_ROTATION` |
| `conveyorPollen` | C2 | stock | not recorded | 300° | `MechController.MAX_CONVEYOR_ROTATION` |
| `conveyorNectar` | E0 | stock | not recorded | 300° | `MechController.MAX_CONVEYOR_ROTATION` |

5-turn means **1800°** of servo travel. The hoods' own 1800° figure in `HoodMap`
says they are 5-turn too, though the model is not written down. `HANDOFF.md`
records that the turret was moved to the torque servo, and that `LASH_DEG`
halved from 7.97 to 3.95 as a result — that swap is why the older 450 and 900
travel figures in that document are obsolete.

The split is sensible and worth preserving: **torque where the load is held
against gravity and backlash matters** (the turret, aiming), **speed where the
servo just has to get there** (the flower scoop, which dithers ±25° every
300 ms and would wear a torque servo for nothing).

### Used position bands

Each servo only moves across a small part of 0–1. These are the bands actually
commanded:

| Servo | Band | Span | Equivalent |
|---|---|---|---|
| `turretRot` | 0.2524 – 0.5343 | 0.2819 | ±105° of turret |
| `hoodPollen` | 0.3460 – 0.4557 | 0.1097 | 80° → 55° (**decreasing**) |
| `hoodNectar` | 0.5754 – 0.7040 | 0.1287 | 55° → 80° (**increasing**) |
| `conveyorPollen` | 0.5400 – 0.7800 | 0.2400 | 72°, down → up |
| `conveyorNectar` | 0.2700 – 0.4400 | 0.1700 | 51°, up → down |
| `gatePollen` | 0.3100 – 0.5267 | 0.2167 | 65°, gated → open |
| `flowerIntake` | 0.0600 – 0.1640 | 0.1040 | 180° declared (`FLOWER_TRAVEL_DEG`) |

The hood bands include `HOOD_LASH_DEG = 0.5`, and both land exactly on the
measured stops — `pollenPos(80) = 0.3460` and `nectarPos(80) = 0.7040`, matching
`POLLEN_STOP_POS` / `NECTAR_STOP_POS`. That is the check that the back-solved
55° positions are right.

⚠ **`flowerIntake` does not actually travel 180°.** It is a 5-turn servo, so
1800° per unit, and the commanded span is 0.1640 − 0.0600 = 0.1040:

```
0.1040 × 1800 = 187.2°,  not the 180 that FLOWER_TRAVEL_DEG declares
```

An exact 180° would need `FLOWER_SCOOP = 0.1600`. The scoop therefore runs
**7.2° past** where the constant says it stops. Whether that matters depends on
whether 0.1640 was set by eye against a mechanical stop — if it was, the servo
is driving into the stop and `FLOWER_TRAVEL_DEG` is the number that is wrong,
not the position.

Because `RobotSetup.servoDegPerUnit` returns 0 for this servo, step 3 shows
**no degree readout** for it — position only — so this never surfaced on the
Driver Hub. Filling in 1800 there would make it visible.

### Three things that will trip you up

⚠ **`SERVO_PER_TURRET = 2.0` and `TurretController.SERVO_TRAVEL_DEG = 1800` are
declared and never read.** Verified: zero call sites outside their own
declarations. The entire turret mapping is `TURRET_TRAVEL_DEG = 745` alone:

```java
pos = SERVO_AT_ZERO + SERVO_SIGN * turretDeg / TURRET_TRAVEL_DEG;
```

1800 / 2 would be 900, not 745. 745 is a measured figure and it is the one that
is right — do not "correct" it back to 900 to match `SERVO_PER_TURRET`, and do
not trust `HANDOFF.md`'s older 450 and 900 values, which predate the servo swap.

Now that the servo is known to be a 5-turn (1800°) unit, the gap has only two
possible explanations, and they are worth telling apart:

- **the reduction is not 2:1** — it is 1800 / 745 = **2.416:1**, or
- **the servo does not sweep its full 1800°** over position 0–1 — at a true 2:1
  it would be covering 745 × 2 = **1490°, i.e. 83 % of its travel**.

83 % is what a 5-turn servo typically gives on a 500–2500 µs range, and
`turretRot` **is** one of the four widened servos. So the second explanation is
the likely one, and the first would be a mis-read gear count. Either way `745`
stays — but if anyone ever re-gears the turret, they need to know which of the
two they are changing.

⚠ **`MAX_CONVEYOR_ROTATION = 300` is doing double duty.** Its name says conveyor,
but `RobotSetup.servoDegPerUnit` uses it as the **servo travel** for the two bed
servos *and* the pollen gate. Change it for one purpose and you silently change
the degree readout and the knob step size for the other.

⚠ **The two hoods and the two beds move in opposite directions in position
space.** Pollen hood decreases with angle, nectar increases; pollen bed drops by
decreasing position, nectar bed by increasing it. This is correct — they are
mirrored on the robot. Anyone who "fixes" one to match the other breaks both.

### Init positions

| Servo | Init | Source |
|---|---|---|
| `turretRot` | 0.39335 | `TurretController.SERVO_AT_ZERO` |
| `hoodPollen` | `pollenPos(80)` = 0.3460 | `HoodMap.POLLEN_INIT_POS` |
| `hoodNectar` | `nectarPos(80)` = 0.7040 | `HoodMap.NECTAR_INIT_POS` |
| `flowerIntake` | 0.0600 | `MechController.FLOWER_REST` — **do not change** |
| `conveyorPollen` | 0.7800 | engaged |
| `conveyorNectar` | 0.2700 | engaged |
| `gatePollen` | 0.3100 | gated |

Both hoods park at their mechanical stop (80°). `RobotSetup` **step 3
(SERVO_LIMITS)** is the one place that walks every servo and records its low and
high stops; the turret additionally logs encoder ticks at each stop. Per-servo
knob steps there are in **degrees**, converted through `servoDegPerUnit` — which
is why `flowerIntake`, the one servo with no declared travel, falls back to a
fixed 0.0100 / 0.0020 position step instead.

---

# PART 2 — FIELD AND SHOOTING

## 2.1 Coordinate frames

There are **three** frames in this codebase. Mixing them is the classic bug.

| Frame | Origin | Used by |
|---|---|---|
| **Pedro** | field corner, 0–144 in both axes | everything in `Red`/`Blue`, all paths, all solver calls |
| **Diagram** | field centre, −72 to +72 | the printed field diagram only |
| **SDK** | AprilTag convention | `sdkPoseToPedro` / `pedroPoseToSdk` |

`PEDRO_OFFSET_IN = 72.0`. Conversions are in `ShooterRed`:

```java
diagramToPedro(d) = d + 72
sdkPoseToPedro(x,y,h) = { y+72, 72-x, wrap180(h-90) }
```

`MechController.FIELD_OFFSET_IN = 72.0` and `fieldCx/fieldCy/fieldCdeg` do the
same rotation again for the dashboard overlay. Two separate 72s that must stay
in step.

## 2.2 Goals and tags

| | RED | BLUE |
|---|---|---|
| goal X (both targets) | 59.242 | 84.758 |
| goal Y, SCORING_SIDE | 87.777 | 87.777 |
| goal Y, AUDIENCE_SIDE | 56.223 | 56.223 |
| goal Z | 59.537 | 59.537 |
| tag X | 59.25 | — |
| tag Y | 84.89 / 59.11 | 84.89 / 59.11 |
| tag Z | 49.662 | 49.662 |
| tag IDs, SCORING | 30–33 | 42–45 |
| tag IDs, AUDIENCE | 34–37 | 38–41 |

The goals are the **same Y** for both alliances and differ only in X — they are a
mirrored pair about the field centreline, 59.242 and 84.758 summing to 144.

## 2.3 Zones

A shot is only solved when the robot pose is **inside a hive zone**. Outside one,
`hiveTargetForPosition` returns null and nothing fires.

| Alliance | SCORING zone | AUDIENCE zone |
|---|---|---|
| RED | x 24–96, y 108–144 | x 24–96, y 0–36 |
| BLUE | x 48–120, y 108–144 | x 48–120, y 0–36 |

Flower zones are the same for both alliances — four corners, each with a target:

| Zone | Target |
|---|---|
| x 0–48, y 0–96 | (4, 48) |
| x 0–96, y 96–144 | (48, 140) |
| x 48–144, y 0–48 | (96, 4) |
| x 96–144, y 48–144 | (140, 96) |

## 2.4 The ballistic tables

`ShooterRed` holds six arrays of **32 entries each** (verified), one per inch of
range from 15 in. `TABLE_MIN_IN = 15`, `TABLE_MAX_IN = 46`.

Each entry is a hood angle and an exit speed in m/s, solved for a 30° entry at
the CAD exit height, with speeds multiplied by 1.00982 for drag. Fitted to
30 rpm rms against four Step-3 stands.

`POLLEN_MAKE` / `NECTAR_MAKE` are **not** measured make rates — they are validity
flags. 95 means the hood is inside 55–80°, 50 means it is not. With
`MIN_CONFIDENCE_PCT = 89.0`, a 50 makes the shot invalid.

⚠ **The first two entries of both MAKE arrays are 50**, so indices 0 and 1 —
ranges 15 and 16 in — are marked invalid. Index 0's hood is 81°, past the 80°
stop; index 1's is exactly 80°, at the stop with no margin. The first valid
entry is index 2, **range 17 in**. So the effective minimum is about 16.5 in
(where rounding first reaches index 2), not the 15 in that `TABLE_MIN_IN`
advertises. A shot inside that shows as `NO SOLUTION` — correct behaviour, but
confusing if you are reading `TABLE_MIN_IN` and expecting 15.

Range is not straight-line distance. `solve()` runs the lookup twice:

```java
double range = dAxis + setbackIn(ball, 70.0);   // first guess at hood 70
double hood  = hoodAt(ball, index(range));
range = dAxis + setbackIn(ball, hood);          // re-solve with the real hood
```

`setbackIn` interpolates the barrel setback between 55° and 80°:
pollen 5.323 → 17.011 mm, nectar 6.208 → 19.579 mm.

## 2.5 The solver

```java
hood = clampHood(hoodAt(ball, i) + hoodTrim(ball));
v    = speedAt(ball, i);
rpm  = 60 * v / (pi * SHOOTER_WHEEL_DIA_M * eff);
turret = wrap180(AIM_SIGN * (robotYawDeg - bearingDeg) + AIM_TRIM_DEG);
```

Three trims, all global statics:

| Trim | Scope | Default | Lives in |
|---|---|---|---|
| `HOOD_TRIM_POLLEN` | pollen only | 0.0 | `ShooterRed` |
| `HOOD_TRIM_NECTAR` | nectar only | 0.0 | `ShooterRed` |
| `AIM_TRIM_DEG` | both balls, both alliances | 0.0 | `ShooterRed` |
| `AIM_SIGN` | both balls, both alliances | **−1** | `ShooterRed` |

⚠ **`ShooterBlue` reads `ShooterRed.AIM_TRIM_DEG` and `ShooterRed.AIM_SIGN`
directly.** There is one copy of each, shared across alliances. Tuning turret
trim on red changes blue too. That is intended — it is a mechanical offset, not
an alliance property — but it surprises people.

Hood trim adds degrees **after** the table lookup and does **not** change the
speed. Since the whole hood range is above 45°, raising the hood always shortens
the carry. So hood trim is not an independent "arc" knob — it moves distance
too. **Correct distance with `eff`, not with hood trim**, unless the error is the
same at every range.

## 2.6 Firing modes

`SIMULTANEOUS` fires both barrels at a shared turret angle; it is only achievable
where the two barrels' bearings differ by ≤ `DUAL_MAX_DIVERGENCE_DEG = 6.0`.
Otherwise `SEQUENTIAL` faces the goal head-on. `bestMode` prefers SIMULTANEOUS.

`NEAR_SLOT_SWAP_IN = 25.0` decides which of the two sideways yaw solutions to
take: inside 25 in, the one that puts pollen nearer; outside, the other.

## 2.7 Shooting poses

From `Red.java` (blue is the 180° rotation):

| Pose | x, y, heading |
|---|---|
| `SHOOT_CLOSE_AUD` / `SHOOT_NEAR` | 55.31, 31.25, 90° |
| `SHOOT_CLOSE_SCO` / `SHOOT_MID` | 63.19, 112.75, −90° |
| `SHOOT_AUD_MID` | 53.0, 29.0, 356° |
| `SHOOT_SCO_MID` | 59.0, 116.0, 188° |
| `START` | 56.0, 12.0, 90° |
| `START_FAR` | 60.2, 131.7, −90° |
| `PARK` | 12.0, 97.0, 99.3° |

`SHOOT_CLOSE_AUD` and `SHOOT_CLOSE_SCO` are marked in the source as "the shot
that actually scores, 22 Nov" — those are the trusted two.

⚠ `hivecard.ps1` hardcodes a stale `SHOOT_FAR` at (60, 131) that no longer
exists in `Red.java`. Left deliberately; do not take pose data from the scripts.

---

# PART 3 — CODE CONSIDERATIONS

## 3.1 Where the code lives

**`D:\Claude\Robo\Code\` is a staging folder, not a git repository.** 47 `.java`
files. Nothing here can be committed. The workflow is:

1. edit in the staging folder
2. copy by hand into the Android Studio project
3. build and push to the Control Hub

**Nothing in the staging folder has been compiled.** Treat every edit as
unverified until it builds. A brace-balance sweep and `audit.ps1` are the only
static checks available, and both are run after every edit batch.

Helper scripts in `D:\Claude\Robo\`: `audit.ps1` (route/pose audit across all 16
autos), `routes.ps1`, `xcheck.ps1`, `cards.ps1`, `shotcard.ps1`, `hivecard.ps1`.

## 3.2 The state machine

`MechState`, nine states:

```
START
IDLE
SHOOTING_HIVE
SHOOTING_FLOWER_NECTAR
SHOOTING_FLOWER_POLLEN
INTAKE_FIELD
INTAKE_FLOWER
INTAKE_FLOWER_SHOOT_HIVE
INTAKE_FLOWER_SHOOT_FLOWER
```

The last two are combined states — intaking from a flower while shooting. Any
code that tests "are we shooting" must list **five** states, not three. There is
a helper, `isShootingState()`, and new code should use it rather than writing
the comparison out again.

## 3.3 Two shot paths — the most important thing in this file

There are **two completely separate implementations of firing**:

| | SINGLE | MAGAZINE / continuous |
|---|---|---|
| entry | `runShotSequence` | `serviceContinuousFire` |
| flag | `HIVE_CONTINUOUS = false` | `HIVE_CONTINUOUS = true` (**the default**) |
| phases | AIM → SPIN_UP → FEEDING → RECOVER | `volleyOpen` + `flowing` |
| re-aims | only in AIM, and only while moving | **every loop** |
| barrel priority | `countNectar > 0 ? NECTAR : POLLEN` | `countPollen <= 0 && countNectar > 0` |

⚠ **The two paths pick opposite barrels when both tunnels have balls.** SINGLE
prefers nectar; MAGAZINE prefers pollen. This is reported and deliberately left
alone — it is a game decision, not a bug — but anyone changing shot selection
must change **both** paths.

⚠ **SINGLE latches the plan at the A press.** `armFromPlan` writes the hood
servo and wheel target once. `reAim()` only runs in the AIM phase and only when
`isSteadyEnoughToFire()` is false. On a stand the robot is stationary, so a trim
turned mid-shot changes nothing until the next press. MAGAZINE re-solves every
loop and picks up a trim on the next ball.

⚠ **Both paths have a "no target" branch that leaves the flywheels spinning with
the belt stopped and no timeout.** SINGLE sets
`shotNote = "waiting for a CELL -- flywheels held at speed"` and notably does
**not** call `stopShooterMotors()`. MAGAZINE calls `haltFlow()`, which stops the
belt only. This is the root cause of "the motor is spinning but the conveyor
never feeds": the pose is not inside a hive zone, so `hiveTargetForPosition`
returns null.

`beltBlockReason()` was added to make this visible. It names the one gate holding
the belt, in the order the shot path checks them, and prints on the `BLOCKED`
telemetry line:

```
feeding / not shooting / turret not homed / no pose / tunnel empty
/ no CELL: pose not in a hive zone / holding fire: ...
/ moving N in/s / turret settling / belt indexing / no barrel armed
/ POLLEN wheel 1200/1302 tps / clear
```

If you see "spinning but not feeding", read that line before anything else.

## 3.4 Firing gates

| Gate | Constant | Value |
|---|---|---|
| must be homed | `REQUIRE_HOMED` | true |
| must be steady | `FIRE_ONLY_WHEN_STEADY` | true |
| max speed to fire | `FIRE_MAX_SPEED_IN_S` | 4.0 in/s |
| max turn rate to fire | `FIRE_MAX_TURN_DEG_S` | 15 °/s |
| wheel at speed | `SHOOTER_READY_TOLERANCE` | 0.95 |
| spin-up timeout | — | 6000 ms |
| feed timeout | — | 2500 ms |
| turret settle timeout | — | 2500 ms |
| recover | `SHOOTER_RECOVER_MS` | 1750 ms |

Speed and turn rate are low-pass filtered at 0.8/0.2 in `updatePose`, so they lag
the real motion by a few loops.

## 3.5 Intake counting

This has been the biggest source of trouble. Current state:

| Constant | Value |
|---|---|
| `USE_INTAKE_COLOR` | true |
| `USE_TUNNEL_SENSORS` | true |
| `COUNT_SEEN_FRAMES` | 1 |
| `COUNT_CLEAR_MS` | 150 |
| `COUNT_COOLDOWN_MS` | 350 |

**The known problem:** at full intake speed roughly half of pollen counts are
missed. Slow hand-feeding counts correctly. `mm_intake` shows a clear dip while
the count does not rise.

**The diagnosis:** the colour ADC integrates over a window while the proximity
channel does not. A fast ball yields a blended read whose saturation collapses
below `POLLEN_S_MIN = 0.50`, so the frame classifies as nothing. The ball was
seen; it just could not be named.

**What is in the code now — measurement only, no guessing.** A pass episode
latch spans one distance dip:

| Constant | Value |
|---|---|
| `PASS_EPISODE_ENABLED` | true |
| `PASS_MIN_MS` | 25 |
| `PASS_EXIT_MARGIN_MM` | 5.0 |

`passEpisodes` counts balls the proximity channel saw. `passUnclassified` counts
those where no frame in the whole dip read a colour. They surface as
`passes` / `no colour` on the cell shot screen and as `n_passEps` /
`n_passUnres` on the dashboard.

`no colour` close to `passes` means the classifier is failing at speed.
Both near zero with counts still missing means something else.

⚠ **An earlier version counted an unclassified pass as pollen.** It was removed
at the user's instruction after it counted nectars as pollen — *"two nectars went
in, one was counted as nectar and the second one as pollen"*. **Do not
reintroduce a guess.** The latch measures; it must not count.

⚠ The tallies are deliberately **not** reset on a state change —
`resetIntakeDebounce()` only clears `passOpen`/`passCounted` — because cell
shot's momentary Y would otherwise wipe the diagnostic on every press.
`resetPassTally()` exists for a per-trial zero but **is not wired to anything
yet**.

### Three proposed classifier fixes — designed, NOT applied

Waiting on the measurement run:

1. **Float HSV from the raw channels**, replacing the integer `r * 255 / max`
   normalisation. Removes the quantisation and makes the `V_MIN` tests live.
2. **Ambient baseline subtraction**, using frames where `distMm >= 75` as the
   zero.
3. **Episode-wide raw-channel summation** — accumulate r/g/b across the whole
   dip and classify once at pass close, instead of per frame.

(3) is the most likely to work and the biggest change. Do not apply all three at
once; there will be no way to tell which helped.

## 3.6 The cell shot step (RobotSetup step 29)

`RobotSetup` is a 30-step `LinearOpMode` wizard. Step 29 is CELLSHOT, step 30 is
DUMP. **Read DUMP before stopping the op mode — nothing is saved to disk.**

The full step order, verified against the `Step` enum:

```
 1 DEVICES          11 SHOOTER         21 TURRET_SIGN
 2 DIRECTION        12 DIP             22 ENCODER_SIGN
 3 SERVO_LIMITS     13 COLOR           23 TURRET_ZERO
 4 DEPLOY           14 BALLS           24 HOME
 5 SCOOP            15 LIMELIGHT       25 TURRET
 6 BEDS             16 PINPOINT        26 RANGE
 7 INDEX            17 DIGITAL         27 FIRE
 8 FEED             18 ENCODER         28 FLOWERSHOT
 9 HOOD_POLLEN      19 PWM_CHECK       29 CELLSHOT
10 HOOD_NECTAR      20 LIMIT_POLARITY  30 DUMP
```

Cell shot **drives the real `MechController`**, not its own copy of the intake
and shot sequences, so what is calibrated there is what runs in a match.
Y = `INTAKE_FIELD`, A = `SHOOTING_HIVE`, B = `IDLE`.

⚠ **Cell shot overrides shared statics.** `csMechEnter()` saves and overwrites
`HIVE_CONTINUOUS`, `FIRE_DURING_FIELD_INTAKE`, `PRE_SPIN_ENABLED` and
`GATE_FORCE`; `csMechExit()` restores them. Because these are statics, stopping
the op mode inside step 29 would otherwise leave pre-spin off and the gate forced
for the next teleop — so `csMechExit()` is called at the end of `runOpMode()`,
before `stopEverything()`. **Any new static that cell shot overrides must be
added to both methods.**

The eleven knobs follow the CSV column order: ball, mode, stand (x,y), heading,
hood trim, rpm eff, turret trim, zero turret_meas, missed balls, alliance,
AIM_SIGN. The top two telemetry lines print the CSV row live, so what is on
screen is what START records.

⚠ `csRecord()` re-solves at the instant START is pressed and writes the solver's
**current** output, not what was fired. Trim after a good shot and before
pressing START and you save a row that was never shot.

⚠ Knobs were removed from step 29 only where the constant is reachable another
way. `VisionController`, `MechController` and `RobotSetup` are `@Config`, so
their constants remain on the FTC Dashboard. **`ShooterRed`, `RobotHardware` and
`TurretController` are NOT `@Config`** — their constants are reachable only
through a knob, which is why all of theirs were kept.

## 3.7 Pre-spin

`PRE_SPIN_ENABLED = true` in a match: the wheels spin by ball **counts**, not by
which ball is selected. `PRE_SPIN_RELEASE_MS = 750`.

⚠ This caused a long misdiagnosis. Selecting nectar in cell shot and seeing the
pollen motor run is **not** a bug — `csBall` is only a display and record
selector, while `servicePreSpin` spins whatever the tunnel counts justify. Cell
shot sets `PRE_SPIN_ENABLED = false` so that a spin-up timed there is the
spin-up a match sees from a standing start.

## 3.8 Telemetry

| Flag | Value |
|---|---|
| `COMPACT_TELEMETRY` | true |
| `GRAPH_TELEMETRY` | true |
| `DASHBOARD_FIELD` | true |
| `FIELD_IMAGE` | `/images/biobuzz.png` |

⚠ The field image is referenced but **the user has not yet supplied a square
`biobuzz.png`**. Non-square will render distorted.

The Driver Hub field order on the shooter line is
`tps → ticks_s(min) → want → status`. Misreading that order cost a session: a
reported "want 1345 TPS -20" was read as a live tps of −20 and diagnosed as a
dead encoder, when the tunnel was simply empty.

Dashboard channels `in_x`, `in_y`, `deg_heading`, `n_poseValid` appear in three
separate packets (one-shot, `dashboardField`, `graphTelemetry`). That is correct
— they are not duplicates within a single packet.

## 3.9 Naming traps

- `DIP_*` in `MechController` is the **shooter exit detector** (`DIP_DROP_POLLEN`,
  `DIP_REFRACTORY_MS`, `DIP_MIN_BELT_FRAC`), used to count balls leaving the
  flywheel. It has nothing to do with the intake distance dip, which is `PASS_*`.
  These collided once already.
- `conveyorPollen` / `conveyorNectar` are **bed servos**, not the belt. The belt
  is `conveyorMot`.
- `intakeMot`'s encoder is the **turret**.

## 3.10 Standing instructions

Carried forward from the user, unchanged:

- Keep comments to a bare minimum in all edits.
- **No changes to the two intake sensors.**
- Keep the conveyor motor index as it is in the Code folder.
- Do not change the `flowerIntake` init value.
- Do not write a dump file on the robot.
- The telemetry step-navigation option already exists — do not change it.
- Ask before changing anything not explicitly requested.

## 3.11 Open items

| Item | State |
|---|---|
| Rebuild and push the APK | **nothing in the staging folder has been compiled or pushed** |
| Intake measurement run | chosen, not yet run — read `passes` vs `no colour` |
| Three classifier fixes | designed, not applied, waiting on the measurement |
| `resetPassTally()` | defined, not wired to any action |
| `BLOCKED` reading in cell shot | expectation is `no CELL: pose not in a hive zone` — if so the fix is the stand preset, not code |
| Opposite barrel priority | reported, left alone as a game decision |
| Lateral translational gains | near-zero, not re-fitted after the pod-scale fix |
| `biobuzz.png` | square image not yet supplied |
| Gear ratios for intake, conveyor, drivetrain | not recorded — read off the goBILDA labels; CPR = 28 × ratio (§1.11) |
| Models for the five unrecorded servos | not recorded (§1.12) |
| `flowerIntake` 187.2° vs `FLOWER_TRAVEL_DEG = 180` | 7.2° discrepancy, unresolved (§1.12) |
| `servoDegPerUnit` returns 0 for `flowerIntake` | now that it is known to be 5-turn, 1800 could be filled in |
| Turret: 2.416:1 reduction or 83 % servo sweep | the two cannot be told apart from the code (§1.12) |
| `TelemetryPacket(boolean)` | not verified to compile on the Slothboard build |
| `hivecard.ps1` stale `SHOOT_FAR` | deliberate, do not trust script pose data |
