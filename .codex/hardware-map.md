V4 and the refactor branch use flower rest 0.455 and scoop 0.355. See [TeleopMech controls](../doc/controls/controls.md).

On the post-V4 refactor branch, use [RobotHardware.java](../BIOBUZZ_2026/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/RobotHardware.java) for wiring and [RobotSetup.java](../BIOBUZZ_2026/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calibration/RobotSetup.java) for calibration. The historical V1 paths below remain unchanged.


# BIOBUZZ hardware and V1 I/O map

Read this with [the robot walkthrough](robot.md) and [field and optical geometry](field-and-vision.md). The team confirmed the supplied CAD as the installed layout and **V1 as the wiring reference**. The port map follows that code. Directions, thresholds, controls and calibration values describe V1 and are subject to separate V2 decisions.

## Source key

The reference is `origin/V1` at `7e191c18157e30d3df77e75717566b02fc390ed7`. File paths below are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless otherwise noted. Use `git show 7e191c18:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/RobotHardware.java` to inspect the original without switching branches.

- `pedro/Constants.java` defines the four drive devices and Pinpoint configuration. `robot/HiveDrive.java` and root `HIVE_DRIVE.md` give the alliance conventions.
- `robot/RobotHardware.java` defines mechanism names, port comments, encoder modes, optics and initial configuration. `robot/RobotSetup.java` contains historical diagnostics.
- `robot/MechController.java`, `IntakeProfile.java`, `NectarGate.java`, `TurretController.java` and `HoodMap.java` describe the interactions and calibration assumptions.
- `robot/VisionController.java`, `BallDetector.java`, `HiveTagFix.java` and `field/ShooterRed.java`, `ShooterBlue.java` describe perception and aiming.

C = Control Hub, E = Expansion Hub. Motor, servo, I²C, digital and USB numbering are separate. For example, motor C0 drives the Nectar flywheel and servo C0 adjusts the Pollen hood. Left/right are always from the robot looking forward.

## Eight motor channels

| Motor port | Exact name | Function | V1 direction and control |
| --- | --- | --- | --- |
| C0 | `nectarShootingMot` | Left flywheel | Forward, velocity control, float |
| C1 | `RFMot` | Right front | Forward |
| C2 | `RBMot` | Right back | Forward |
| C3 | `conveyorMot` | Common conveyor and indexing | Reverse, encoder, brake |
| E0 | `pollenShootingMot` | Right flywheel | Forward, velocity control, float |
| E1 | `LBMot` | Left back | Reverse |
| E2 | `LFMot` | Left front | Reverse |
| E3 | `intakeMot` | Intake roller and deployment | Forward, open-loop, brake. Encoder channel used by turret logic |

**Encoder dependency.** V1's TurretController reads `intakeMot.getCurrentPosition()` for turret angle. RobotHardware resets that count during initialization. Trace the E3 encoder lead and rotate only the turret while watching counts before relying on it. If the same wiring is present, coordinate resets with turret zeroing. Intake power and encoder position may describe different shafts. The CAD shows a belt and pulleys near the rotating shaft and an encoder-like PCB assembly. The wiring and ratio need independent confirmation.

**Drive and pose.** V2 uses V1's field-relative TeleopMech convention. Blue reverses both translation inputs compared with Red. The turn input keeps its sign. Both start at 90° in field coordinates. The [F310 guide](../doc/controls/controls.md) covers the driver-forward reset, brake and precision trigger. Physical checks of wheel order, roller handedness, heading, forward, strafe, yaw and release-to-stop are pending.

## Seven servo channels

| Servo port | Exact name | Mechanical action | V1 reference |
| --- | --- | --- | --- |
| C0 | `hoodPollen` | Right hood changes exit angle | Position decreases as angle rises. 0.4579 at 55°, 0.3460 at 80° |
| C2 | `conveyorPollen` | Right bed engagement | Engaged 0.7800 / disengaged 0.5400 |
| C4 | `turretRot` | Common yaw command for the aiming system | Stored zero 0.39335, negative servo sign, software clamp ±105° |
| C5 | `gatePollen` | Keeps Pollen out of the Nectar path | Gate 0.3100 / rest 0.5267. Drops temporarily for accepted Nectar |
| E0 | `conveyorNectar` | Left bed engagement | Engaged 0.2900 / disengaged 0.4830 |
| E2 | `flowerIntake` | Pivoting Flower scoop | Rest 0.435, scoop 0.310, shake endpoint 0.360 |
| E5 | `hoodNectar` | Left hood changes exit angle | Position increases as angle rises. 0.5728 at 55°, 0.7040 at 80° |

V1 widens PWM to 500–2500 µs for turret, hoods and gate. The two bed servos move in opposite numerical directions. HoodMap assumes 158/20 gearing for Pollen and 176/19 for Nectar, with a 0.5° lash correction. TurretController uses a fitted 745° per full normalized command and assumes 8,192 encoder ticks per turn. Treat these as calibration history. Confirm servo programming, mechanical limits, reference position, cable clearance and the home switch before replaying travel. V1 delays the scoop command until the arm has deployed.

## Sensors and communications

| Bus / port | Exact name | Role in V1 |
| --- | --- | --- |
| I²C C0 | `imu` | Hub IMU. Check orientation and yaw convention separately from Pinpoint |
| I²C C1 | `pinpoint` | goBILDA Pinpoint using two orthogonal 4-bar odometry pods |
| I²C C2 | `sensorPollenR` | Pollen bed, right |
| I²C C3 | `sensorPollenL` | Pollen bed, left |
| I²C E0 | `sensorIntakeR` | Intake presence and color, right |
| I²C E1 | `sensorIntakeL` | Intake presence and color, left |
| I²C E2 | `sensorNectarR` | Nectar bed, right |
| I²C E3 | `sensorNectarL` | Nectar bed, left |
| Digital C0 | `magneticLimitSwitch` | Active-low turret reference in V1. A magnet and switch are modeled on the Pollen side |
| USB 2 | `Webcam 1` | Rear Logitech C270, VisionPortal and ball detection |
| USB 3 | `limeLight` | Rotating Limelight 3A, Hive AprilTag pipeline 1 |

### Physical sensor locations and named channels

The team reports the hardware is installed and connected as shown. The STEP places **ten** REV Color Sensor V3 bodies. V1 requests **six** by name. The pairs below are inferred from CAD positions, using approximate bounding-box centers in mm. In the viewer search the R numbers. The V1 names distinguish intake and lane sides, but omit the upper/lower distinction. Keep that mapping open. One way to resolve it is to cover each aperture in turn and record the channel whose distance changes.

| Approximate location | Viewer IDs and XYZ |
| --- | --- |
| Rear intake | R810 (0, −161, 18), R434 (91, −162, 19) |
| Right tunnel, low | R752 (20, −14, 43), R348 (96, −44, 46) |
| Right tunnel, high | R113 (18, −19, 106), R163 (94, −49, 104) |
| Left tunnel, low | R630 (−96, −50, 41), R809 (−18, −28, 42) |
| Left tunnel, high | R238 (−90, −57, 133), R529 (−15, −36, 128) |

V1 uses paired intake distance and color to classify Pollen, Red Nectar and Blue Nectar. Its baseline slow / enter / clear distances are 22 / 18 / 24 mm. Either valid bed distance below threshold indicates presence (13 mm Pollen, 18 mm Nectar). Recheck with every ball type, empty lanes and actual lighting. Inventory in software is an estimate based on passages and shot events. A bed reading alone cannot establish the full count.

In the V3 snapshot, both TeleOps and Auto_Base use the shared RobotHardware configuration, including cameras, both shooters, beds, conveyor, turret, scoop and intake sensors. Start with the arm deployed. Scoop 0.355, rest 0.455, shake 0.360. E3 reads turret position. Full RobotHardware initialization resets that encoder and re-establishes turret zero. Only the standalone Intake Tuner leaves E3 untouched.

### Confirmed Pinpoint configuration

The 32 mm omni wheels are near (−169, 0) and (+4, +190) mm. The left wheel rolls along robot Y and the forward wheel along X. Their approximate perpendicular offsets in CAD are 6.64 and 7.47 inches. The team confirmed the current V2 `pedro/Constants.java` is accurate. Use its Pinpoint settings of X reversed, Y forward and offsets of `6.6407480315 * 2` and `7.467519685 * 2` inches respectively.

## Commissioning record

No hardware checks have been run for this reference. Record date, configuration name, build revision, expected and observed motion or reading, and accepted corrections as each V2 milestone is tested. Begin with the four drive channels and heading. Initialize a mechanism only when its own test needs it.

## Shot Route calibration, 2026-12-22

Forward is turret 0 degrees. Team travel limits are -105 to +105 degrees. The ten-mat session uses the same stored zero, servo map, E3 measurement and default backlash compensation. Its additional instance-only feed check requires encoder agreement (default 2 degrees) after settling. The nominal test poses reach +/-90 degrees. Verify empty D-pad left -15 physically left, right +15 physically right and up 0 physically straight. Verify E3 holds steady during intake. Do not infer physical direction solely from the sign of a software command.

Team confirmed positive turret commands turn clockwise from above. Forward is 0. Raw servo and encoder calibration signs remain independent. Check physical travel and sensor tracking unloaded. Log turret_positive=CW for new Shot Route sessions.

2026-12-22. Control Hub v1.0 detected limeLight on eth0 after Shot Route deployment. Stationary pipeline 1 readings and burst capture verified. No physical turret adjustment or firing. Refer to [camera notes](field-and-vision.md) for measured timing.

### Turret correction after the D-pad test, 2026-12-22

Before correction, Right commanded +15 with SERVO_SIGN=-1. The team saw CCW from above and reported encoder +19.3, error +4.3. The Limelight observed the same tag 34 move from tx -23.13 to +8.05 between -15 and +15. See [observations](../Robot%20Hardware/ShotRoute/CameraCheck-20261222/Dpad-BeforeSignCorrection.json). Chassis yaw changed by less than 0.02 degrees between the two sampled groups. This supports the observed direction. Do not treat camera tx as turret yaw.

Use SERVO_SIGN=+1, ENCODER_SIGN=-1. Positive physical rotation is CW from above. Preserve AIM_SIGN=+1, raw servo midpoint 0.39335, 745 deg travel, 8192 ticks/rev, 3.95 deg lash setting, +/-105 deg limits and 2 deg route tolerance. A single reading cannot separate zero error, scale and backlash. Recheck Up, Left, Right, Up for 2 seconds each, empty and stationary before driving. Check-<session>.csv records actual sensor feedback separately from shots.

### Fixed station turret test, 22 Dec 2026

See [direction check and source logs](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Pose-48-24-90/DirectionCheck.md>). The two zero approaches differed by 4.614 degrees at E3. The camera independently measured about 4.7 degrees. Fixed Shot Route now uses one midpoint, 0.39335, and 840 degrees per normalized command unit without the direction offset. Minimum movement settling time is 750 ms. Encoder agreement is still required within 2 degrees. Match and mobile routes retain their prior map. This local fit has not yet been validated on hardware. Check both zero approaches empty and confirm physical forward. Check CSVs now include camera age, latency and ID/tx/ty samples.

### Fixed-station retest after removing direction correction

The operator identified the second sequence as the timed one. Use [Check-1797965651866.csv, steps 5 through 8](<../Robot Hardware/ShotRoute/Check-1797965651866.csv>) and [angle comparison](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Pose-48-24-90/SingleZero-1797965651866.json>). Right, Up, Left, Up at 1.5 s read +12.656, -2.813, -17.007, -2.329 degrees CW. The two returns differ by 0.484 deg at E3 and about 0.52 deg by Limelight. Mean zero offset from INIT is -2.571 deg. All four unadjusted readings exceed the 2 deg gate. The changes relative to the mean zero are within 0.6 deg of command on E3. This checks relative movement only. Do not apply a persistent +2.571 deg correction based on a single startup. Check physical forward and repeat from the settled center before loading.

### Fixed station Y after restart, Dec 22

[Latest control log](<../Robot Hardware/ShotRoute/RR-1797976037241-ShotRoute_RED-1313370661.log>) shows five intake starts in STOPPED after restart. Reverse used to depend on a completed chute shot. On both fixed alliances Y alone now releases both beds and reverses only the belt in STOPPED, READY or GRADE, even before RB. Release stops and re-engages. Each pulse is limited to 400 ms. Wait for stationary pose, stopped wheels and idle storage. Keep chute off. Hold X alone for intake in STOPPED or READY. In GRADE use X to score and LB for a single miss. Moving routes retain Y intake. See [controls](../doc/controls/controls.md#shot-route).

### Red fixed station 2, Dec 22

Shot Route 2 (60,24) starts at robot center (60, 24, 90 deg) facing +Y, Red audience only. Manually reposition 12 in toward +X with the robot stopped before INIT. Drive is always off for this entry. The solver predicts 29.04 in Pollen range and -9.49 deg yaw. The station 1 baseline at 29.57 in provides a 3035 RPM, 70 deg starting estimate. Station 2 is uncalibrated. Verify the first single and log results separately. See [controls](../doc/controls/controls.md#shot-route).

### Shot Route Drive, Dec 22

Red audience, center (48, 24), heading 90°. Use the [driver guide](../doc/controls/controls.md) and [nominal station table](../Robot%20Hardware/ShotRoute/Red-Drive-Stations.csv). The first RB moves to (60, 24) at the same heading. All 14 stops stay on the two full rows. Confirm an empty robot and a clear path before every move. There is no chute presence sensor. B brakes. Travel uses the existing Pinpoint offsets and limits the Pedro path speed setting to 0.30 for this mode. The drive stops before stationary loading. Arrival requires a steady 350 ms within 1.25 inches and 3°. The overall travel timeout is 8 seconds. Outside the 1.25 inch arrival radius, a lack of 0.25 inches of progress for 850 ms stops the drive. Shot Route Drive alone explicitly selects RUN_WITHOUT_ENCODER at zero power. Pedro uses Pinpoint feedback. The drive log records starting motor modes, enable flags and directions. At departure and during travel it records voltage, starting voltage, minimum sampled voltage, then wheel command, SDK power, relative motor ticks and measured current in amps in FL/FR/BL/BR order. Samples are about 150–200 ms apart and may miss short voltage dips. Drive encoder wiring is unconfirmed. SDK power is a software readback. Verify physical motion against Pinpoint. RED_DRIVE identifies these shot rows. Pollen starts from the approved stop 1 settings, copies RPM and hood for a trial at stop 2 and uses model estimates at 3–14. Actual driving and shots at the new stops still need field verification.

### Approved Red Pollen station at 48 24, Dec 22

At Pedro center (48, 24) facing +Y (90 deg), raised audience-side Red hive, use **3035 RPM, hood 70 deg, turret approximately +14.58 deg clockwise**. Keep pose-based yaw. Four Pollen use index P20 and an 8 s total deadline after the A hold. RB now selects this preset without a D-pad trim. This is a local fixed-station reference only. See [controls](../doc/controls/controls.md#shot-route).

[Operator-selected run](<../Robot Hardware/ShotRoute/Route-1797982814412.html>), [notes](<../Robot Hardware/ShotRoute/Route-1797982814412-notes.csv>) and [mechanism log](<../Robot Hardware/ShotRoute/RR-1797982815000-ShotRoute_RED-1475785752.log>). The driver tapped Left once from 3040. Measured 3085.7 RPM and +15.95 deg at first feed. Score pending in that CSV. [Subsequent verification](<../Robot Hardware/ShotRoute/Route-1797982850989.html>) attempts 1 and 2 recorded 4/4 and 3/4 with the same speed and hood and a +14.54 deg pose-based command (7/8 combined).

### Manual READY for four Pollen, Dec 22

The [latest stopped session](<../Robot Hardware/ShotRoute/RR-1797982373560-ShotRoute_RED-345308940.log>) showed repeated A blocks in READY at P=0 N=0. In fixed Shot Route on either alliance, manual Pollen now accepts a fresh 1 s A hold in Manual READY after 750 ms of quiet. It declares four regardless of previous inventory. Explicit Up and Down still select four and one in CHUTE. Confirmation replaces both intake counters with Pollen only. Use this with a physically verified Pollen-only load. A tap cannot fire a fixed Pollen single. Fixed Nectar and moving sensor shots keep tap A. Alignment, RPM, mechanical idle, B cancel, 8 s total and grading remain active. See [controls](../doc/controls/controls.md#shot-route).

### Eight seconds total, Dec 22

The team selected 8 s from acceptance of the A hold for each fixed four-ball volley. This includes bed release, spin-up, feeding and pauses. The first feed cannot extend the deadline. End early for four detected exits, cancellation or existing motion, aim and stall checks. At the cutoff, any forward feed goes to GRADE. Use BACK for incomplete volleys. Without forward feed log TIMEOUT. Single shots retain the 12.5 s trial deadline. See [controls](../doc/controls/controls.md#shot-route).

[Fresh pack runs](<../Robot Hardware/ShotRoute/Route-1797981527595.html>) and [mechanism log](<../Robot Hardware/ShotRoute/RR-1797981528315-ShotRoute_RED-1324237409.log>). Before this change, trial 1 reached first feed after 2545 ms and B stopped it after about 8.9 s. Trial 2 at 3030 RPM began feeding at 2756 ms. Low belt travel stopped it after 7.38 s total. One hit recorded. Both showed 3171.4 RPM at first feed. Watch speed overshoot on the charged pack independently of the shot timer.

### Restore index P 20, Dec 22

[One-hit trial](<../Robot Hardware/ShotRoute/Route-1797980982698.html>) and [log](<../Robot Hardware/ShotRoute/RR-1797980983260-ShotRoute_RED-630432767.log>). Attempt 1 used 3040 RPM, 70 deg, P25. Compared with the earlier 3035 RPM P20 four-hit trial, both started feeding at 3042.9 RPM. Minimum voltage decreased from 9.155 V to 8.608 V. First index duration rose from 531 to 806 ms. The belt reached its powered time cap and the detector counted only one wheel dip in each graded trial. These logs cannot isolate the effect of a 5 RPM change.

Restored fixed four-ball index P to twice the normal value capped at 20. Red fixed preset remains 3040 RPM and 70 deg. With a fresh pack, one D-pad Left tap in READY returns to 3035 RPM for the previous scoring baseline. See [controls](../doc/controls/controls.md#shot-route).

### Red Pollen 3040 RPM, Dec 22

[Shot review and frames](<../Robot Hardware/ShotRoute/Route-1797980277120.html>) and [log](<../Robot Hardware/ShotRoute/RR-1797980277693-ShotRoute_RED-333588830.log>). Red Pollen, fixed (48,24,90), 3035 RPM, 70 deg, position gain 20. First two attempts aborted. Third was graded 4/4 by the operator. Its turret command was +14.48 deg and first-feed reading +16.35 deg. The exit detector recorded only one dip. Keep operator grades separate.

From A confirmation to first feed, CSV times were 5513, 6260 and 8782 ms. Starting voltage was 11.230, 11.086 and 10.999 V. Trial 3 first commanded spin at about 0.70 s after confirmation and remained near 2914 to 2957 RPM for several seconds. First logged full speed was 3043 RPM in the feed cycle. Lowest voltage across the attempt was 9.155 V. Repeat with a charged pack to isolate the delay.

Red Pollen fixed preset now selects 3040 RPM, 70 deg. Both fixed four-ball routes use 2.5 times baseline index P capped at 25 (10 to 25 on this robot). Restore original gain after trial. Keep the 370 ms near-speed dwell and first feed at full speed. The new combination needs a field test. See [controls](../doc/controls/controls.md#shot-route).

### Red Pollen 70 deg and faster index, Dec 22

[Last 71 deg trial](<../Robot Hardware/ShotRoute/Route-1797979945311.html>) and [log](<../Robot Hardware/ShotRoute/RR-1797979945877-ShotRoute_RED-375699318.log>). Full power, position P 15. Three index starts at 35983, 36818 and 37623 ms. Pauses of 514 and 428 ms included RPM recovery. Alignment ended the volley at +17.36 against +14.58 after 1016 ms of powered feed. Index starts do not establish the number launched.

Fixed Red Pollen now selects 70 deg at 3035 RPM. Fixed four-ball trials on either alliance request twice the original position gain up to 20, then restore the saved value. On this belt that changes the trial gain from 15 to 20. Same power, 250 ticks per target, aim checks, 95 percent recovery threshold and 8 s powered limit. Compare travel, time between index starts, true exits and landing depth before concluding the change worked. See [controls](../doc/controls/controls.md#shot-route).

### Turret overshoot before feed, Dec 22

[Trial](<../Robot Hardware/ShotRoute/Route-1797979529389.html>) and [mechanism log](<../Robot Hardware/ShotRoute/RR-1797979529921-ShotRoute_RED-1296920237.log>). Four declared, operator confirmed zero launched. A hold accepted. Command +14.58, measured +16.875 before both trims, then +11.646 deg. Turret alignment timeout before any forward feed. The next two A taps had no active declaration. Keep this timeout out of accuracy estimates.

Fixed station follow-up trim reduced to 1 deg. If the second adjustment overshoots and the stable absolute error is above 2 and at most 3.5 deg, allow one unwind toward the original servo position of at most 2.5 deg. No change to first-feed alignment, RPM, shot angle or belt. See [controls](../doc/controls/controls.md#shot-route).

### Longer four-ball feed, Dec 22

The [3035 RPM trial](<../Robot Hardware/ShotRoute/Route-1797978916026.html>) saved two hits at 71 deg, +14.58 deg. The [log](<../Robot Hardware/ShotRoute/RR-1797978916619-ShotRoute_RED-1278452290.log>) recorded 659 ms of powered feed and one wheel dip. The turret moved from 16.4795 to 16.7432 then held 16.6992 deg. Alignment timed out after 1 s. The 3.2 s belt budget was never exhausted.

Fixed Pollen volleys now allow 8 s powered and 22.5 s after first feed. First feed must begin within 16 s and the overall deadline then becomes 29.5 s. Rate, index gain and 250 tick targets are unchanged. The initial 2 deg gate and 2.20 deg maximum retained error remain. A 0.27 deg transient can pause without losing the reference. Resume requires normal alignment or drift within 0.22 deg of the captured angle, plus speed and settling. The 1 s loss timeout remains. Stop after 1 powered second without 50 ticks net progress, including rollback across pauses. Verify on hardware. See [controls](../doc/controls/controls.md#shot-route).

### Five RPM adjustments, Dec 22

The [3025 RPM trial](<../Robot Hardware/ShotRoute/Route-1797977921918.html>) and [mechanism log](<../Robot Hardware/ShotRoute/RR-1797977922446-ShotRoute_RED-1181622500.log>) recorded four indexer pauses lasting 714, 554, 603 and 514 ms. Voltage reached 10.212 V under load. Wheel dips cannot confirm the launch count. The position gain read back 10 to 15 and returned to 10.

The next fixed Red Pollen trial starts at 3035 RPM, 71 deg hood and +14.58 deg CW after RB. D-pad left/right taps adjust -5/+5 RPM on both alliances in Shot Route. Two Left taps return to 3025. First feed still needs full speed. On fixed four-ball repeats the 80 ms aim dwell continues during speed dips. Resume at 95% with alignment and chassis gates satisfied. Desktop replay with the new target and recorded speed samples yielded 521, 473, 546 and 417 ms waits. Verify on hardware. See [controls](../doc/controls/controls.md#shot-route).

### Fixed volley alignment after the first feed, Dec 22

The first-feed reference in run 1797977091729, attempt 2, was +16.47949 deg (375 CW ticks). The change to +16.61133 deg (378 ticks) measured +0.13184 deg. The former absolute check held the belt at +2.02843 deg error. Both fixed alliances now keep the 2 deg entry check and allow up to 0.20 deg drift beyond that check only relative to the first feed, capped at 2.20 deg absolute error. Do not adjust zero from a single hit. A lost reference requires the normal alignment check. A continuous 1 s loss after first feed ends the test. No change to other modes.

Desktop replay held for RPM at 109598 ms and permitted the next advance at the 110097 ms sample. This predicts a restart about 0.53 s after the recorded belt stop. Verify on hardware. The fixed Red Pollen RB preset is now 3025 RPM at 71 deg and the same turret command. The extra D-pad Right tap in the historical notes is no longer needed. See [controller guide](../doc/controls/controls.md#shot-route).

### Red Pollen hit at 3025 RPM, Dec 22

[Attempt 2 observation and settings](<../Robot Hardware/ShotRoute/Route-1797977091729-notes.csv>) | [Raw CSV](<../Robot Hardware/ShotRoute/Route-1797977091729.csv>) | [Review](<../Robot Hardware/ShotRoute/Route-1797977091729.html>) | [Mechanism log](<../Robot Hardware/ShotRoute/RR-1797977092313-ShotRoute_RED-759076144.log>)

The operator confirmed one launch and one hit from four declared balls. Record as partial. The Hub left the grade pending and counted zero wheel dips. [Launch at 796 ms](<../Robot Hardware/ShotRoute/Route-1797977091729/shot-2/feed_796ms.jpg>) and [ball at the rim at 1469 ms](<../Robot Hardware/ShotRoute/Route-1797977091729/shot-2/feed_1469ms.jpg>). The preceding 3000 RPM attempt had a recorded 0/4. One hit at the higher setting still needs repetition.

Fixed Red audience side, nominal center (48, 24, 90 deg). At feed (48.015, 24.009, 90.05 deg), 71 deg hood, 3024.55 RPM requested, 3042.9 measured, turret +14.58 deg CW commanded, +16.48 deg measured. Battery 11.584 V at feed, 10.597 V minimum. This run used one D-pad Right tap above the former 3000 RPM preset. Leave the turret command and hood unchanged.

The belt started at 85 ticks at 108770 ms, continued to the second pitch without pause, and stopped at 109566 ms. Powered time was 786 ms. The encoder settled at 583 ticks. At 109598 ms the wheel was down to 2743 RPM and the turret error was +2.0284 deg, beyond the 2 deg gate. By 110518 ms the wheel returned to 3043 RPM. The turret held +16.6113 deg and 78 samples showed Waiting for turret through 117874 ms. No restart before the 9 s deadline. The 9101 ms CSV duration includes this wait. Assume three balls remain until verified.

### Consecutive Pollen steps at lower RPM, Dec 22

[Hub log](<../Robot Hardware/ShotRoute/RR-1797976634280-ShotRoute_RED-94906520.log>), [review](<../Robot Hardware/ShotRoute/Route-1797976633711.html>) and [operator count](<../Robot Hardware/ShotRoute/Route-1797976633711-notes.csv>). At 71 deg and 3100 RPM the operator saw all four launch, none score and excessive power. Limelight frames near 318, 1451 and 2939 ms show the first three passes. The automatic count was one dip. The position gain read back 10 to 15 and restored 10. The minimum voltage was 10.435 V.

With the original speed samples the revised readiness check would have allowed restart 301, 390 and 265 ms after the three RPM pauses, previously 826, 678 and 631 ms. This is a software replay only. Keep each 250-tick target until complete or interrupted. Chain the next advance without dropping belt power when ready. No extra flywheel boost. See [controls](../doc/controls/controls.md#shot-route). Check physical spacing, RPM, exits, scores and voltage at the next test.

### Faster approach to each index stop, Dec 22

[Hub log](<../Robot Hardware/ShotRoute/RR-1797975527345-ShotRoute_RED-2099983663.log>), [trial review](<../Robot Hardware/ShotRoute/Route-1797975526740.html>) and [operator count](<../Robot Hardware/ShotRoute/Route-1797975526740-notes.csv>). At 73.5 deg and 3075 RPM, 2 of 4 launched and 0 scored. One wheel dip detected. The 100% index command covered about 1239 ticks by the final feed sample. The first four advances took 704, 744, 694 and 615 ms. The pauses took 145, 645, 356 and 128 ms. The minimum recorded voltage was 10.684 V.

Fixed four-ball trials request double the original C3 RUN_TO_POSITION P up to 15, keeping the other coefficients, 250-tick stops and 3200 ms powered budget. Check Index P, Index pause travel/stepMs and Index restored P in the next run. Measure belt speed and physical exits before inferring a fix. See [controls](../doc/controls/controls.md#shot-route).

### Restored fixed index steps, Dec 22

[Hub log](<../Robot Hardware/ShotRoute/RR-1797975155907-ShotRoute_RED-1214452039.log>) and [trial CSV](<../Robot Hardware/ShotRoute/Route-1797975155293.csv>) show 552 ticks of reverse and zero forward feed. With +14.586 deg commanded the encoder moved from +14.94 before loading to +16.96 at speed. The 1.43 deg correction at 27815 ms changed servo position from 0.410714 to 0.409016 but the encoder stayed at +16.96 through 30236 ms. The cause of the lack of servo response is unconfirmed.

The operator requested a return to the earlier indexer. Restored a fixed 250-tick target on each start as in run 1797973593351. Keep the 3200 ms powered cap, 80 ms recovery check and paused wheel boost. The existing 2 deg alignment gate remains. Allow two settled corrections totaling at most 4.4 deg and stop after 4 s of continuous misalignment at speed. No correction while loading in CHUTE or feeding. Verify measured travel and actual exits. See [controls](../doc/controls/controls.md#shot-route).

### Four-ball alignment timeout, Dec 22

[Hub log](<../Robot Hardware/ShotRoute/RR-1797974434978-ShotRoute_RED-116684445.log>) and [trial CSV](<../Robot Hardware/ShotRoute/Route-1797974434435.csv>) show the load reversed from 0 to -534 ticks, then 0 ms forward feed. The wheel reached 3086 RPM against 3075. There were 126 samples waiting for the turret. The operator read command +14.6 deg, encoder +16.7 deg, error +2.2 deg after timeout and confirmed all four balls remained. The old log omitted the measured turret angle during the attempt.

Fixed Pollen READY preview and initial volley alignment now allow one small trim per aim with the chute off. See [controls](../doc/controls/controls.md#shot-route). Watch turretEncDeg, turretErrorDeg, turretSettled, turretServo and Turret trim events. The actual error during spin-up and the physical response to the correction need verification. No changes to the 2 deg alignment gate, 105 deg limits or rolling feed.

### Four-ball rolling feed, Dec 22

The [Red station review](<../Robot Hardware/ShotRoute/Route-1797973593351.html>) records 1/4, 0/4, NO_FEED and 2/4. In [the last volley](<../Robot Hardware/ShotRoute/RR-1797973593855-ShotRoute_RED-335752902.log>) at 71 deg and 3100 RPM, the 100% belt command slowed from 78 ticks in 102 ms to 11 in 107 ms approaching its first target. Three RPM pauses took 614, 596 and 371 ms. The trial reached the 2600 ms powered limit with only two detected wheel dips. Confirm real exits independently.

For four Pollen only, extend the belt target to one pitch ahead at full speed when 60% or less of a pitch remains. The default is 250 ticks. Record Index extend, Index pause and Recovery events. A speed pause below 95% can request +100 RPM up to 3500 for at most 180 ms until 98.5% speed, then normal velocity control. Resume only at the base target after 80 ms near speed. Powered time is now 3200 ms. The 9 s feed and 16 s trial deadlines remain. Compare the same aim and speed on hardware. See [controls](../doc/controls/controls.md#shot-route).

### Faster recovery and post-shot belt reverse, Dec 22

The [first indexed run](<../Robot Hardware/ShotRoute/Route-1797972980957.html>) reached 3086 RPM before the first belt step. The log showed 259 to 599 ms between belt stops and restarts. The fixed volley now keeps the chassis steady timer across index stops, resets wheel confirmation for 80 ms and still requires full speed on release. Initial confirmation remains 370 ms. Actual spacing includes belt travel and speed recovery.

After a completed manual chute shot on either alliance, Y alone with wheels stopped in GRADE or READY releases both beds and reverses only the conveyor at the configured intake belt power for up to 400 ms. Releasing Y or braking stops it and engages the beds. Confirm that the external chute is off. Keep hands clear and disconnect power for jams. Bench verification of the pulse remains pending.

### Fixed-station Pollen spacing, Dec 22

Before the spacing change, [three four-ball tests](<../Robot Hardware/ShotRoute/Route-1797972339926.html>) at a 3074.55 RPM target started feeding at 3042.9, 3042.9 and 3000.0 RPM. The former 95% threshold allowed feed at 2921 RPM. The [motor log](<../Robot Hardware/ShotRoute/RR-1797972340425-ShotRoute_RED-705239058.log>) also shows unloaded readings above 3075. In attempt 3 two balls were near the rim at +1113 ms. Wheel dips alone did not separate the launches. No global PIDF or voltage change.

Fixed Shot Route uses 370 ms near speed before first feed and 180 ms on subsequent advances, with the wheel at or above target when each starts. The four-ball test uses the existing 250-tick Pollen pitch in RUN_TO_POSITION. A speed drop can interrupt a step early. Check Index start and Index pause events against the frames. The pitch limits travel but does not prove that one ball exited. Verify physical spacing and clearance with the robot.

### First powered chute volley, Dec 22

The operator observed three launches and three hits from four Pollen. The [CSV and frames](<../Robot Hardware/ShotRoute/Route-1797970444286.html>) cover a partial run ending ABORTED at 1470 ms after first feed. Keep the [operator observation](<../Robot Hardware/ShotRoute/Route-1797970444286-notes.csv>) separate from the Hub grade. The [mechanism log](<../Robot Hardware/ShotRoute/RR-1797970444827-ShotRoute_RED-1716192561.log>) counted only one wheel dip and shows two pauses for RPM recovery. The preceding pose and tag stayed near the start and audience side. The abort sample itself did not log a reason. The 73° trial commanded 3074.55 RPM and +14.59° turret, with 3000 RPM and +15.82° measured at first feed. The new trial uses 73.5° at the same target RPM to check entry depth. The [control guide](../doc/controls/controls.md#shot-route) lists the new feed limits. Retest four exits and actual scoring.

### Removable Pollen chute, Dec 22

The operator removes the external chute before firing. No presence switch or hardware interlock is mapped. At the fixed station, the operator sets aim with the chute off. Selecting a load parks the hood, engages the beds and commands zero motor power. LOAD waits for a settled pose and turret, zero reported flywheel speeds and unchanged belt ticks for 750 ms. During loading the software suppresses servo updates, intake, indexing and spin. An isolated A hold for 1 second confirms removal and initiates the existing load cycle. The operator checks physical clearance. Use disconnected power for direct hand access or jams. Verify externally guarded loading, bed motion and actual exits on the robot.

### Manual Pollen trials, Dec 22

The next [Red station log](<../Robot Hardware/ShotRoute/RR-1797968916999-ShotRoute_RED-1312694942.log>) recorded just one Pollen sample at 68305 ms. The entrance cleared at 68372 ms, followed by both Pollen bed sensors near 6–7 mm at 68434 ms. The two-vote rule withheld inventory. For shooting tests use the [fixed-station manual load](../doc/controls/controls.md#shot-route). The operator confirmed the bed may stay engaged during preload. A runs the normal disengage, reverse and re-engage cycle once for the whole declared load. The 1650 ms powered limit for four is an initial estimate from the 900 ms single feed and three more 250-tick spacings with margin. Wheel dips may miss closely spaced balls. Verify actual exits and enter the observed score.

### Shot Route intake after shot 2, Dec 22

In [the Red station log](<../Robot Hardware/ShotRoute/RR-1797967294083-ShotRoute_RED-1826485147.log>) the left entrance reported Pollen at 646466 and 646534 ms, then cleared at 646594 ms. The old code dropped both votes. The Pollen bed went from clear to 26 mm at 647002 ms while still in COLOR. Shot Route now finishes the original 100 ms vote after clearance, without sampling empty space or mixing crossings. A fresh bed edge during transport still determines the count. No threshold, conveyor, gate or storage timing changes. The earlier pickup at 624297 ms never crossed the left threshold (minimum 53.2 mm) and the right ramp remained unarmed. Center the next test over the left sensor. The desktop replay in CheckIntake passed. Physical retest pending.

### Fixed-station zero check after restart

With the operator confirming physical forward, Shot Route was restarted from the settled center. [Check-1797965882872.csv](<../Robot Hardware/ShotRoute/Check-1797965882872.csv>) and [Limelight comparison](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Pose-48-24-90/SingleZero-1797965882872.json>) show all four unloaded steps passed the original 2 deg gate around 1.5 s. Right +15.117, Up -0.835, Left -14.854, Up -0.352 deg. Keep the single-zero map. No permanent offset applied. The empty check only verifies the small-angle moves in this session. Preview the desired lane at rest and recheck alignment after intake. Load one ball per trial and confirm grades.

### Dec 22 - External chute and data by lane

Fixed and Red Drive stops support one Nectar or one/four Pollen. Hand-loaded singles use the selected hood, wheel and conveyor timing. The shared belt runs both tunnels. Check the other lane is empty before a single-type declaration. The Nectar tunnel capacity is three in the handover and four-ball mode stays Pollen-only. Telemetry shows the selected lane. Combined Route-{session}.csv preserves global attempt IDs. POLLEN-{session}.csv and NECTAR-{session}.csv contain only that lane. Camera paths are Route-{session}/{ball}/shot-{attempt}. A session may contain both lanes. New arrival selects Pollen again. Use the [controls](../doc/controls/controls.md) for selection, grading and log review.

### Manual READY Nectar

RT selects Nectar at a stationary calibration stop. Release the trigger, check the selected lane and wait for Manual READY. A one-second hold of A alone declares one Nectar independently of the sensor counters, using the normal single feed with bed release, reverse and re-engagement. The shared belt requires the Pollen lane empty. LT selects Pollen and the same hold declares four. A new external load still uses Down and LOAD. See the [controller guide](../doc/controls/controls.md).

### Red Nectar station 1, session 1797987184620, attempts 1-6

The [initial review](../Robot%20Hardware/ShotRoute/NECTAR-1797987184620-reviewed-1-6.csv) predates the driver clarification that the first ball scored and subsequent balls missed. Exclude these rows from per-ball accuracy calculations. The driver used D-pad Right to raise RPM. The first tap in GRADE produced RIGHT in the [raw session](../Robot%20Hardware/ShotRoute/NECTAR-1797987184620.csv). Corrected to MISS, direction unknown. Do not count both files or use these raw labels for yaw. Future results need driver confirmation. At (48,24,90 deg), hood 72, 3000/3025/3100 RPM at +28.39 deg then 3100/3125/3200 RPM at +25.39 deg. All reached speed by feed and dipped during feed. No validated setting. No saved frames for these attempts. Hub lacked an IPv4 route to 172.29.0.1 when checked.

### Nectar feed spacing at Red station 1

The driver reports the first Nectar scored on each timed run. Exact count per load is unknown. [Attempt 7](../Robot%20Hardware/ShotRoute/NECTAR-1797987184620.csv) used 3300 RPM, 72 deg hood and +25.39 deg CW. Minimum feed speed was 2314.3 RPM with the original continuous feed. The new timed, manually declared Nectar calibration feed caps power at 0.95, pauses below 96% speed or on alignment loss and requires 150 ms aligned at or above 98.5% before restarting. Stop after 1700 ms of commanded belt motion, 2500 ms in any one pause, 7500 ms elapsed in feed or 12500 ms from A acceptance. The log shows Nectar belt WAIT, RUN, DONE or TIMEOUT, powered time, wheel speed and belt ticks. No Pollen, intake, match or shooter preset changes. No automatic exit count. Physical spacing unverified.

### Red station 1 Nectar all scored, session 1797988666584

The driver reported all balls scored on the last completed Nectar attempt at the time of the message, before the next 3250 RPM shot. [Driver record](../Robot%20Hardware/ShotRoute/NECTAR-1797988666584-driver.csv) and [89 Limelight frames](../Robot%20Hardware/ShotRoute/NECTAR-1797988666584.html). Keep as the working Red audience reference at robot center (48,24,90 deg). Target 3180 RPM, hood 72 deg, turret +28.40 deg CW. Encoder +29.36 deg, 3300 RPM and 12.655 V at first feed. Conveyor power 95%. Two flights are visible near the opening at +1040 and +2161 ms. Actual ball count was not independently reported. The [raw log](../Robot%20Hardware/ShotRoute/RR-1797988667145-ShotRoute_RED-1003523866.log) shows 386 ms of belt power, a 756 ms pause, then 228 ms more power. The second pause timed out after alignment was lost with the encoder at +30.6 deg, although the wheel recovered. Retain TIMEOUT as the mechanism result and ALL_SCORED separately as the observed outcome. Do not count a TIMEOUT as a miss by itself. The current software labels this timed feed as a single even with multiple balls. No default changed.

### 2026-12-22 | Manual Shot Route preload and Red station 1
Fixed stations and Shot Route Drive at rest use LT Pollen / RT Nectar. With chute removed and both wheels stopped, hold Y alone in READY, STOPPED or GRADE to release only the selected bed and run its shooter and the conveyor at -25% for up to 400 ms. Release, B, timeout or loss of eligibility stops the pulse and re-engages the bed. Intake and opposite shooter stay off. No Y preload in CHUTE, TRAVEL or FIRING. Release all controls, grade any pending trial and wait for Manual READY. Hold A alone 1 s to start spin-up directly with beds engaged. No automatic second reverse on manual shots. A still works without Y. Chute declaration and quiet, aim, RPM and feed checks remain. Other modes keep their existing shot load.
Red audience Pollen (48,24,90) now starts at driver-requested 3245 RPM, hood 72 deg, turret +28.4 deg CW. Verify on hardware. Last raw session 1797988853393 was Nectar 3250.12 RPM, 72 deg, +28.39 deg. Keep separate from Pollen evidence (previous approved 3035/70/+14.58, sessions 1797982814412 and 1797982850989). Red stop 2 stays 3035/70/-9.49. No changes to drive, Nectar or match presets.

### 2026-12-22 | Continuous Y and optional hits
Supersedes the 400 ms Y pulse for manual Shot Route only. Hold Y alone continuously at rest in STOPPED or READY, chute off. Only the selected bed releases and the selected shooter and conveyor reverse at -25%. Release, B or loss of eligibility stops both and re-engages. Verify remaining load. A alone held 1 s at Manual READY repeats the last lane settings and feed selection at the same stop. Pollen supports one or four. Nectar keeps the timed feed. No mandatory GRADE. Optional left stick clicks count hits in READY on either lane, cycling 1 to 4 then 0 (single Pollen 1 then 0). BACK marks incomplete. Combined and lane CSVs share one row per attempt, blank hits mean unreported. TIMEOUT remains diagnostic. Driver Station totals are per lane for this session. B or travel resets the local setup. Both lanes now use bounded drift correction in stationary READY. Observed +2.0635 deg after Nectar 1797989697526, target +28.3906. No tolerance or drive changes.

### 2026-12-22 | Manual Nectar alignment
At (48,24,90) session 1797990467281 used +28.4311 deg CW. The five Nectar feeds measured +30.4102 deg (error +1.979). One E3 tick to +30.4541 deg (+2.023) blocked 23 A requests. Manual Nectar READY/CHUTE/FIRING now uses 2.10 deg for arrival and trim decisions at the default configuration. Pollen, unloaded checks and other modes keep 2.00 deg. Any nondefault ARRIVED_TOLERANCE_DEG override remains effective. No target, encoder zero, travel limit or RPM changes. The Turret line shows signed error and limit. Wait for Manual READY with A released after the 750 ms quiet check, then hold A alone until FIRING (1 s). Last completed feed was 3280 RPM, hood 64 deg, turret +28.43 deg. Driver subsequently adjusted speed and aim. Keep these distinct from preset values.

### 2026-12-22 | Red station 1 Nectar preset and brake recovery
Session 1797992275966, trial 6 at (48,24,90) fed at 3257.1 RPM with measured +20.70 deg. Saved target 3230.30 RPM / hood 64 / turret +20.14 CW for manual Red station 1 on RT. Result ungraded. Later STOPPED hood 68 / turret +20.14 was a servo check only, no RPM request. B registered at 262384 ms, 44 ms after the trial finished. All subsequent A presses were locked in STOPPED. A manual brake at the station saves both lanes, the current selection and prior feed choice. With chute off and controls released tap RB once to restore them in place. Verify load and wait for Manual READY. A needs a fresh 1 s hold. Never treat STOPPED servo edits as firing settings. Travel retries and CHUTE cancellation are unchanged.

### 2026-12-22 | Approved Red station 1 Nectar, session 1797993105884
The driver approved attempt 3 at Pedro (48,24,90), Red audience. RT preset for Shot Route and Shot Route Drive stop 1 is 3200.30 RPM, hood 71 deg, turret +20.14 deg clockwise. Replaces 3230.30 / 64 / +20.14. Measured at feed: 3214.3 RPM, +20.74 deg and 11.973 V. Timed Nectar feed with 0.95 conveyor power and 1700 ms powered budget. The original row stays PENDING because the driver approved the settings in chat without a numeric hit count. Approved record in Robot Hardware/ShotRoute/NECTAR-Red-48-24-Approved-1797993105884-3.csv. Pollen, Blue and other stations unchanged.

### 2026-12-22 | Shot Route Drive strafe start
RR-1797993518560-ShotRoute_RED-421223813.log. RB accepted at station 1. At 16954 ms X was 48.00082. At the 17843 ms stall it was 48.00471. Pinpoint showed less than 0.01 inch progress. FL/FR/BL/BR powers matched +0.37/-0.37/-0.37/+0.37. Sampled voltage 12.104 V to 11.383 V. All motors drew current. Drive wheel encoder wiring remains unconfirmed. This cannot distinguish mechanical binding from insufficient starting power. No progress on the earlier run at higher battery voltage either.
Shot Route Drive only: use a 0.40 Pedro path speed limit for lateral departures with |dx| >= 5 in and |dy| <= 1.25 in. Restore 0.30 at the first update after 300 ms or 0.25 in displacement, on braking or arrival. No automatic retry. Replay with recorded starting pose gave strafe -0.493 vs -0.370. Preserve any stricter previous path limit, restore the original on stop. No changes to Constants, TeleOp, 850 ms no-progress stop or B brake. Driver-only empty field test pending. If stalled again stop and inspect rather than raising the limit further.

### 2026-12-22 | Shot Route Drive 75 percent wheel limit
On RR-1797994094804-ShotRoute_RED-2073688169.log the first measured command was 49.3 percent, voltage dropped from 12.048 V to 11.069 V, and Pinpoint X changed only 0.0015 in before the stall brake. The driver requested 75 percent. For Shot Route Drive only, bound all four mecanum wheel commands to 0.75 by scaling the combined forward, lateral and turn request before the motor write. The lateral start uses a Pedro path fraction of 0.61 (replayed unscaled strafe -0.7521). A path fraction of 0.75 would have requested -0.9248. At 0.25 in motion or 300 ms revert to normal 0.30 path speed (~37 percent at the logged pose). Preserve the prior lower limit, 850 ms no-progress brake, B, path checks and no auto retry. Inspect the drivetrain before another attempt. Actual motion unverified. Shared Constants and driver TeleOp power are unchanged.

### 2026-12-22 | Direct 50 percent right strafe checked
See [drive review](../Robot%20Hardware/ShotRoute/Drive-review-1797994422500.md). Four stalled route attempts. Driver authorized a separate brief 50 percent test on the cleared field. Manual Mecanum command +0.5/-0.5/-0.5/+0.5 also gave effectively zero travel, about 4 A per channel and 10.59 V under load. No further floor pulses. Check physical wheel mapping, motor direction, drivetrain, roller layout and power before retrying. Encoder wiring unconfirmed. Use the stationary station 2 entry after manual placement. No new gamepad bindings.

### 2026-12-22 | Raised wheel test after battery swap
[Elevated check and log](../Robot%20Hardware/ShotRoute/Elevated-22.md). All four channels drew current when pulsed individually at +22 percent. Minimum voltage 13.468 V. Later sampled means LF/RF/LB/RB 0.539/0.284/0.509/0.693 A. Drive encoder counts stayed at zero, so rely on observation for physical mapping and rotation. The right rear merits inspection for drag. Field operation with the replacement battery remains untested. Original controller restored and verified idle. No control changes.

### 2026-12-22 | Elevated 22 percent repeat
[Comparison](../Robot%20Hardware/ShotRoute/Elevated-22.md#repeat-after-clearance). Repeat LF/RF/LB/RB means after 150 ms were 0.588/0.410/0.489/0.498 A. The high right rear reading did not persist. No individual fault identified. Minimum 13.223 V. Drive encoder readings still zero. No floor test or control changes.

### 2026-12-22 | Drive corners and forward rotation confirmed
The driver visually confirmed the [second elevated test](../Robot%20Hardware/ShotRoute/Elevated-22.md#driver-observation-after-repeat). Positive commands turned LF (E2), RF (C1), LB (E1), RB (C2) in that order with tire tops toward the shooters. Retain the V2 directions. Zero drive counts occurred despite wheel rotation and cannot establish a stall. Pinpoint uses separate pods. Actual roller layout, reverse rotation and loaded travel remain unverified.

### 2026-12-22 | Station 2 field move stopped short with replacement battery
[Field log and review](../Robot%20Hardware/ShotRoute/StationTwoOnce-1222.md). The single 50 percent capped right strafe stopped for no progress at 324 ms. Pinpoint X +0.013 in. Driver observed the chassis stay still and wheels barely turn. Sampled minimum 11.235 V and peak individual motor current 4.33 A. No arrival or automatic retry. Inspect loaded drivetrain and rollers before powered travel. Use fixed Shot Route 2 (60,24) after manual positioning. No binding changes.

### 2026-12-22 | Station 2 Red manual shooting
Driver placed robot at (60,24,90). Use Shot Route 2 (60,24) for the fixed start. Both fixed and guided stop 2 start Pollen at 3035 RPM, 70 degrees and model -9.49 degrees (earlier 3035 trials in Route-1797982850989.csv at station 1). Nectar uses the differences from the approved station 1 Nectar shot 1797993105884 attempt 3, adding 200.18 RPM rounded to a 5 RPM step, -1 degree hood and -8.20 degrees turret to the new model. Trial is 3160 RPM, 73 degrees and -1.74 degrees. Both are unverified at this station. LS increments volley_hits in combined and lane CSVs. Pollen volley /4, single Pollen /1, Nectar /3. Another click wraps to zero. BACK incomplete. Nectar preload_count 1 denotes the existing feed command, not a measured quantity. No feed timing changes.

### 2026-12-22 | Red station 2 Pollen approved settings
Driver approved session 1797998736948 attempt 3 at (60,24,90). Use 3010 RPM, 70 degrees hood and -9.49 degrees turret for Pollen. Supersedes the 3035 RPM trial. The controller recorded ABORTED after 4847 ms of feed and no hit count. Approval applies to the settings only. Raw row retained in POLLEN-Red-60-24-Approved-1797998736948-3.csv with separate preset_status. Installed preset still starts at 3035. Nectar unchanged.

### 2026-12-22 | Red station 2 Nectar approved settings
At (60,24,90), driver selected Nectar 3160 RPM, 72 degrees hood, -1.75 degrees turret. Session 1797998736948 attempt 10, feed RPM 3171.4. Score blank and result PENDING. Saved NECTAR-Red-60-24-Approved-1797998736948-10.csv with separate preset_status. Supersedes the 73 degree estimate. Installed defaults unchanged. Retain Pollen 3010 / 70 / -9.49.

### 2026-12-22 | Shot Route Main
Stationary Red selector for all 14 route centers, default station 3. In INIT tap D-pad left/right and release. Pinpoint reseeds from the selected center. START locks it for aiming and CSV station, start and goal. No driving. Stop before changing location. Use the Main controller card. This supersedes manual station 2 relabeling for new Main sessions. Main uses the approved station 2 settings and the station 3 estimates above. Separate legacy modes retain their existing defaults.

### Red station 3 Pollen saved setup | Session 1798000074624
Driver requested saving the current setup at (72,24,90). Attempts 6 and 7 both commanded 3090 RPM, 65 degrees hood and -49.99 degrees turret (counterclockwise). Four Pollen selected. Attempt 7 was paused with B and recorded ABORTED. No hit count was entered. Settings only, no inferred score. See POLLEN-Red-72-24-Saved-1798000074624-7.csv. Installed presets and Nectar unchanged.

### Station 3 saved settings with Hub voltage | Red (72,24,90)
For each saved setting retain the shot start, first feed and minimum sampled voltage with session and attempt. Keep hit counts blank when unreported. Controller defaults unchanged.

| Lane | Session / attempt | RPM | Hood deg | Turret deg | Start V | Feed V | Min V | Controller result |
|---|---|---:|---:|---:|---:|---:|---:|---|
| POLLEN | 1798000074624 / 7 | 3090.00 | 65.00 | -49.99 | 12.345 | 11.580 | 10.824 | ABORTED |
| NECTAR | 1798000909148 / 9 | 3030.00 | 67.50 | -39.24 | 13.411 | 13.179 | 12.467 | PENDING |

### Red station 4 Pollen approved | (84, 24, 90 degrees)
Session 1798001573553 attempt 1. Driver approved 3145 RPM, 66 degree hood, -45.61 degree turret. Voltage 13.136 V at start, 12.716 V at feed, minimum 11.851 V. Feed measured 3171.4 RPM and -45.79 degrees. Four Pollen selected, hit count unreported. Controller result PENDING preserved. See POLLEN-Red-84-24-Approved-1798001573553-1.csv.

### Red station 4 Nectar approved | (84, 24, 90 degrees)
Session 1798001573553 attempt 5. Driver approved 3120.82 RPM, 73 degree hood, -36.54 degree turret. Voltage 12.974 V at start, 12.764 V at feed, minimum 11.912 V. Controller logged ABORTED. No hit count inferred.

### Red Main | Nine-position calibration
Keep the original 14 IDs and fixed drive-off mode. Main now opens on station 5. Use 1–4 already sampled, then 5, 7, 9, 11, 14. Main now recalls saved settings at stations 3 and 4. Station 3 has large residuals in both bearings. Recheck center and heading before generalizing them. Future presets use planner geometry plus differences between measured commands and the planner at stations 1, 2 and 4, interpolated by X with clamped endpoints. At 1 the Pollen reference is the earlier logged 3035 RPM run, not the unverified 3245 preset. Voltage is recorded at start, feed and minimum without compensation. Estimates require field checks. Log repeated attempts and hits at identical settings for both lanes before using them to measure accuracy.

### Red station 5 Pollen saved | (84, 19, 90 degrees)
Driver saved session 1798002440674 attempt 8. Pollen command 3080 RPM, hood 67 degrees, turret -48.93 degrees. Voltage 12.646 V at start, 12.048 V at feed, minimum 11.672 V. Feed measured 3214.3 RPM and -46.93 degrees. Controller recorded ABORTED with four selected and no hit count. Settings only. See POLLEN-Red-84-19-Saved-1798002440674-8.csv. Installed default unchanged.

### Red station 5 Nectar saved | (84, 19, 90 degrees)
Driver saved session 1798002997328 attempt 1. Nectar command 3200 RPM, hood 71 degrees, turret -44.12 degrees. Voltage 12.594 V at start, 11.772 V at feed, minimum 11.392 V. Feed measured 3214.3 RPM and -45.26 degrees. Result PENDING, hit count blank. See NECTAR-Red-84-19-Saved-1798002997328-1.csv. Installed default unchanged.

### Red station 7 Pollen saved | (60, 19, 90 degrees)
Driver saved session 1798003456871 attempt 11. Pollen command 2990 RPM, hood 67 degrees, turret -8.08 degrees. Voltage 12.493 V at start, 12.292 V at feed, minimum 11.143 V. Feed measured 3085.7 RPM and -8.48 degrees. Controller recorded ABORTED with four selected and no hit count. See POLLEN-Red-60-19-Saved-1798003456871-11.csv. Installed default unchanged.

### Red station 7 Nectar saved | (60, 19, 90 degrees)
Driver selected session 1798003456871 attempt 14. Nectar command 3180 RPM, hood 72.5 degrees, turret -2.93 degrees. Voltage 12.493 V at start, 12.301 V at feed, minimum 11.681 V. Feed measured 3214.3 RPM and -1.27 degrees. Result PENDING with no hit count recorded. See NECTAR-Red-60-19-Saved-1798003456871-14.csv. Installed default unchanged.

### Red station 9 Pollen saved | (42, 19, 90 degrees)
Session 1798004267337 attempt 4. Pollen command 3085 RPM, hood 68 degrees, turret +21.90 degrees. Voltage 12.454 V at start, 12.240 V at feed, minimum 11.174 V. Feed measured 3171.4 RPM and +21.18 degrees. Controller recorded ABORTED with four selected and no hit count. See POLLEN-Red-42-19-Saved-1798004267337-4.csv. Installed default unchanged.

### Red station 9 Nectar saved | (42, 19, 90 degrees)
Session 1798004526829 attempt 17. Nectar command 3270 RPM, hood 71 degrees, turret +24.43 degrees. Voltage 12.393 V at start, 11.431 V at feed, minimum 11.431 V. Feed measured 3300 RPM and +25.18 degrees at (42.312,19.284,91.22). Controller result PENDING with no hit count. See NECTAR-Red-42-19-Saved-1798004526829-17.csv. Installed default unchanged.

### Driver-confirmed outcomes through station 9
Driver reports 100% hits for all settings selected and saved to date for Pollen and Nectar (stations 1, 2, 3, 4, 5, 7, 9). Use these as successful calibration points. This observation applies to saved settings only. It does not establish the number launched, a repeatability rate across all attempts or the accuracy of predictions at untested locations. Controller result and volley_hits remain as recorded. See Station-5-7-9-saved-minus-estimated.csv. Across six lane/station comparisons, mean absolute differences from the prior estimates were 40.83 RPM, 1.58 degrees hood and 3.335 degrees turret. Station 5 alone needed 8 and 12 degrees of turret correction.

### Red audience calibrated TeleOp | 2026-12-22
TeleopMech RED and Shot Route Main use RedShotMap for stations 1–5, 7, 9. Station 1 Pollen uses approved session 1797982814412 attempt 1, 3035 / 70 / +14.58. Main adopts the tested presets and uses interpolation elsewhere. Legacy fixed modes, autonomous and Blue keep previous plans. Red INIT Gamepad 1 D-pad taps select stations or default Match 0. Gamepad 2 A requests a shot at the current pose. Gamepad 1 A can drive. Use the calibrated turret scale, zero and encoder gate for tuned shots. Preserve match feeding and inventory. Mixed tuned shots aim sequentially. No automatic voltage correction. FIRST/RoboRoarLogs contains TeleopTuned_RED HIVE events.
See [data and validation](../Robot%20Hardware/ShotRoute/Red-map.md). Driver-reported outcomes apply to saved trials only. Validation is offline, pending live TeleOp testing.

### Shot Practice RED | two-controller data collection
See [controls and CSV schema](../doc/controls/controls.md#shot-practice-red). Separate practice mode. Hold G1 RB for the existing TeleOp intake with manual drive. Original intake sensor thresholds, gate, sorting, reversal, beds, motor powers, storage index and manual indexing stay shared. No automatic seek or drive macros. G2 A requests a stationary shot. Dual trial requires a shared calibrated aim, both encoder tolerances and both speed checks. Otherwise sequential. Station 9 nominal center +23.165 degrees is a candidate only. G2 confirms launches and goals per lane with X. Keep confirmed counts distinct from exit estimates and inventory. CSV sessions under FIRST/ShotPractice, plus mechanism logs under FIRST/RoboRoarLogs. Hardware validation pending.

### TeleopMech RED diagnostic run, Dec 23
G2 A while stationary starts a hive attempt. G1 A can drive. No binding changes. In FIRST/RoboRoarLogs use RR-*-TeleopTuned_RED-*.log. BUTTON records controller transitions. HIVE_TRACE samples at approximately 75 ms or on reason changes, including load and final state. Attempt 0 means no valid plan. Compare signed enc minus cmd to tol and settleLeftMs, then feed, belt command and ticks. ampsPNB is pollen, nectar and belt current in amps about every 250 ms where available. HIVE_LOW records new voltage minima during a plan. HIVE END with volts_feed=NaN requires checking feed flags and voltage availability. The 4 MiB run limit still applies.

### RED extended logging | 23 December
Local TeleopMech RED build. Shot log on Driver Station shows percent used, capacity and a restart reminder at 90%. Complete the volley, then STOP and reinitialize with the correct pose. Bindings unchanged. Only TeleopTuned_RED gets 16 MiB with at least 48 MiB free, otherwise it retains 4 MiB above the 32 MiB minimum. The last 24 runs are retained. Unchanged empty hive waits sample at 2 seconds. Active shot trace cadence is still 75 ms plus transitions. CheckRunCapacity verified the limit and cadence on desktop. Replay estimates of 68-86% fewer bytes reflect long empty periods and do not promise a shot count.

### 23 Dec 2026 | TeleopMech rear pickup | e31e8cd
G1 holds RB with sticks centered to seek. Release ends seeking and leaves intake on. G2 B brakes and cancels. While held, an unread crossing can return to READY after both raw entrances stay clear for 200 ms. A valid obstruction without a usable color for 900 ms permits one timed reject per hold (60% reverse for 700 ms). Keep clear of the roller. No inferred inventory, no drive during recovery. An obstruction present before arming can block seeking. Check Seek telemetry, stop and clear the mechanism with power off if necessary. RED records SEEK diagnostics at roughly 5 Hz during requests. Logging capacity up to 16 MiB. The deployed build also includes the 3069 RPM local nectar trial near (73.64,13.26,96.68). The offline fitted surfaces remain separate.

### Adaptive Shot Practice RED | 2026-12-23

Shares Shot Practice RED hardware, deployed intake, sorting, storage, belt, beds, dual-feed checks, turret and voltage source. No wiring changes. Start empty with turret forward at zero, travel +/-105 degrees. G1 station selector uses Pedro robot center, station 1 (48, 24, 90 degrees). A motion command ends a volley. Either B brakes. G2 distinguishes failed launches from launches with unknown results. Motor dips estimate timing. Drivers supply outcomes.

The practice writer saves session data under FIRST/AdaptivePractice including wheel speeds, belt, inventory, pose, heading, commanded and measured turret angles, voltage sag, sampled current, operator feedback and model revision. See [controls](../doc/controls/controls.md#adaptive-shot-practice-red) and [data interpretation](<../Robot Hardware/ShotRoute/AdaptivePractice.md>). The competition planner never loads practice checkpoints.

### Adaptive practice intake follow-up | 23 Dec 2026
Practice only. Continue roller for 160 ms on unresolved color. If blocked, allow a single forward retry from 450 to 600 ms. Two clear entrances for 200 ms rearm an unread crossing. Require verification after a 1.2 s color, 2 s bed or 1.5 s index timeout. Added intake.csv with sampled raw distances, bed edges and commands. No changes to sensor thresholds. The battery swap improved idle voltage, with dips still observed while driving. Check stationary pickup first. Optional saved pose restores center and heading only, with G1 Y in INIT if unmoved. Use a known station after repositioning. [Details](<../Robot Hardware/ShotRoute/AdaptivePractice.md>).

### Adaptive practice | second ball timeout, Dec 23
Station 1 session 1798062331867. COLOR_TIMEOUT despite fresh Pollen bed edges 52 ms apart. In the follow-up build practice owns its own clear timer, independent of seek, and can recover a physical Pollen placement from a fresh pair of bed edges on the closed Pollen path with no conflicting vote. Verify actual ball color when POLLEN_BED_PAIR_NO_VOTE appears. G1 releases RB, verifies counts and taps G1 A at rest after true timeouts. G2 A fires. No change to competition thresholds. Replay and regression tests passed. Field confirmation pending.

### Station 1 intake recovery | installed 23 Dec 2026
Driver reported two Pollen balls in the tunnel after session 1798062331867. Count changes alone cannot establish storage. First reversal seen on the belt encoder. Second placement missed due to a color timeout with belt still moving forward. Installed and read back APK F434940975D15303D8BB6045C750EBCAACDAEABDA1CC7722F2A84687CBE1CA13. Desktop replay now checks both bed release commands, -20% shooters and -100% belt for 400 ms even on RB release, re-engagement and 250 tick indexing. Intake CSV adds motor power commands, bed commands, measured velocities and encoder positions. These do not sense physical bed movement. Check placement visually in the next empty-start run. No automatic clearing or motor tests performed.

### Adaptive RED occupied Pollen bed | 23 Dec 2026
Session 1798063304655 had a normal first reversal. Both Pollen bed sensors initially read 6.4 mm on the second ball. A single Pollen entrance sample was followed by the right bed sensor clearing and retriggering while the left stayed blocked. The previous two-edge rule missed this event. The new practice-only rule requires existing Pollen inventory, initially covered sensors, Pollen entrance evidence, clear entrance, a fresh Pollen edge with both sensors covered again, closed Pollen path and no opposing lane evidence. It allows 450 ms after entrance clearance in that case. Check for POLLEN_LOADED_BED_EDGE in intake.csv. Exact 89-sample replay generated releases at 4622 and 7479 ms. Simulated full reversal and indexing passed. Actual second storage awaits a field run. No control binding changes. Installed and read back APK 7067677DCB42BCB1FE2A19C1DF30F9270128121ACB1E49753503F04C1C8499BD.

### Adaptive RED Pollen positioning | 23 Dec 2026
Session 1798063703775 at station 1 recorded P2 N0 with two bed release commands and two measured reversals. The operator saw Pollen still in the tunnel toward the shooter. The belt advanced 377 and 432 ticks from the immediate forward commands, above the 250 target. See the [field review](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798063703775/field-review.md>).
Adaptive Pollen only now brakes the belt for 150 ms on bed release and 150 ms on re-engagement. The 50 ms detection delay, 400 ms reverse at -100% belt and -20% wheels, and full-load skip remain. RUN_TO_POSITION starts at the braked count plus 250 with 50% cap, 10 tick tolerance and 1.5 s timeout. A 150 ms settle records bed distances and final travel. Servo commands are not position feedback. Check one ball visually before repeating. Nectar, match and shot load unchanged. New times and cap are initial estimates. Controls unchanged. Desktop recovery, stall, full-load, practice, shot map, intake and seek checks passed. Installed and read back APK DA125F0F25814DD935967DB999746A1E3730A08E975030EE6CD6455902429060. Physical seating remains unverified.

### Adaptive RED late bed sampling | 23 Dec 2026
Session 1798064282492 had three entrance crossings and three UNREAD_CLEAR resets. P0 N0 remained despite three physical Pollen. The Pollen servo command stayed engaged at 0.78 throughout. No reversal or position index occurred. After sampling ended the belt coasted an additional 143, 112 and 116 ticks. See the [field review](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798064282492/field-review.md>).
Adaptive practice now stops motors on the existing unread schedule and holds VERIFY_BED for up to 400 ms of additional bed readings. Fresh Pollen evidence can start RELEASE without another powered approach. BED_UNCONFIRMED locks intake and shooting until verification. A lock or an increased count is the cue to release G1 RB. Test one ball from empty. No change to match, shot timing or servo endpoints. Replayed recorded first pickup through cutoff then tested simulated late success, timeout, RB release, conflicting evidence and overlap. Physical result unknown. Installed and verified APK 1846061FCE192D890F54759A727E4331C6938D5062CD71347ED38F7CE312C232.

### Adaptive RED paired entrance | 23 Dec 2026
Session 1798064793096 recorded a physical Pollen pickup with all 108 samples in READY. Minimum left and right distances were 59.6 and 31.5 mm. No bed release was requested. See the [field review](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798064793096/field-review.md>).
Adaptive intake now also checks for both entrance distances below 65 and 33 mm after a clear baseline of at least 70 and over 33 mm in READY. PAIRED_ENTRANCE starts normal voting and transport. No count from entrance alone. Diagnostic READY bed readings every 200 ms do not arm edges. Replaying 855 waiting samples across seven files found one new event at 3915 ms in this run. Thresholds fitted on this trace. Test one ball from empty with a clear entrance before pickup. Match and Shot Route unchanged. Installed and read back APK 3DF59BD1AA5E483C855CD6B8EF089DD990D99918E549F855206A69FDBE3E74EB. Physical outcome pending.

### Adaptive RED Pollen index comparison | 23 Dec 2026
[First pickup](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798065416216/field-review.md>) and [second pickup](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798066339489/field-review.md>) stored correctly per operator. The 250-tick target yielded 252 and 247 ticks. The second pickup went from P1 to P2, with 425 ms reverse and 11.34 V minimum sampled during transport. No shots or model updates.
G1 LB during INIT in Adaptive Shot Practice RED toggles the automatic Pollen index between the 250-tick default and a 200-tick trial. The value is fixed at START for this session. Compare POLLEN_STORAGE in events.csv to settled POLLEN_INDEX_TICKS_* in intake.csv. No change to Nectar, manual index, shooting, match or full load skip. Desktop checks passed and installed APK verified as F4CF06020981EF431BD4F6ACDF58E780BE2FDABC24FBB28694A6D2A26F1F7CF1. Physical clearance at 200 ticks remains unverified.

### Adaptive RED fourth Pollen with one sustained bed crossing | 23 Dec 2026
[Full sequence log](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798067087180/field-review.md>) recorded P1 through P3 with 194, 195 and 192 ticks at the 200 setting. Physical P4 was missed. Right sensor reached 6.4 mm, left went from 68.6 to 47.2 mm. BED_UNCONFIRMED prevented fourth release. No shooting or model update.
Adaptive P3 N0 now permits POLLEN_FOURTH_HELD_EDGE after a Pollen entrance observation, both beds initially clear on that lane, one fresh close crossing sustained within 20 mm for 40-150 ms and the other side moving at least 15 mm closer to within 55 mm. Requires a clear entrance and no conflicting evidence. Travel settings and controls unchanged. New decision_ms column in intake.csv. Tests covered mirrored and negative cases. A 241-row desktop replay with the first reversal onset adjusted by 17 ms to accommodate the older post-write timestamps recognized P4 at 43704 ms. Actual release and placement await another empty-to-full run. Installed APK verified as 8B8ACFFACA0143C64ED7BD66BF1BAF77CF430D332A0C326F717E250EF6C9B9C1.

### Adaptive RED full Pollen run | 23 Dec 2026
[Successful four-Pollen reference](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798067595060/field-review.md>). Operator confirmed the full sequence. One G1 RB hold, no inventory edits. At 200 ticks, measured advances were 194, 191 and 196. P4 used POLLEN_FOURTH_HELD_EDGE at 16579 ms with 43.4 / 6.4 mm. Release, 407 ms reverse, re-engagement and POLLEN_FULL_SKIP_INDEX completed. P4 N0 at idle. Minimum sampled voltage 10.872 V on pickup two. No shot. Keep 200 as the working practice reference for repeat tests. The INIT default remains 250 and G1 LB selects 200.

### Adaptive RED default 200 ticks and Pollen vote timing | 23 Dec 2026
Automatic Pollen storage now starts at 200 ticks per Adaptive Shot Practice RED session. G1 LB during INIT switches to 250 or back to 200. No change to match, manual index, Nectar settings, shot control or capacity skip.
[Session 1798067869860](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798067869860/field-review.md>) locked RB after two placements at 193 and 194 ticks. Third pickup started with blank RGB, then Pollen twice 88 ms apart across the vote boundary. One bed crossed while the entrance cleared. Give the first Pollen reading a full vote window and accept a fresh Pollen edge in the same poll as the confirmed vote. Replay produced P3 at 12681 ms and release at 12754 ms with the earlier successful P4 sequence preserved. Real placement pending. Desktop checks passed. Installed APK verified as D5F107FC088463CF1773313ED1737C48CB79ADF54D212595686D9E03A46F65BC.

### Adaptive RED Pollen launch counter | 23 Dec 2026
[Station 1 volley](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798068303811/field-review.md>) had four driver-confirmed launches, HIT HIT HIT SHORT, 3035 RPM, hood 70 degrees and turret +14.55 degrees. Voltage was 12.052 V at A, minimum 10.492 V in LOAD, first feed 11.091 V. The previous detector counted three. The 12.033 second timeout kept the model at revision zero. The likely second exit lost 257 RPM but the encoder rate drop was 98 ticks/s, below 120.
Only Adaptive Shot Practice RED enables AdaptivePollenDip. The Pollen launch estimate uses sustained measured RPM loss plus position-derived slowdown and forward belt travel with existing startup and refractory guards. POLLEN_DIP in events.csv records evidence and the Driver Station shows estimated launches. G2 still grades each ball and confirms with RT. No Nectar, match, autonomous, aim or speed changes. Trace replay found 4 candidates on this run and 3 each on two earlier reported four-launch traces. Offline tests passed. Verify live at Station 1 with four Pollen, checking the launch estimate and remaining inventory against actual exits. Installed and verified APK 5A27A807FDC59DE11F1E219C795D968042F51AB16464C4D38F01CDF2CC903232.

### Adaptive RED off-center Pollen pickup at all four counts | 23 Dec 2026
[Session 1798069126568](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798069126568/field-review.md>) stopped with one physical Pollen, P0 and BED_UNCONFIRMED before storage. One Pollen vote, left 9.63 then 13.84 mm after 62 ms, right 88.46 to 57.16 mm. Adaptive Shot Practice RED now accepts the held crossing on pickups one through four when N0. The opposite sensor must approach by 15 mm to within 55 mm or 25 mm to within 60 mm. Existing entrance, timing and conflict checks remain. POLLEN_HELD_EDGE on balls one to three, POLLEN_FOURTH_HELD_EDGE on four. The default is 200 ticks, with index skipped on full. No control changes. Replayed readings, mirrored and negative tests passed. Physical seating needs verification from empty. Installed APK verified E76AA867C78C1D88682E33C3D0E40A1D61AD3F52A69596E8EDDC89498EBA0039.

### Adaptive RED encoder correction before Pollen feed | 23 Dec 2026
[Station 1 P4 timeout](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798069508849/field-review.md>). Four stored correctly. G2 A triggered LOAD and spin-up, aim was +14.60 degrees vs +17.23 to +17.62 measured. Zero feed and zero launches. RT without labels, STOP UNCONFIRMED. Model unchanged.
Only Adaptive Shot Practice RED Pollen-only volleys can apply one opposing servo adjustment before first feed at rest near target RPM. Correct stable errors above tolerance up to 3.5 degrees after 300 ms, at most 2.5 degrees of adjustment. Wait at least 750 ms and require the original angle, speed and dwell checks. TURRET_TRIM logs evidence. Replay against the desktop harness requested -2.5 degrees at 5.240 s. Mechanical response still needs testing. No change to shot settings, match controls, Nectar, feed limits or mixed volleys. Installed APK verified E313BA34094FD436E37C50110CD05345F70FF6FF39F6899D64631B0608920263.

### Adaptive RED Pollen turret follow-up | 23 Dec 2026
[Station 1 retry](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798069988371/field-review.md>) P4, zero launches. Aim +14.580, encoder +16.655, trim -2.075, encoder +16.699. Measured error +2.119 held the feed for the rest of the 12.051 s attempt. No change to the model.
Adaptive RED Pollen-only uses the bounded Shot Route correction sequence before first feed. One 1 degree follow-up for persistent same-side error and one backoff only on measured overshoot after step two. Each step settles for 750 ms minimum and requires 300 ms stable error to adjust again. No change to 2 degree gate, limits, RPM, hood, storage or other modes. Driver Station shows the trim count and timeout detail. Desktop replay of this trace requested the follow-up at 6.392 s. Live response pending. Installed APK verified FC235CF7F9C99A395B1071C5B72DDFE70FA17F16938130AD0028987FB14198A4.

### Station 1 Pollen | two trims and four launches | 23 Dec 2026
[Session 1798070295888](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798070295888/field-review.md>) confirmed SHORT HIT SHORT HIT. Two trims put the measured angle at +16.17 for +14.58 commanded at first feed. 3035 RPM and 70 degree hood. Voltage 11.733 V at start, 10.068 minimum during preload. Three automatic counts, probable missed second at 9.533 s after 106 ticks. P0 after RT. TIMEOUT and INTERRUPTED, model unchanged. Short-travel alternative tested offline only. No code or control changes.

### Station 1 Pollen | higher-voltage repeat | 23 Dec 2026
[Session 1798070611522](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798070611522/field-review.md>) confirmed LONG HIT SHORT LONG, 1/4. RB reached P4. Start 13.407 V, first feed 13.005 V at 3129 RPM against 3035 target. Two feed intervals moved 579 and 426 ticks including coast. Turret drifted past 2 degrees after feeding began. G2 Y manual end, RT saved, P0. One dip in live log and in the offline shorter-travel replay. Model revision 1 learned -1.25 RPM locally, no voltage or timing change. No deployment.

### Station 1 single Pollen bounce | 23 Dec 2026
[Session 1798070828116](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798070828116/field-review.md>) G2 confirmed BOUNCE. 3033.83 RPM commanded, 3257 at first feed, then 2957. Start 13.223 V, minimum 11.995 V. Two trims, +14.56 commanded, +15.56 measured at first feed. Zero automatic launches, one actual. Wheel speed stayed above the 2928 RPM dip cutoff. Manual end, revision 2 spatial correction -6.25 RPM total. Alternative offline replay caught this exit but still missed three on the previous four-Pollen run. No code or control changes.

### Adaptive RED Pollen RPM regulation and wheel tests | 23 Dec 2026
[Six measured trials and raw CSVs](<../Robot Hardware/ShotRoute/PollenBench/README.md>) at 3030 RPM unloaded. All six coasted to zero. Original 1.53 / 0.15 / 0 / 14.08 averaged 3225.9 RPM from 2.5 through 5.5 seconds. Selected 3.20 / 0.075 / 0 / 13.45 averaged 3035.4. BENCH uses these Pollen gains for Adaptive RED forward shots starting at 12.6 V or higher. The crossover is provisional. Default gains remain below that or on invalid voltage. Original gains restored at volley end. No match, reverse preload, storage, drive or Nectar tuning changes.
The feed guard blocks Pollen over 102 percent. A bounded velocity request correction reduces persistent overspeed. A stable Pollen-only BENCH shot may qualify after 150 ms instead of 370 ms. Trial B2 replay shows speed readiness at 2481 ms vs 2830 ms, excluding preload and aiming. No live loaded validation yet. See POLLEN_PIDF and p_velocity_cmd_rpm. Dip checks include measured speed loss and guarded short advances. Single bounce replay detected 1/1. Fastest four-ball replay still detected 1/4. Keep driver review authoritative. New test logs and guide in ShotRoute, driver diagrams refreshed. Temporary OpMode excluded from final APK. Installed and verified 341FF2EE0850B936BE70D843280BD987843E3ACF59ABE40D2E07C2C33EE97BA4.

### Adaptive RED Pollen short feed pulse | 23 Dec 2026
[Session 1798072023882](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798072023882/field-review.md>) G2 confirmed FAILED with P1 remaining. BENCH at 12.799 V. 3029 target, typically 2957-3000 until late. Aim error changed from +1.998 to +2.043 after only 51 ms of belt power. Timeout at 12 seconds kept revision 2.
Adaptive RED Pollen-only now permits pre-feed correction above 1.8 degrees at 95 percent wheel speed, still enforcing 2 degrees at release. BENCH may raise the motor request after 2.2 seconds of spin and sustained underspeed, limited to 30 RPM per step and 60 RPM or 2 percent total, whichever is smaller. Initial feed still needs full speed. Replay requested the increase at 3.671 seconds and trims at 4.244 and 5.336. Real response pending. No intake or map changes. Installed APK verified 837FE7A946507FC995729CEAC6AB72B1F1D95273AB80E5968EDD7E580A9BB988.

### Adaptive RED turret encoder and feed | 23 Dec 2026
[Retry 1798072411596](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798072411596/field-review.md>) reached 3043 RPM for 3029 requested, no launch. Belt moved 318 ticks across 296 ms of pulses when the error toggled 1.974 to 2.018 degrees. Preserve 2 degree start and restart. During uninterrupted feed only, allow one E3 tick from the frozen starting reading. Keep strict model training checks.
[Turret-only tests](<../Robot Hardware/ShotRoute/TurretBench/README.md>) across +/-92, +/-105 command limit. Matched 30 moves improved from 1.940 to 0.739 degrees mean absolute error. 52 reversal moves gave 0.763 degrees, 50 within 2 degrees. Servo settling was not uniformly faster. Adaptive Shot Practice RED Pollen alone now latches a direction-dependent pulse offset, permits residual trims while the wheel accelerates and logs TURRET_APPROACH. Keep the 750 ms minimum. No compensation extrapolated beyond +/-92. Real loaded release and scoring still need validation. Updated controller guide and replay checks. Temporary test modes removed. Installed APK verified 6F4DABE294D0D455F531ABD5094031A0611692C87E345CA7DE76C9DCB7055855.

### BIOBUZZ V5 | 23 Dec 2026
[version-5](https://github.com/FTCRoboRoar30449/BIOBUZZ_2026/tree/version-5) resolves to 5ef8c9fe4ae08d6b66c1a876e3bb1a59b7a059b2 on refactor/robot-structure. Verified installed APK SHA256 BB50370B7817F43084697DB6E868C1B01EEB989031BC8C7E181DC363F6E9D5C8. Hub idle, no warnings. No drive commands during calibration. Bench modes excluded. [V5 calibration results](<../Robot Hardware/ShotRoute/TurretBench/V5.md>) and [PIDF trials](<../Robot Hardware/ShotRoute/NectarBench/README.md>).
Adaptive Shot Practice RED only. Pollen aims during preload. 41/41 turret-only moves within 2 degrees. Default 200 tick storage uses P16 at 50 percent power, check after 400 ms and restore prior tuning. COMBINED gains apply at start voltage 12.60 to 12.90 V. Pollen 3.2 / .125 / 0 / 13.35 and Nectar 3.2 / .135 / 0 / 13.95, independent wheel request telemetry and regulation. Retain 60 percent assist. Empty combined validation achieved dual speed 3598 ms after second wheel start, six indexes 198-204 ticks. Two false Nectar estimates rejected in replay. Actual loaded recovery and dip counts require field validation, particularly close Pollen spacing. Confirm all grades with G2 RT.

### Adaptive RED Pollen index entrance | 23 Dec 2026
[Session 1798075295235](<../Robot Hardware/ShotRoute/AdaptivePractice/Session-1798075295235/field-review.md>) recorded P1 N0 and nine blocked shot requests after a shallow 42.79 mm left entrance reading queued a second transport during indexing. The practice patch discarded the isolated event in replay and returned READY with one Pollen. Physical retest pending. Post-V5 APK installed and verified, tag unchanged. SHA256 1D9A522D92F4FD1D4A12FA694204412EC45C9EDEC5ED71A164ECAD36E3BBE59D.

### Adaptive paired-bed recovery | 25 Dec 2026
Adaptive Shot Practice RED now retains entrance color evidence through a short unread crossing for both Pollen and alliance Nectar. Recovery requires both entrance distances clear, fresh clear-to-blocked transitions on each sensor of the selected bed, and 150 ms of consecutive paired blocked readings. Missing or invalid bed samples reset the dwell. Opposite-bed crossings, conflicting colors, disallowed routes and capacity limits block this recovery. Existing single-edge Pollen paths remain available. The original 400 ms stopped verification window is retained. Confirmation logs LATE_POLLEN_STABLE_PAIR or LATE_NECTAR_STABLE_PAIR and starts bed release directly without additional forward transport. Only one inventory event is emitted.
The Pollen trace from Session-1798237427502 and a lane-mapped Nectar version pass, along with the existing intake recovery checks. Nectar replay is synthetic and both lanes require physical validation. No controller binding changes. Hold RB through storage, release at FULL or fault, and verify actual bed inventory before G1 A acknowledgement.

### Dip diagnostics and operator lane confirmation | 25 Dec 2026
Adaptive Shot Practice RED preserves a Pollen speed reference and pending dip across feed pauses no longer than 250 ms. Existing replay and false-exit tests pass, including a new pause/resume case. Recent Pollen CSV replays remain 3/3, 0/0 and 1/1 baseline/updated estimates in sessions 1798243447504 attempts 1/2 and 1798244309564 attempt 2. These replays do not recover the operator-reported missed launches. Do not claim complete automatic counting. Nectar detection thresholds are retained to preserve the successful N2 result. POLLEN_DIP_CHECK and NECTAR_DIP_CHECK record candidate and confirmation evidence, wheel/reference speed, encoder drops, belt travel and acceptance guards.
While firing a single active lane, G2 right stick click explicitly confirms that the currently feeding lane is physically empty. Only use after observing every ball leave that lane. The control requires a live feed anchor and stationary chassis. It sets that lane inventory to zero without inventing automatic dip exits. A sequential volley may then advance using normal aim/speed checks. It grants up to 12 more seconds for completion, capped at 24 seconds from volley start. MANUAL_LANE_EMPTY records accepted or rejected confirmation. During review the same button still means launched with unknown score. Grade all actual results, including missed estimates, then RT save. Manual override with an estimate mismatch excludes timing-based model evidence through the existing reliability checks. Physical validation remains pending.

### Nectar short entrance routing | 25 Dec 2026
User preference applies to all future work. Do not commit or push to Git until explicitly asked. Robot deployments requested in this session remain authorized.
Session 1798246208986 counted P2 correctly, then saw one Nectar entrance vote at decision 43197 ms. The splitter remained closed because normal voting needs two samples. No bed arrival followed and BED_UNCONFIRMED stopped intake. Operator confirms the Nectar gate failed to open. There were no shots in this imported session.
Adaptive RED now commands the Nectar splitter on an active entrance crossing with an unambiguous alliance Nectar reading, available capacity and a permitted route. If the entrance clears after this single reading, enter normal Nectar transport and refresh the existing gate hold. Bed evidence remains required for counting. No-color, opposing-color, mixed-color, Pollen-only route and full-Nectar cases cannot take the single-reading Nectar route. A Pollen-only or simultaneous bed crossing on this route stops with BED_LANE_MISMATCH. Existing dual-vote handling and Pollen storage remain. NECTAR_ENTRANCE_GATE and NECTAR_SHORT_CROSSING_ROUTE record the new actions.
The intake regression subset passes, including the exact entrance samples with a synthetic later Nectar bed arrival, wrong-color/capacity/route cases, lane conflict, prior recovery and Pollen indexing. Physical Nectar transport needs retesting. A replay cannot reconstruct the bed readings the corrected physical gate will produce.

### Nectar-only prefeed turret correction | 25 Dec 2026
Session 1798246861024 stored N2 with the Nectar entrance gate fix. The operator reports wheel spinning but no forward feed. Logged N target about 3200.68 RPM was reached. Feed remained zero because command +20.003 degrees measured +24.26 to +24.30, ending TIMEOUT with Waiting for turret, +4.30 degrees, no trims. Stored balls remain physically unlaunched.
Adaptive RED now permits the bounded encoder correction before first feed in Nectar-only attempts. Previously all correction eligibility required Pollen-only. Nectar accepts stable errors up to 5 degrees for correction, retaining the existing first step capped at 2.5 degrees, one 1-degree follow-up, one overshoot backoff and at most three steps. Normal Pollen correction limit stays 3.5 degrees. All commanded pulses remain within +/-105 degrees, each step must settle and the original firing tolerance remains. Correction is disabled once forward feed begins, while moving/loading, for mixed initial volleys and when both lanes are armed. TURRET_TRIM logs each correction.
CheckAdaptiveNectar.java replays the recorded encoder error for both signs and requests the first trim at 2246 ms in the desktop harness. Stuck feedback, excessive error, ineligible state and synthetic convergence checks passed. Build passed. Physical response needs validation. User has pressed STOP. Keep code local, no Git push without explicit request.

### Nectar slow response final trim | 25 Dec 2026
Session 1798247797627 stored N2 correctly. Nectar reached target speed but forward feed stayed zero. First aim trim -2.5 degrees requested at 2012 ms with error 3.903; second total -3.5 at 3088 ms with error 3.991. Error slowly fell to 2.67 degrees at 12-second timeout, still beyond the normal 2.1-degree Nectar gate. No launches or confirmed outcomes. P0 N2 remains physically loaded per failed-feed report.
For Adaptive RED Nectar-only prefeed correction, a third same-direction 1-degree step is allowed only after at least 0.5 degrees of measured convergence relative to the first error, at least 1500 ms after the second move and the existing stable-error dwell. Maximum three steps, total trim up to 4.5 degrees. If the encoder has not responded, no third same-direction step occurs. A measured overshoot can instead use the existing bounded backoff. Pollen logic and Nectar feed tolerance remain unchanged. Commands remain within +/-105. No correction while feeding/moving/loading.
CheckAdaptiveNectar replays both failure traces and both signs. The slow-response trace requests the third step at 4728 ms; synthetic and stuck-feedback cases pass. The physical response after that extra step remains pending. Operator pressed STOP. Keep updates local and deploy only to robot, no Git commit or push.

### Adaptive intake color frames | 25 Dec 2026
Session 1798248362180 counted one Nectar and one Pollen before a second Nectar jammed at the gate. All classified colors were zero throughout that 1.2-second blocked entrance, ending COLOR_TIMEOUT, P1 N1. Left distance was 26-41 mm within its read window. Right was about 24-32 mm, beyond its 20 mm routing gate. No fresh bed arrival occurred. No raw channel values were available in the old intake CSV to explain the unknown hue.
Adaptive intake now reads a combined NormalizedRGBA frame per sampled sensor instead of separate red, green and blue calls. Convert to 65535-scaled channels and keep the existing maximum-normalized HSV classification and all thresholds. During an active crossing the right sensor may sample to 40 mm for raw diagnostics only. Routing still excludes samples outside the existing right routing threshold. Intake arming, stored counts and Nectar single-reading gate behavior remain unchanged.
INTAKE_COLOR_FRAME events record distances, scaled RGB, channel sum, normalized HSV, classified result and sampled flags for both sensors, at most once per 100 ms during collection and additionally on a fault. A zero class with sampled=false differs from a sampled unknown. Use empty, Pollen, Red Nectar and Blue Nectar measurements under current lighting before changing hue, saturation or gain. This update does not prove detection of the jammed ball. Mechanical position and sensor visibility still need physical confirmation. Build validation required before deployment. Keep changes local, no Git commit or push.

### Red Nectar glancing-color fallback | 25 Dec 2026
Session 1798250152925 confirmed two Nectar launches with two detected exits, EMPTY and a saved review (one scored). Operator reports the subsequent first Nectar counted, second Nectar jammed. Logged second crossing ended COLOR_TIMEOUT with N1. Raw samples show left hue 46-56 degrees, saturation about .49-.54 and level 464-533 while inside 37-44 mm; Red Nectar classifier range is 15-35 degrees. Right sampled hue around 158-160 at 29-33 mm appears dominated by the ramp and remains outside its routing window.
Adaptive Practice now uses AdaptiveIntakeColor as a provisional left-only Red Nectar fallback on two consecutive active near samples no more than 200 ms apart. Require previously unknown class, finite 0-50 mm distance, hue greater than 35 through 60, saturation at least .45, normalized value at least .5 and 65535-scaled channel sum at least 300. Preserve existing known classes, reset evidence on nonqualifying samples and retain all bed/count/capacity checks. This adjustment is limited to Adaptive practice. It does not make a ball count before reaching the bed. Test class AdaptiveIntakeColorTest replays the observed values and stale/dark/far/inactive/conflicting-class cases. Physical false-routing and pickup validation remain pending.
Operator pressed STOP. User requires no Git commit or push until explicitly requested. Build and robot deployment records follow.


### Prepared turret calibration in progress | 25 Dec 2026
See [live retune records](<../Robot Hardware/ShotRoute/TurretBench/Retune-2026-12-25/README.md>). Adaptive-only staged clockwise inverse-map aiming and encoder recovery are being tested. Empty encoder sweeps cover +/-92 with command clamp +/-105. Powered N selected-lane run1798257728037 acquired all7 targets within its unchanged2.1-degree running gate; median5036ms, no later excursion. Acquisition uses1.5 degrees plus a500ms bounded-spread window and freshness150ms. No encoder-zero changes are made to hide aiming error.
Combined-load testing exposed a repeated Pollen wheel slowdown on negative turret motion, most recently385.7RPM at about5.97A with N and conveyor still running. Protection stopped all motors. Static clear/free inspection was confirmed by the user. A stationary negative-angle test is pending to separate position from motion effects. The complete powered sweep is not yet accepted. Drive has not been run. No Git commit or push. Temporary bench APK currently installed; final production APK and deployment verification remain pending.


## Controlled pulse comparison: physical slowdown confirmed (2026-12-25)
User confirmed the Pollen wheel turned normally facing forward but barely moved in the second pulse at negative turret angle. This is physical slowdown, not merely missing encoder feedback. Root cause remains unproven.
Latest complete controlled test: feedback-run-1798264501325.csv, metadata and summary JSON in this folder. Turret raw command -90 degrees, all other motors OFF, Pollen open-loop 20%, two one-second pulses per state. BOTH_SPINUP moved 2/4 encoder ticks; P_ONLY_SPINUP 21/5; P_ONLY_FEED 37/10; BOTH_RETURN 28/34. Peak RPM 42.86..171.43; max current 1.84 A. Both measured hub supplies stayed >=12.961 V. Changing inactive Nectar hood and bed did not restore normal forward performance. Prior controlled forward 3-second pulse moved 707 ticks, peak642.86 RPM; same-run negative pulse only8 ticks, peak42.86 RPM (feedback-run-1798263571046.csv).
Do not conclude a specific wire/contact/hood fault from these data. Stop further powered negative-angle tests pending physical inspection with power OFF. Do not increase PIDF to force motion. Early powered-load tests lacked explicit hood/bed/gate setup and cannot validate production gains or a loaded turret inverse. Candidate low-voltage PIDFs and prepared turret changes are NOT accepted or ready for normal shooting. Temporary diagnostics currently remain installed; final production cleanup/build/readback verification is pending. No drive commands, Git commit, or Git push performed.


### Campaign A restart | 26 December 2026
User confirmed empty, clear and powered up. ADB device7c39aa9f19f0a212 connected, Dashboard stopped with no warnings/errors; installed APK pulled and verified SHA256 f044fc07a5208490e431b9c64a27c84580e6c687307a40c376474e1da86ad5f9. No new code deployed; no drive commands.
One-second Pollen open-loop20% pair1798341288339: forward115 ticks/peak385.71RPM, negative1 tick/peak42.86RPM, supplies>=12.524V. Operator reports BOTH PULSES LOOKED NORMAL. This conflicts with interpreting current encoder differences as physical slowdown; preserve this observation alongside yesterday's different observation, not as a resolved diagnosis.
Longer three-second pair1798341363269: forward544 ticks/peak514.29RPM/peak1.421A; negative1 tick/peak42.86RPM/peak1.611A; supplies>=12.493V. Completed normally and Dashboard confirmed stopped by host. Operator observation of longer comparison is pending. No further powered test until that observation is reviewed; do not escalate PIDF or accept loaded fit. Current cause remains unresolved.
Raw CSVs, metadata, summaries and host logs archived in Robot Hardware/ShotRoute/TurretBench/Retune-2026-12-26. No Git commit/push.


### Physical confirmation of repeat | 26 December 2026
Operator confirms Pollen wheel hardly rotated when turret turned left during repeated three-second20% open-loop pair1798341503437. This resolves the visual ambiguity for this repeat: physical slowdown agrees with encoder536 ticks forward versus12 left, peakRPM514.29 versus42.86; max current1.450 versus1.702A; both hub supplies>=12.454V. Same motor power command and known hood/bed setup in both phases, no PIDF velocity loop, no drive or other motor power. Root cause remains unconfirmed: mechanical resistance/contact or angle-dependent motor power-path fault are candidates, not diagnoses. Healthy hub readings do not rule out local connector/wire voltage loss. Do not fit loaded settings or raise gains/power to force this condition. Test ended stopped. Next: power OFF with turret at left; inspect/gently check Pollen wheel rotation at that position without forcing turret; inspect wheel/hood/belt contact and wire/connector strain. Re-establish physical readiness before further powered motion.


### First successful repeat | 26 December 2026
At user request, identical three-second20% forward/left pair1798341837607 completed normally. Forward523 ticks, peak471.43RPM/max1.374A; left521 ticks, peak514.29RPM/max1.345A. Both supplies>=12.437V. Encoder movement and current are now comparable; robot stopped afterward. This is a successful low-power repeat, not proof of repaired root cause, loaded PIDF correctness or full-range reliability. No code changes between failed1798341503437 and successful1798341837607 tests. Ask operator what physical adjustment occurred; cause and repeatability remain to establish before M1 closure. No drive, Git or deployment actions.


### Operator adjustment identified | 26 December 2026
Operator reports: freed electrical cable a bit before successful pair1798341837607. No software change. Cable strain is the leading explanation for the previous angle-dependent slowdown, but data do not distinguish mechanical cable drag from electrical power-path/contact effects. Inspect/secure adequate slack throughout intended travel with power OFF before declaring a durable repair. Repeat bounded comparisons, then validate wider angles and progressive combined loads. Do not mark M1 passed solely from one successful pair.


### Cable-adjustment confirmation repeat | 26 December 2026
Repeat1798341971044 after cable slack adjustment succeeded: forward539 ticks/peak514.29RPM/max1.454A; negative517 ticks/peak471.43RPM/max1.406A; both hub supplies>=12.415V. Two consecutive three-second20% matched forward/left comparisons now succeeded with no software change. Robot stopped normally, no drive commands. Cable strain remains leading cause; exact drag versus electrical mechanism unproven. M1 advances BLOCKED to IN PROGRESS, not PASSED. Pending: power-off durable cable routing/strain relief, broader-angle low-power validation, then gradual loaded validation. No new deployment or Git actions.


### Parallel preparation implemented and combined trials | 26 December 2026
User explicitly requires simultaneous turret rotation and shooter acceleration and faster integrated diagnosis. Adaptive Shot Practice RED prepared aiming now grants turret preparation during spin-up (when not feeding and wheel-speed feedback finite), rather than waiting for wheel coast or stopping shooters during aim. Changed targets still stop feed; settled-angle, fresh-feedback and RPM release checks remain. Nonfinite speeds stop acceleration. Short dual-wheel inrush stagger is independent of turret readiness. SPIN_BUDGET logs aimSpin=PARALLEL. No moving-shot or intake/shoot concurrency enabled. Other non-Adaptive aiming paths unchanged.
First installed-bench controlled combined trial1798342970310 (P3.2/.075/F13.45,N1.53/.15/F14.08,stagger300ms) completed3goals20,-45,45 with no protection stop, finalerrors.962/1.890/.923deg, but initialP speed stayed low and only thirdgoal acquired. Harness also failed to release pending corrective approach in continuous load mode; fixed to service prepared command each loop, retaining old aim-first option.
Candidate controlled trial1798343175421 (P3.2/.25/F14.5,N3.2/.25/F14.08,stagger300ms) completed all3goals and acquired at3173/6155/4146ms. P first entered target-speed band at1705ms in cold firstgoal. Finalerrors1.445/-.088/.659deg; tailP3043RPM, N3300/3257/3257RPM; minhubV10.671 startup; maxP6.473A,N6.065A,belt1.523A. No protection stop, no recurring cable stall. Candidate gained partial controlled evidence, not universal PIDF or loaded-ball acceptance. First/candidate comparison also includes harness correction fix, so do not attribute all aiming improvement to PIDF.
New APK39c57c7aa47109590ba6efc6e87e00bbfa82c2c7e0d532aa55784afa2fd90951 built and installed/readback verified. Prepared feedback/correction/regression harness passed. Updated practice controller SVG/PNGs and guide. Graphify wrapper updated actual graph; community-label stderr produced warning-as-error, but MechController lookup works and no checkout graphify-out exists. No Git commit/push. Temporary diagnostic modes remain installed.
Wide combined range trial is now running: -92,+92,-50,+20 each8sec, same candidate gains, known hood/bed state, both wheels3035/3245RPM and belt95%, all drive/intake motors0. Keep M1/M4 acceptance pending its result. Next likely practical work is intake/storage test and known-pose ball volleys; no drive commanded by this bench.


## Second Pollen mixed-load failure and fix
Operator confirms physical P2/N1 but inventory remainedP1/N1 and BED_UNCONFIRMED. STOP recorded255868ms. At192775ms entrance Pollen color was sampled once. Baseline Pbed64.77/41.27mm: right above trigger40 but below rearm45. Left then crossed to6.36mm; right also fell to6.36 but could not produce a rearmed edge. By192960ms both were still close, but held recovery lacked baseline evidence and was restricted to nectar==0. No vote majority, no count or storage release; transport overran into stopped verification and fault.
Fix (Adaptive practice only): capture valid above-trigger baseline even when one sensor is in40..45mm hysteresis, retain fresh edge requirement, and permit held Pollen recovery with stored Nectar under total capacity. Retain Pollen entrance evidence, clear entrance, fresh close edge, partner approach/drop, time bounds, route/gate/conflicting-lane and validity checks. No global threshold, count bypass or manual-success inference.
New regression reproduces original controller failure then passes corrected controller; mirrored positive and negative controls plus complete existing AdaptiveRecoveryTest suite pass. A previous test expecting valid mixed held recovery to fail was updated for intentional behavior. Build passed; stopped install/readback verified SHA2562ebe0c0a4c287775c7d1288b96753c6148b985069a9f947695ab470beb23a0fd. Controller SVG/PNG and guide updated. Graphify graph updated with label warning; lookup check follows. No Git commit/push.
Physical retest pending. Three balls remain physicallyP2/N1 by operator report. To avoid discarding valid stored balls, restart station1, restore known manual inventory at rest usingG1up twice/down once, then holdRB and offer ONE Pollen to test mixed/full-capacity recovery (expectedP3/N1). Alternatively powerOFF clear and reproduce Pollen,Nectar,Pollen. Manual restoration acknowledges known physical inventory after restart; it does not count the incoming test ball or bypass its sensor confirmation.


### Shared practice vote timing fix installed | 26 December 2026
Session1798344183379 confirmed operatorP1,N1,P2 storage, then fourth ballNectar stuck at gate with COLOR_TIMEOUT. It was NOT a bed-count confirmation failure in this attempt. First valid Nectar at36440ms and second36523ms were lost against expired blank vote timing; COLOR_TIMEOUT36696ms. Retain raw RGB and distance evidence. Gate-open field is command state, not physical servo feedback.
Simplified practice vote(): one knownColor predicate; first valid color starts the full vote window for every color, replacing the Pollen-only condition. Once evidence exists deadline does not extend. No new state, hue/gate-position/threshold changes, inventory bypass, or changes to normal non-practice timing. Bed evidence remains mandatory. Recorded-distance/timing regression fails before and passes after; negative controls plus complete AdaptiveRecoveryTest and AdaptiveIntakeColorTest pass. left/right arrays in the test are recorded entrance distances in mm, not runtime calibration or commanded settings.
Build passed. Installed while stopped and APK pulled/readback verified SHA256efd84f10548813792ccf80c1793b20dfaf0128498fad708a48a2cdaee76a6d09; Dashboard returned stopped, no warnings/errors,12.594V. No test motors started. Physical retest required: empty restartstation1, Pollen,Nectar,Pollen,Nectar with each storage finished before next, expectedP2/N2. Clear/remove balls only with powerOFF. Controller cards/guide and Graphify updated; graph label warning persists but IntakeController lookup resolves and checkout graphify-out absent. No Git commit/push.


### Loaded Nectar acquisition contradiction fixed | 26 December 2026
Session1798345778595 N2-only attempt: target20.14004deg, initial encoder22.324(+2.184), first bounded correction reached18.281(-1.859), subsequent unwind1deg barely changed reading18.325, third reached21.709(+1.569). Nspeed near3195target, minV11.195. ZERO feed/launches; timeout12014ms after3trims. Feedback supports a coarse/nonlinear loaded response, not a proven universal subdegree capability. Cause of refusal was stricter1.5deg prepared acquisition while established lane firing tolerance was2.1. It rejected both stable endpoints although inside the normal lane limit.
Fix: prepared acquisition uses arrivalToleranceDeg minus one encoder tick (P1.95605,N2.05605 at8192); running limits remain2.0/2.1,500ms spread<=.30,freshness150ms and existing settling preserved. Correction stops chasing accepted positions; travel limits and existing correction caps retained. Correct diagnostic labelcorrectionPending replaces obsoletecoastWait; telemetry no longer sayswaitingforwheels. No encoder-zero/ballistic target change.
Same recorded trace replay FAILS old1.5gate and PASSES newgate at5205ms with1boundedcorrection and error-1.85879. Prepared/reacquisition/false-ready/freshness/correction-bound checks pass, including recorded Npositions and one-tick hysteresis. Build/install/readback verified SHA25635d66aa0595ea39440e86ab467f87dd72e4e7a050655eb5e65a0833930f820dd, stopped/no errors,12.533V. Physical N2 retest pending; retain stored Nectar rather than repeat intake. Restartstation1,restoreknownP0/N2 at rest(G1down twice),thenG2A with clearflightpath. No host motor/drive test or Git actions.
Count issue remains separate: Session1798345318579 operator confirms2P launched but1estimated; N2neverarmed becausefalseP1remained. Log has PgradesBOUNCE,SHORT but noCONFIRM; Nentries blank, soRTcouldnotcommitallresults. Do not claim saved model update. Use explicitFAILED(stayed-in-bed) grade for unlaunched N when reviewing. Keep dip estimates separate from manual evidence; no new fusion counter is enabled yet.
Requested expanded testing saved in CompetitionReadiness/LOAD-COUNT-MATRIX.md andload-permutations.csv:13countconfigurations,29arrivalorders. Currentmodelrevision6 predictssharedpracticeaim atstation9(42,19,90),P21.90/N24.43/shared23.165deg, approximateRPM3081/3267. This is a computed candidate, not physically validated simultaneous scoring. Next dual trial1P1N then2P2N andasymmetric3P1N/1P3N; record feedmask3 independently from simultaneous spin-up. Do not force shared angle atstation1 wherecurrentplanisSEQUENTIAL.


### Nectar regulation unified across profiles | 26 December 2026
Session1798346269138 attempt2 singleN: operator/automatic both1,confirmed LONG,remaining0,revision7->8. Firstfeed3342.857RPM vs3195.198target(+4.62%). Previous twoN attemptfirst3300vs3195.3 andautomatic1vs2actual; current evidence does not prove which physical exit caused each speed feature. Found Nectar velocity-request regulator and overspeed readiness guard enabled only for combinedGains. LOADED_LOW was allowed above target, unlike Adaptive Pollen.
Fix applies Nectar regulation/2% upper-speed feed guard whenever Adaptive Nectar control is active across voltage profiles. Keep prior combined-only underspeed assist/short dwell (low profile still uses ordinary370ms first-ready dwell). No PIDF/ballistic target/dip threshold/manual count changes; ordinary non-Adaptive modes remain unchanged. Recorded3343vs3195guard check and existing velocity feedback/dwell/quantization/reset suite pass. Build/install/readback verified3e9c66994b3b94fb9894de1cd1244614daddd3662a0235d6422c5a1603be0f1d,stopped/noerrors,12.498V. User STOPconfirmed. Physical3N retest pending. No host motor tests or Git actions.
Expanded coverage pool:13countcombinations,29arrivalorders; plus22mixedorders at planner-compatible shared-angle candidate gives51 sequential/dual entries in CompetitionReadiness/load-and-feed-modes.csv. Not51mandatoryretestsperpatch. CurrentN2actual2/estimated1 andN1actual1/estimated1 provide initial travel constraints859vs1093ticks; no new fused counter is deployed yet. Need3N/4P andpartial-volley/empty negative controls before promoting merged-impact counts. Manual empty-lane confirmation remains explicit operator evidence.


### Both lanes175tick storage trial | 26 December 2026
Operator clarified N1 reaches shooter when third Nectar stores, not an isolated first-N storage failure. Proposed third-N reverse400->550ms was implemented locally for evaluation but NEVER DEPLOYED and was removed at user direction before the next build. ProposedN200-only trial was superseded before deployment as well. Final user instruction: test4P and3N separately with both storage indexes175, original reverse400ms.
Adaptive practice defaults P175,N175; shared normal INDEX_TICKS250 remains. Explicit practice profiles allow recorded replay200/250; historical recovery tests retain their measured settings. INIT LB Pollen toggle now175/250, Nectar stays175. Pollen175 uses existing short-index position gain16/tolerance/settle behavior, Nectar remains existing open-loop forward stop-at-target with new actualtravel eventNECTAR_INDEX_TICKS_*. LastPollen4th/thirdNectar stillskipforwardindex. No shot-feed pitch, RPM/hood/turret, reversepower/time changes. STARTlogs bothstorageindices, reverse400 andthirdskip.
New regression simulates full4P and3N cycles at175, verifies400ms reverse and correct skip/index/placement states, and all previous adaptive recovery cases pass with explicit historical profiles. Build/install/readback verified48826bd38b19a5c89912cb70d84dd7c933203d9f87167603515c1db0d7f718c5, stopped/noerrors,12.415V. Physical trialpending. No hostmotor/drive tests orGitactions. Guide/controllerSVGPNGs andGraphify updated; graph labelwarning but IntakeController lookup works andno checkoutgraphify-out.
Next: emptyrobotstation1, INIT verifyP175/N175(noLBtoggle), START holdG1RB feed4P oneatatime, waitstorageeach, confirmP4/N0 andphysicalplacement before firing. Then3Nseparately. New storageprofile changes ballstartingpositions: doNOT pool first-exit belt travel from old200/250 storage trials without labeling the configuration.


### Empty right-only waiting fixed | 26 December 2026
User confirms previousNintake stopped BEFORE any Nectar was offered. Root caseSession1798347942734 afterP4review: R28->19->18mmunknownhue160,L~70mm, no bededges/count, falseCOLOR_TIMEOUT andRB lock. Not anN175storage failure. User directs indefinite competition waiting; keep jam bounds only after a corroboratedpass.
Adaptive intake now treats clear-left/unknown-right-only entrance as provisional rightProbe, not pending transport. active() remains raw forRGBsampling; needsBed keeps freshbedbaselines; WAITING_FOR_BALL status, zero conveyor/shooter commands, bedsup, rolleravailable, no color deadline or inventory/episode increment. Validcolor(anyP/RedN/BlueN) or separatelyarmedleftcontact promotes ordinary pass. Clear/release/cancel/full resets; pair arming retained. confirmedEntrance telemetry separates rawprobe from genuinepass. Do not use this to infer ballcolor or disable truejam handling. Automaticseeker still conservatively checks rawcontact; emptybaselinemount/vision validation remains M7 work, not silentlybypassed.
Regression simulates60semptywait then eachP/RedN/BlueN intoempty/mixed/nearfullbeds, successfulsinglecount afterfreshbedarrival. Release stops; realleftunknownpass stillCOLOR_TIMEOUT. Existing175full4P/3Ncycles plusallhistorical recovery/rejection/grade/pose tests pass. Build/install/readback verifiedeca4b8ba96c1b13e0bb73745a9a3b0193d34760c6722255e33999d81bba472bc,stopped/noerrors,12.262V. No hostmotor/drive actuation. ControllerSVGPNG/guide andGraphify updated; labelwarning,lookupworks,nocheckoutgraphify-out. NoGitcommit/push.
Physicalnext: emptyrobotstation1,P175/N175,START holdG1RB for10sempty,thenwithoutrestart offerN1,N2,N3 withstoragecompletedbetween. Inspectall3positionsafterthird;donotshootuntilconfirmed. Reverse400ms unchanged. No new dip-fusion counter deployed;P4automatic1vs4 remainsunresolved while storage front-end is stabilized.
