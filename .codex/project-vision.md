# Active V3 checkout

V3 is active at 911e184. See the [F310 controls](../doc/controls/controls.md). Dec19-2026 preserves 2590c9c, V1 retains Hive Drive at 7e191c1 and V2 remains at 40b461b. V3 continues the rebuild described below.

# BIOBUZZ 2026 V2 project vision

Rebuild the robot software on `V2` one working capability at a time. The first milestone is a robot that drives correctly in the Red and Blue alliance setups. The end goal is a robot that uses vision to find a game ball, drives to it, collects it, and automatically shoots it into the scoring goal. At each stage, keep a working version that the team can run on the robot.

## How we’ll rebuild

Start with the FTC project already on `V2` and build up `TeamCode` from a minimal foundation. Use `origin/V1` as a reference for hardware names, configuration, tuning, and behavior that already worked. Review one subsystem or behavior at a time. Bring over the parts we need, rewrite them where that makes the code clearer, and verify the result before adding the next dependency.

Make each new capability easy to run on its own through an FTC OpMode or a focused test in an existing OpMode. Build the code, test the changed behavior on the robot, and rerun the relevant checks from earlier milestones. Record the test setup, expected behavior, result, and any tuning we want to keep. Hardware checks stay pending until someone runs them on the robot.

## Milestones

| Milestone | What we should be able to demonstrate |
| --- | --- |
| 1. Driving on Red and Blue | In each alliance setup, the robot moves, turns, and stops as expected. Verify the directions, starting orientation, and any alliance-specific controls or paths once the team defines them. |
| 2. Collect a ball on command | Run the intake independently. Collect a ball repeatedly, confirm it reaches the intended position for feeding, and verify that the intake stops on command. |
| 3. Shoot a ball on command | Run the shooter and feeder independently from vision. Confirm when the shooter is ready, feed a ball on command, and score repeatedly from a known test position. |
| 4. Detect and approach a ball | Verify that vision locates a game ball from several positions. Use the detection to steer toward it, and define what the robot does if the target is lost. |
| 5. Collect and score automatically | Start the sequence, observe the robot find and collect a ball, then position or aim as needed and shoot. Verify the sequence in both alliance setups, including what happens if the robot loses the ball or fails to collect it. |

## Hardware baseline and open decisions

The team confirmed that the supplied CAD describes the installed layout and V1 is the wiring reference. See [the robot walkthrough](robot.md). The color sensors control a flap that routes each incoming ball to its respective holder. Feed and shoot one ball at a time. Assume the hardware works as intended for planning and record physical test results when available.

Work through software decisions one subsystem at a time. Follow the game manual when selecting field starts and strategies. Both remain open.

- The V3 snapshot uses the 2590c9c driver and operator layout on both alliances. See the [F310 controls](../doc/controls/controls.md). G1 B drives to the Garden, G2 B cancels and brakes. G1 RB release ends seek and leaves intake running. G1 A can drive and shoot. G2 X starts intake and Y starts Flower pickup. The standalone Intake Tuner still stops on RB release.
- Team verified the standalone 100% roller, independent startup arming, stop below 50 mm, resume on classification and 55 mm clearance. Keep that cycle in the shared MechController. Opposing Nectar and excess balls reverse at 60% for 700 ms. Four total, up to three Nectar. The shared gate, bed servos, belt, scoop and shooter assist now run in TeleOp and in the relevant Auto_Base steps. Integrated behavior still needs field verification.
- Restored 16 Auto_Base routes from 2590c9c, plus the separate Hold Position check. Keep the V2 drivetrain and Pinpoint constants. Pedro holds at rest and endpoints. V2 moving feedback still assists the driver. Same-alliance pose and counts pass from auto to TeleOp for up to 120 seconds.
- MechController, VisionController and the field models under calibration are shared with the 30-page Robot Setup. Review calibration changes for match effects. Keep generated references and tests above the checkout.
- The superseded first intake experiment is in [the archive](../doc/archive/intake-v2-40b461b/). Treat simulated checks and hardware confirmation separately.
- A Pollen count was reported missing on hardware. In the default distance cycle, inventory now counts the first accepted color once per pass, including ball four. Final advance still waits for clearance. G2 X telemetry includes Entrance and Last intake. A pre-blocked side stays ignored until 50 mm. Both alliances passed simulated first through fourth Pollen, brief color, clearance, rejection and cancel tests. Verify the original symptom on the robot.

### V3 Robot Setup, 2026-12-21

CELLSHOT locks Nectar to pollenRestPosition and Pollen to pollenGatePosition. Holding Y after deploy runs intake, conveyor and the selected shooter in reverse assist even at zero count. A fires. INDEX retains automatic gate control. Leaving CELLSHOT restores the previous gate setting. TeleOp and autonomous are unchanged.

Robot Setup INDEX (7) holds the Pollen bed at BED_POLLEN_ENGAGED (default 0.780) throughout Y intake, including color waits and settling. Releasing Y ends the override. Manual A indexing and Nectar bed control remain independent.

### Version 4 (V4) � 2026-12-21

Version 4 always means tag version-4, commit 99bf29a89a615402b3c90b6bab35a0a29b9291cf. This is the deployed build with both Robot Setup changes described above. V3 stays at 911e184. Keep the tag fixed. The verified APK is saved at .codex/snapshots/version-4/TeamCode-debug.apk relative to the parent workspace. SHA-256 EBA493260741C9BE0A93F8D4234C2C1EEE8248095BF34E376F29694B7761935E. Installation and app startup were verified. Physical testing remains unconfirmed.

### Package cleanup after Version 4

The refactor/robot-structure branch starts from V4. The version-4 tag remains the deployed baseline. See the TeamCode package readme for current paths. RobotSetup and IntakeTuner live directly in calibration. Use seven top-level packages under teamcode. Keep the V1 procedures subpackage under pedro. Keep match routes in auto, alliance coordinates and shooting solvers in field, Pedro tuning in pedro, shared hardware and mechanisms in robot, driver OpModes in teleop, standalone checks like HoldPosition in test, and RobotSetup and IntakeTuner in calibration. The F310 controls remain the V4 layout.

Removed BoxCalibration.java and PracticeDrive.java with the unused HiveBoxes-v1.csv loader. No active OpMode loaded those corrections. The initial cleanup retained HiveShots.csv and CellShotFit. The subsequent calibration reset below supersedes this. Removed the empty values/strings.xml and raw/readme.md sound placeholder from TeamCode resources. The commented webcam example stays because the SDK README links to it.

Pedro tuning uses the current DRIVE and PINPOINT configs and restores the four V1 tuner entries (Mecanum, Pinpoint, Foresight and Tests). HoldTuning supplies ActiveHold during manual movement. Neutral sticks and the stationary Hold Position test use follower.hold() with Constants. Match autos use Constants.create(). Tuning the follower does not automatically change HoldTuning.

### Fresh crescent calibration on refactor/robot-structure

Keep the 15-46 inch baseline tables, geometry and validity checks. The previous CellShotFit correction, HiveShots.csv and unused HiveVolley preset path were removed. Both alliances and automatic Robot Setup Step 29 use their baseline solvers. Do not reintroduce historical overrides. Fit the new session CSVs after the team collects and supplies them. Compare matched and held-out poses for both lanes, target sides and alliances before adopting a fit. The version-4 tag remains the historical deployed snapshot.

On refactor/robot-structure, robot/ShotPlanner.java is the shared alliance shot planner for TeleOp, autonomous and Robot Setup. The class rename leaves ballistics and controls unchanged.


## 2026-12-21 Shared collection

IntakeController owns entrance arming, routing and storage across TeleOp, auto and Robot Setup 7/29. Retired IntakeCycle, IntakeProfile, IntakeRoller, NectarGate and IntakeTuner. CellShot locks the selected gate and rejects lane mismatches. Idle hoods 56 degrees. Flower rest 0.455, scoop 0.355 and shake 0.360 every 250 ms.

Hold GP2 X in TeleOp or GP1 Y in Robot Setup INDEX and CellShot. Start with an empty entrance. Each sensor arms after reaching 50 mm. The roller starts at 100% with both beds engaged. Below 50 mm on either armed side the roller stops, the conveyor starts at 100% and both wheels reverse at 20%. Wait for color. Both armed sides must clear to 55 mm to rearm.

Pollen stays at GATE. Alliance Nectar opens REST for 1 second in automatic mode. Count each accepted ball once. Reject opponent Nectar, excess Nectar or a CellShot lane mismatch at 60% reverse for 700 ms. Maximum four balls total with up to three Nectar. The roller runs for up to 200 ms on ball four.

At less than 40 mm on any bed sensor, wait 100 ms, release both beds and reverse the conveyor for 300 ms with wheels still reversing. Engage both beds, stop the wheels and advance the conveyor 250 encoder ticks. A second ball waits at the entrance. Releasing the button stops the roller and finishes accepted storage. A shot waits for storage. Hold X to resume after a completed shot with capacity. B cancels immediately. There is no automatic timeout for color, bed detection or encoder travel.
Control Hub installed and read back 2026-12-21. SHA256 F890B447772EF80690CB99596C58D16BCCB12979315A0B0B7A4B3FB57F86EF14. No physical collection or shooting test yet.

Physical test change: Ball 4 skips the 250-tick index. Re-engage beds after 300 ms reversal and stop conveyor. Preserve Nectar gate timing. Balls 1-3 unchanged.
Clarification: also skip indexing when the accepted ball is Nectar number 3, even if there is still room for one Pollen.
Update: REVERSE_MS now 400 ms after the same 100 ms delay. Rejection stays 700 ms.
Control Hub installed and verified 2026-12-21 20:05 Hub time. 400 ms reverse, skip indexing on ball 4 or Nectar 3. SHA256 EDE5CD67A7B7F81352D87243C915CC837B2AA5A24E55EB04E00583E2D7B9E79A.

Idle hood positions are Pollen 0.4908 and Nectar 0.5239. These raw servo values replace the 56-degree parking command. Shooting calibration and manual hood pages remain unchanged.
Control Hub installed and verified 2026-12-21 20:12 Hub time. Idle hoods Pollen 0.4908, Nectar 0.5239. SHA256 E95D727F32A854FA4908D46004D5F9EAA9FCAB96C1BB4FDA74BE322C3AE41109. Physical travel unverified.

Bed delay now 50 ms after detection below 40 mm. Reverse remains 400 ms.

INDEX rows 4-6 tune BED_DELAY_MS (50 ms), REVERSE_MS (400 ms) and INDEX_TICKS (250 ticks). Select with D-pad up/down. LB/RB change times by 50 ms or travel by 10 ticks. LT/RT change times by 5 ms or travel by 1 tick. Finish storage before editing. Hold Y to test. A runs manual rows 1-2 only.
Installed and verified 2026-12-21 20:20 Hub time, INDEX rows 4-6, 50 ms delay. SHA256 15759B5C39B062F5787AD06AB656C8FFECC8513783BEB2F3A7319F940432EA79.

Before forward spin-up, each new shot or continuous volley runs one load cycle. This applies to TeleOp, autonomous, FlowerShot and CellShot. Accepted intake storage finishes first. Both beds disengage, the conveyor runs at -100% and both shooters run at -20% for 400 ms. Both beds engage before spin-up. The load uses the shared BELT_POWER, SHOOTER_REVERSE and REVERSE_MS settings. There is no bed detection delay, inventory change or index during this load. B cancels. FlowerShot still uses manual Y feed.
Pre-shot load APK installed and verified 2026-12-21 20:39 Hub time. SHA256 B9765E218EDCEDBFB8177A3B68CF735F5B5873EEC70AB68015017407148BDE33. Physical action untested.

With intake held, the roller runs for 200 ms from color acceptance of ball four, even when entrance polling stops. Release or cancel stops it immediately.
Fourth-ball 200 ms fix installed and verified 2026-12-21 20:46 Hub time. SHA256 D7D1263AF037FAC790C70ACD40C96CF2C70C9C26F212E46D6C3454AA3AD925C9. Physical timing unverified.

INDEX parks both hoods before the first Y press and during idle. Hood commands shows servo commands only, without physical position feedback.
INDEX idle hood commands and telemetry installed and verified 2026-12-21 20:53 Hub time. SHA256 05C6A6625102B9B5BF3751FE6AE1073094A736FA02E2AD3A2D30A8186735F2EA. Physical hood movement unverified.

## Bed-confirmed inventory

Use 100 ms color voting (VOTE_MS). Each loop contributes one combined color reading. Unknowns abstain. Require at least two matching readings and a strict majority. Repeat inconclusive windows with the roller stopped. Pollen stays at GATE. Alliance Nectar opens REST for 1 second in automatic mode. Reject opponent Nectar, excess Nectar or CellShot lane mismatches with roller -60% for 700 ms while held. During rejection both shooters and the conveyor stop.

The voted ball is pending until a bed sensor clears above 45 mm (BED_CLEAR_MM) and then crosses below 40 mm during transport. Ignore repeat entrance detections until that confirmation. Count the actual bed lane once. Simultaneous edges use the vote. A Nectar edge at three Nectar triggers rejection without incrementing. Stop the roller immediately on confirmation of ball four. This replaces the old 200 ms timer. Check pending inventory in Storage or Intake telemetry. There is no transport timeout. B cancels.

After bed confirmation, wait 50 ms, release both beds and reverse the conveyor for 400 ms with wheels still reversing. Engage both beds, stop the wheels and advance the belt 250 ticks unless the confirmed ball fills the robot (4 total) or is the third Nectar. With three Nectar alone there is room for one Pollen. During storage, the next arrival stops the roller and starts its vote. Routing waits for the prior storage and gate cycle to finish. Release stops the roller and lets pending storage finish. A shot waits for storage.
Bed-confirmed inventory installed and verified 2026-12-21 21:32 Hub time. SHA256 95459A6EE6B48F79370E41A7B9A3F2E4915DB5192CBFE68BF045DF107B777342. Physical tests pending.

## Rear pickup and independent right threshold (not deployed)
Hold G1 RB with sticks centered to track Pollen or alliance Nectar with the rear camera. Two matching frames start movement. TeleOp holds heading, strafes to align the roller, then slows near pickup. Release RB or move the sticks to take over. The intake stays on. Entrance detection stops seeking during storage. G2 B brakes and cancels.
Start with an empty entrance. Left detects below 50 mm and clears at 55 mm. Right reads about 28 mm empty, detects below 20 mm and arms and clears at 25 mm. Tune RIGHT_TRIGGER_MM and RIGHT_CLEAR_MM in INDEX or CellShot. Check raw distances on COLOR. The roller starts at 100% with both beds engaged. Either armed sensor can stop the roller and start the conveyor at 100% and wheels at -20% for voting.
Dashboard responded but reported enabled=false. Both hubs logged low battery during RED at 21:36:54. Check power before testing.

## Shot Route calibration, 2026-12-22 (not deployed)

Team requested one ongoing Pedro route with Gamepad 1 grading for individual stationary Pollen and Nectar test shots. Use the [route card and instructions](../doc/controls/controls.md#shot-route). The separate Shot Route OpMode starts empty with the arm deployed. Proposed start is Red audience (48, 16, 90 deg) at the robot center. Set BLUE, SCORING, START_X and START_Y before INIT. Verify actual start, clearances and raised cell. Each bumper press authorizes one straight leg. Intake is operator controlled at stops, with automatic sorting and real inventory. No ball seeking, continuous fire, learned corrections or match binding changes.

Use FIRST/ShotRoute/Route-*.csv from the Hub, one file per run. The extractor and desktop check live under doc/controls. Fit only fresh graded singles. Compare the measured request and feed poses, wheel RPM, voltage and directional misses with baseline predictions, then validate on other poses. Wheel speed at feed start is a proxy for launch conditions. The stored turret measurement needs physical validation. The Android debug build and 56 solver cases passed along with synthetic settling, grading, CSV retry and summary checks. Hardware travel, hold, stop, loading, feed, Hub write and ADB pull remain unverified.

### Ten-mat Shot Route update, 2026-12-22 (not deployed)

This supersedes the proposed start above. Use [the interactive route](../doc/controls/ShotRoute.html) with the updated [F310 card](../doc/controls/Controller-1-ShotRoute.png). The team chose the Pedro asset coordinates, intake left end aligned at X 48 with rear against the Y 0 wall, launchers facing +Y. Use CAD estimates for both offsets. Red audience is default. Ten mats include eight driving mats and the two beneath the Hive. No change to match target coordinates, shot tables or control bindings. Physical zero and E3 coupling still need verification.

Shot Route drives off the wall first. Each RB selects one stop. Stops 1-9 sample ranges and lateral angles. Stops 10-18 turn at one center to sample both signs and repeat intermediate angles in reverse. Supply balls at stops. Check D-pad left -15, right +15, up 0 while stopped empty. Only this OpMode requests measured turret agreement before feed. CSV includes previous command, lash direction and error. Desktop checks passed 200 solver cases across calibration and legacy layouts, plus simulated encoder, travel, bounds and logging checks. Verify real field clearance, turning, cable travel, sign, E3, intake, loaded firing and CSV retrieval before relying on it.

### Turret sign and shot review

Team verified clockwise positive viewed from above. Forward is 0, right positive and left negative. Pedro chassis headings stay counterclockwise positive. Stops 12 and 16 request +90 and -90 respectively on both alliances with unchanged chassis poses. Both shooter solutions and Flower trims use the corrected sign. Recheck actual zero, E3 feedback and Flower aim before loaded use. Do not merge unmarked prior angles with new CW logs.

Shot Route now records Limelight JPEG bursts by default. Use [the extraction script](../doc/controls/Get-ShotRoute.ps1) after Stop to pull CSVs and matching frame directories and generate the latest offline review. Validate camera coverage with one trial before a full route. No live tuning or automatic changes to RPM or hood from camera data.

### Shot Route deployed, 2026-12-22

This supersedes the earlier undeployed status for Shot Route. Installed TeamCode debug (12.0, code 63) with adb install -r on the Control Hub and compared the pulled installed base APK with the build. SHA256 A921A8A182A95715BD6C230E0A40BE135570F90D61A6E182E2997023F619F4C6. Controller returned to running and Stop Robot. [Live stationary test](../Robot%20Hardware/ShotRoute/CameraCheck-20261222/index.html) used the same ShotFrames code and a software feed trigger. No drive, turret motion, intake or discharge during testing. Verify turret zero, E3 tracking, camera alignment at measured poses and loaded trajectories on the field. Use Driver Station INIT preview. Logs include tag observations and monotonic session IDs across Hub clock resets while previous sessions are retained.

### Installed sign correction and paired range view, 2026-12-22

This supersedes the prior Shot Route deployment. During the initial stationary D-pad check, +15 moved CCW with an encoder reading of +19.3. Both hardware signs were reversed relative to the desired convention. SERVO_SIGN=+1 and ENCODER_SIGN=-1 now preserve positive clockwise at the solver. No gains or ballistics changed. ADB installed debug 12.0 code 63 SHA256 275B240467B6EBB3216AF44D7707657A23FD188268DAA4FF4FC3A67E2CCE17C9 and verified the installed base APK. Do the new unloaded D-pad check before RB and read Check-<session>.csv for direction, zero and backlash. See [driver instructions](../doc/controls/controls.md#shot-route) and [HiveRange](../doc/HiveRange.html). Geometry predicts shared aim for stops 12 and 16 only among the 18 practice poses. No loaded pair has been tested.

### Odometry Push restored, 2026-12-22

Restored the manual calibration OpMode from 7c3161a to calibration/OdometryPush.java with current Pinpoint settings and ShotPlanner. Debug SHA256 2259B7F4E1E690D481B401F2C449E90244F821C603CB9BDE5F14769099910986 installed and verified. The Hub registered Odometry Push. [Measurement instructions](../doc/controls/controls.md#odometry-push) cover the new (48, 24, +90 deg) center reference, A reset, B heading snap and X snapshot. MatchState carries only a measured pose for Robot Setup. No drive power, follower or mechanism initialization. No measured retracted start has been adopted for Shot Route.

### Odometry Push takes priority

Rechecked the installed APK against 2259B7F4E1E690D481B401F2C449E90244F821C603CB9BDE5F14769099910986 and confirmed calibration / Odometry Push in the Hub OpMode list. The team paused the local live-angle edits for Shot Route and Robot Setup Step 29. They are not on the Hub. Keep the deployed controls and cards for this test. Before the next shooter deployment finish checking the branch, rerun the updated tests, and publish the revised controller cards.

### 2026-12-22 Dashboard cameras and AprilTag test

Installed and verified the camera build with SHA256 6DE22B01C4F26544B7B525024A2A9FC32FE54DFA7D1C7468CF1DDD70E52EE625. This supersedes the Odometry Push APK above and keeps the pending manual Shot Route angle work out of the deployed build. In FTC Dashboard use VisionController.DASHBOARD_STREAM and select DASHBOARD_CAM 1 for Limelight or 0 for C270. Both views were checked in Odometry Push. Driver Station Stop closes streaming. See the [controller guide](../doc/controls/controls.md) for modes and the [camera test report](<../Robot Hardware/ShotRoute/CameraCheck-20261222/TagTune/index.html>) for pipeline 1 settings. The calibration lives on Limelight independently of the APK. No driving, firing or turret motion was requested by the diagnostic.

### Fixed shooting test on 2026-12-22

Measured center (48,24,90 deg) supersedes the wall estimate for the team's stationary calibration. Shot Route now defaults to FIXED_STATION with no Pedro hold or drive. Keep the intake deployed. Red audience first. The older mobile routes require explicitly setting FIXED_STATION false before INIT. Live hood, turret and speed edits, graded single shots and continuous Limelight capture are installed. Robot Setup Step 29 also previews angle edits. See [Shot Route instructions](../doc/controls/controls.md#shot-route). Verified installed APK SHA256 C08BE3FF12A9654E94BB9178DAA948E384C4223489511728E691EDCB7357C7D5. Supersedes camera-only build. No loaded trial or turret motion during deployment. Verify direction, zero and encoder tracking before shooting. First estimates for Red audience are Pollen +14.58 deg CW, hood 73, 2975 RPM and Nectar +28.39 deg CW, hood 72, 3000 RPM.

### Single-zero fixed station test build

Installed and verified APK SHA256 C0086D4AEB28FBACE913FDE1BF41A98BFD5C2D17ADE4F6CD2F1B214306BD1C68, superseding the prior fixed station build. [Direction check](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Pose-48-24-90/DirectionCheck.md>) explains the scale and zero. Shot Route now logs tag angles in the D-pad check CSV. Confirm single zero in INIT and repeat Right, Up, Left, Up empty with three-second pauses. No loaded trial yet.

### Shot Route intake restored to Dec 21 21:32 profile

The user reported a stored Pollen ball but inventory zero and no shot. Shot Route uses both 50/55 mm entrances including the original right color gate. Other modes retain their existing split right threshold. INDEX and Shot Route now share the intake request path. Stationary Y is a hold independent of velocity noise. Tap A separately after storage, never queued. Persistent button and sensor logs under FIRST/ShotRoute. Installed and verified SHA256 10E2405EEFEEC974D43B8EB1CE014A76E5EF10E38C2A4D77AA36ACAD1B0FA0E7. See [comparison and replay](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Intake-1797965882872/README.md>). 1062 simulated outputs matched. Verify physical bed count before firing.


### Dec 22 manual Pollen test

Fixed-station Shot Route accepts a declared Pollen single or continuous four-ball trial on either alliance. [Gamepad 1](../doc/controls/controls.md#shot-route) documents selection, confirmation and scoring. Verify one loaded shot before trying four. The Red station at (48, 24, 90 deg) next targets 3075 RPM, hood 73 deg and turret +14.6 deg CW. Build and desktop tests passed. Installed APK SHA256 ABE4D770A4BC30441E553871DE7EED7B544920C2B1E888C1891817C47D280F6E verified against the Hub. Loaded checks pending.


### Dec 22 removable chute update

Installed and verified APK SHA256 0A738A6A27F0957ED8011AE5D1D4AD35CF8ECE12D693DB547C3F696CBA0C49C7. The [fixed-station controls](../doc/controls/controls.md#shot-route) now lock out intake and aim while the guarded external chute is used. Only hold A for one second after removing the chute. This supersedes X confirmation for preloads. No physical chute sensing. Desktop checks passed. Actual clearance, load and exit checks pending.


### Dec 22 fixed Red Pollen trial after 3 of 4 launched

Installed and verified APK SHA256 1643D0CA82A65F653498836F7E36F94BBCAEB991199FF43D0938ECF27AE47B35. All three launched balls scored according to the operator. The run aborted before the feed cap. See [trial record](hardware-map.md#first-powered-chute-volley-dec-22). RB now starts fixed Red Pollen trials at model +100 RPM and +0.5 deg hood. No extra RPM taps. Desktop checks passed. Physical verification pending.


### Dec 22 fixed-shot speed and spacing

Installed and verified APK SHA256 5E4EBB75949D96485325864A821FF2D0588A9A34DA3E7719F273F0094530E096. Initial speed confirmation now takes 370 ms near target. Each 250-tick Pollen step in a volley restarts after a fresh 180 ms readiness check, with measured speed at least the target on release. Limits are 2.6 s powered, 9 s from first feed and 16 s total. See [test evidence](hardware-map.md#fixed-station-pollen-spacing-dec-22) and [F310 guide](../doc/controls/controls.md#shot-route). Keep 72 deg and 3075 RPM for a direct comparison. Desktop checks passed. Verify actual RPM, ball spacing and exits on the robot.


### Dec 22 faster volley recovery and post-shot reverse

Installed and verified APK SHA256 8803C349CAC233FC5D7C6E87EC5C5B46A997AC7D149AF3F11F372FFDF376DAE9. At fixed station, 370 ms initial and 80 ms subsequent speed checks with full speed required. After a chute shot, hold Y alone in GRADE or READY with the chute removed and wheels stopped to release both beds and reverse only the belt for up to 400 ms. Release stops and re-engages. LB marks a chute single miss. See [controls](../doc/controls/controls.md#shot-route). Desktop checks passed. Verify on hardware.


### Dec 22 four-ball Pollen burst

Installed and verified APK SHA256 6FFFAB4950E1F37529AA15411D9F430A37BC18115A9F6EF402725CE053B6CB16. See [the last Red volley and tuning](hardware-map.md#four-ball-rolling-feed-dec-22). The 100% belt command now advances its target while moving at full wheel speed. The paused wheel recovery command can add up to 100 RPM for 180 ms. Feed budget is 3.2 s powered. Desktop checks passed. Repeat 71 deg, 3100 RPM and +14.6 deg at (48, 24, 90 deg) and compare actual launches, hits and timing.


### Dec 22 fixed Pollen turret alignment

Installed and verified APK SHA256 2F1A45DC5E1DA3C6F58B0163F4C75669444DA7268DB6DE0A1AA000C0735E28DA. The [previous run](hardware-map.md#four-ball-alignment-timeout-dec-22) timed out before forward feed. Four Pollen remained loaded per operator. One bounded correction for stable small drift in READY or before first volley feed, with unchanged 2 deg gate. Unresolved turret hold at speed ends the attempt at 3 s. [Controls](../doc/controls/controls.md#shot-route) and desktop replay updated. Physical retest pending.


### Dec 22 restore fixed index steps

Installed and verified APK SHA256 C315BAEBB158F7D462F9B822D602130FA6944E7E5BC25A25EE5336A265F4C33A. [Latest test and changes](hardware-map.md#restored-fixed-index-steps-dec-22). Fixed 250-tick index steps restored with 3.2 s powered cap and paused wheel boost. The alignment check permits one bounded follow-up correction. The 2 deg gate stays in force. Desktop checks passed. Hub left idle. Verify on hardware before assuming the encoder or belt will move.


### Dec 22 faster fixed four-ball indexing

Installed and verified APK SHA256 5511371D985FB4A8D929FDFD8CB78E840D7A8D5AB59DA8ED921D0E90068966CD. The [previous test](hardware-map.md#faster-approach-to-each-index-stop-dec-22) launched 2/4 and scored zero. Limelight frames [1623 ms](<../Robot Hardware/ShotRoute/Route-1797975526740/shot-1/feed_1623ms.jpg>) and [3093 ms](<../Robot Hardware/ShotRoute/Route-1797975526740/shot-1/feed_3093ms.jpg>) show the balls crossing the view about 1.47 seconds apart. Check the index P readback and restore events, step durations, battery sag and actual exits. Desktop checks passed. Hub idle after deployment. Hardware confirmation pending.


### Dec 22 fixed Shot Route reverse after restart

Installed and verified APK SHA256 063870EC9594884CDFCA0C632A46BEB845BBA6089AF9E1E204E87C38D7C416A4. See [button evidence](hardware-map.md#fixed-station-y-after-restart-dec-22) and [controls](../doc/controls/controls.md#shot-route). Hold Y alone to release both beds and reverse only the belt for up to 400 ms in fixed STOPPED, READY or GRADE. Works before RB. X intake in STOPPED or READY. Fixed single miss on LB. Moving route bindings unchanged. Software checks passed and robot left idle. Physical recheck pending.


### Dec 22 consecutive fixed Pollen steps

Installed and verified APK SHA256 47A7147533932B325343E86351C055BD1A7417C8231A468BE35B8D5EEC2E426D. See [previous run and replay](hardware-map.md#consecutive-pollen-steps-at-lower-rpm-dec-22). Fixed Red Pollen now starts near 3000 RPM at 71 deg after RB. Both fixed alliances chain finished steps while speed and aim qualify. First release still requires full RPM. Repeats require 96.5% with the normal readiness check overlapping recovery. No boost. Desktop replay passed and hub idle. Physical timing and accuracy pending.


### Dec 22 Red Pollen scoring reference, attempt 2

[Observed setup](<../Robot Hardware/ShotRoute/Route-1797977091729-notes.csv>) and [feed diagnosis](hardware-map.md#red-pollen-hit-at-3025-rpm-dec-22). Fixed (48, 24, 90 deg), hood 71 deg, turret command +14.58 deg CW, 3025 RPM. One launch scored from a declared four. The turret alignment hold prevented further feed. Preserve as a partial trial. The 3000 RPM preset and deployed code are unchanged.


### Dec 22 repeat the 3025 RPM scoring setup

Installed and verified APK SHA256 B2AB982545512EAFF87B70718006065A5C11846AB47745BBBD6F1E4BFD28997E. Fixed Red Pollen now defaults to 71 deg and about 3025 RPM after RB without extra taps. See [first-feed reference and replay](hardware-map.md#fixed-volley-alignment-after-the-first-feed-dec-22) and [controls](../doc/controls/controls.md#shot-route). The first feed still requires the normal 2 deg check. Small drift after first feed is limited to 0.20 deg from the recorded angle when beyond 2 deg, up to 2.20 deg absolute error. Persistent alignment loss stops the trial in 1 s. Physical retest pending. The last four-ball run had one exit. Check for three remaining before loading.


### Dec 22 fixed Red Pollen 3035 RPM

Installed and verified APK SHA256 FA59DD3870A76A78223BC30D7DB510B0C5F7D024F930B5689F7D09F2F4BA7E65. See [timing replay](hardware-map.md#five-rpm-adjustments-dec-22) and [controls](../doc/controls/controls.md#shot-route). Fixed Red after RB now targets 3035 RPM at 71 deg and +14.58 deg. D-pad taps change 5 RPM. Repeated feeds may restart at 95% once aim and motion checks are satisfied. First feed unchanged. Software checks passed. Physical retest pending.


### Dec 22 longer four-ball feed

Installed and verified APK SHA256 6B3C9910FD7B6C92E2FAAAECA6A88CE6FC8BE55BD6684E51EC8E5AEC5D48504B. Retained cadence and fixed Red 3035 RPM, 71 deg and +14.58 deg. See [belt timing, recoil and low travel cutoff](hardware-map.md#longer-four-ball-feed-dec-22) and [controls](../doc/controls/controls.md#shot-route). Desktop tests passed. Physical retest pending. Expansion Hub 2 missed its initial startup ping.
After restart, module 2 responded at 14:44:39 and Dashboard confirmed the robot idle without warnings or errors.

### Dec 22 fixed turret correction after no feed

Installed and verified 299741ED0192C6A5C45090DB02F38381178FCDDE612C8EE114A7349100E18811. Idle with no dashboard warnings. See [turret overshoot](hardware-map.md#turret-overshoot-before-feed-dec-22) and [retry controls](../doc/controls/controls.md#shot-route). Software replay passed. Actual servo response pending.

### Dec 22 fixed Red Pollen 70 deg at 3035 RPM

Installed and verified 290F8C2BE8D10407CC81CA6ED975612A5BD00F34E583E87F5F21A0024EB293AF. Idle with no warnings. The [fixed four-ball index gain](hardware-map.md#red-pollen-70-deg-and-faster-index-dec-22) is now capped at 20 on both alliances. [Controls](../doc/controls/controls.md#shot-route) updated. Actual spacing and landing depth still need a run.

### Dec 22 fixed Red Pollen 3040 RPM, 70 deg and index P 25

Installed and verified DF847A3697156A7209B1B248FC02271DC4A50FBAB1CD36342BB3DC4A2575F510. Idle with no warnings. [Previous four-hit trial and first feed delay](hardware-map.md#red-pollen-3040-rpm-dec-22). [Controls](../doc/controls/controls.md#shot-route) updated. Full-speed check retained. New preset awaits field test.

### Dec 22 restore index P 20

Installed and verified D862E5BFD2BB902ACF0A914130C4AD1355C16285E5AA10033C345D162E2D75E7. Idle with no warnings, 10.807 V. [One hit compared with four](hardware-map.md#restore-index-p-20-dec-22). [Controls](../doc/controls/controls.md#shot-route) updated. Unchanged 3040 RPM and 70 deg preset. Physical check pending.

### Dec 22 eight seconds total for four Pollen

Installed and verified 5061B50B8AE1DC8E0122580FA38A9D938FE987152004160BB3527609ECD37BC6. Dashboard idle with no warnings. [Eight-second clock](hardware-map.md#eight-seconds-total-dec-22) and [controls](../doc/controls/controls.md#shot-route). Station defaults remain 3040 RPM, 70 deg, P20. Before installation the operator [reported three hits](<../Robot Hardware/ShotRoute/Route-1797981850161-notes.csv>) at these settings in the B-cancelled run. Launch count unconfirmed. No physical test of the new timer yet.

### Dec 22 manual A hold for fixed Pollen

Installed and verified B734D9384A0D579FCBDE27C239B6E670EF8AE23837B931C54485F8B6E70F72F2. Idle without warnings. [Manual READY](hardware-map.md#manual-ready-for-four-pollen-dec-22) starts four without intake confirmation. Down then hold A for one. [Controls](../doc/controls/controls.md#shot-route) updated. Hardware retest pending.

### Dec 22 team-approved Red audience Pollen preset

Use 3035 RPM, 70 deg, pose-based yaw about +14.58 deg CW, P20 and 8 s total at robot center (48, 24, 90 deg). [Run and follow-up results](hardware-map.md#approved-red-pollen-station-at-48-24-dec-22). Subsequent two graded runs scored 7/8. [Controls](../doc/controls/controls.md#shot-route) updated. Build 21734B4C85EAF7A4C13EAC9CBF2125296D3B31914B998725982C6CD820744D1B passed software tests.

### Dec 22 separate station 2 entry

[Red fixed station 2](hardware-map.md#red-fixed-station-2-dec-22) at (60,24,90) uses a fresh drive-off OpMode. Manual transfer only. [Controller guide](../doc/controls/controls.md#shot-route). Build 487991500CEFA643671FD6EE23E7813F8E6134217874D1E2260C28A38D446D17 includes station 1 at the approved 3035 RPM. Software checks passed. Station 2 physical calibration pending.

### Dec 22 - Shot Route Drive

Installed and verified debug APK AB5185E7A359BB0FB515EE7370ABBD1E374282DF6EBA43C83116696464C6F5AB. Dashboard listed Shot Route Drive and was idle. No physical drive or shot test performed on this build. Keep both stationary entries. Red audience begins at center (48,24,90 deg), approved 3035 RPM and 70 deg Pollen. RB from READY drives to (60,24,90 deg), estimated -9.49 deg turret. LB returns, B brakes. No automatic advance. Use the [controller guide](../doc/controls/controls.md) and [station table](../Robot%20Hardware/ShotRoute/Red-Drive-Stations.csv). All 26 directions checked on desktop. Verify the 12 inch strafe empty first and collect RED_DRIVE grades at stops 2 through 14.

### Dec 22 - Shot Route Drive travel diagnostics

RR-1797984947239-ShotRoute_RED-327137727.log showed RB at 87346 ms and TRAVEL to station 2, with the pose staying near (48,24) until timeout at 95408 ms. No wheel command data in that build. Pedro 3.0.2 desktop replay at that pose requested about -0.370 strafe. Physical cause unknown. Installed and hash verified 70006EFDB74205434A3171F1F835FB825C49D56AB8F955A038D0506A72CE7138. Shot Route Drive sets all four drive motors to RUN_WITHOUT_ENCODER at zero, logs wheel commands, power readbacks and ticks, and stops on 850 ms without 0.25 inches of progress outside arrival tolerance. No increase in speed. Physical retry pending.

### Dec 22 - Red drive under-load readings and Pollen trials

[Six failed moves](../Robot%20Hardware/ShotRoute/Drive-stall-1797985549932.md) gave matching SDK commands/readbacks but no X movement. TeleOp strafe works according to the driver. Voltage sag versus inadequate initial drive power remains unresolved. Installed and hash verified 005F269C97F74E9B9431B8A1D7BA4102B11E8029403BEC26C0A9F7258AFC60C2. Drive power unchanged. Compare startV, minV and four current readings on the next empty drive attempt. The desktop suite verifies station 2 Pollen at 3035 RPM / 70 deg, one or four declared Pollen with zero inventory, guard timing and RED_DRIVE CSV grades. Only load at rest after the driver verifies placement. Physical verification pending.

### Dec 22 - Pollen and Nectar calibration data

APK 5A806631A940C6BDA4F342A69FF4EC1D9CAAFAF944B3B11BC989BBD66140FFD9 installed and verified idle. From READY, RT selects Nectar and LT Pollen. Down declares a single on the selected lane. Up is Pollen x4 only. See the [controller guide](../doc/controls/controls.md). Regression checks covered lane-specific grades, frames, CSV write retry, mixed sessions, prior frame paths and rejection of wrong-lane paths. Physical Nectar shots pending. The station 2 Nectar model predicts +6.46 deg, hood 74 and 2961 RPM. Do not transfer the approved Pollen preset to Nectar.

Latest [drive attempt](../Robot%20Hardware/ShotRoute/RR-1797986174237-ShotRoute_RED-907128342.log) was a held RB at 11348 ms, release 12767 ms, stop for no progress 12221 ms. The 12150 ms sample shows 11.497 V vs 12.345 V before movement and FL/FR/BL/BR 3.21/2.72/3.26/2.46 A with no measurable X change. No conflicting READY RB action. No change to drive speed or no-progress protection. Use stationary testing pending physical drive diagnosis.

### Dec 22 - Nectar hold from Manual READY

[Blocked attempt](../Robot%20Hardware/ShotRoute/RR-1797986775086-ShotRoute_RED-1727501653.log) had P=0 N=0, A down at 62901 and up at 67746. Fixed Shot Route and Shot Route Drive now use the guarded A hold for one manually declared Nectar after RT even when N=0. Release RT and wait for Manual READY before holding A alone for one second. The existing four Pollen hold, Down single, separation of logs and stationary gates remain. This supersedes tap A for counted Nectar at these stops. See the [controls](../doc/controls/controls.md). Debug APK 5E3C9E9126C25B90C4A04FCCAD8D4021B939B45DCD1DA3C60DCF5D975BEACC02 installed and hash verified. Hub idle, no warnings. Desktop replay passed. Physical shot pending.

### Dec 22 - Nectar belt recovery

Manually declared Nectar calibration only. Driver reports the first ball scored and others missed. Treat prior GRADE entries as unreliable for individual ball outcomes. See [hardware notes](hardware-map.md#nectar-feed-spacing-at-red-station-1) and [controller guide](../doc/controls/controls.md). Interpreted reduce by 5 as 100% to 95% feed power. Pause below 96%, resume after 150 ms aligned and at least 98.5% of target. Replay of measured drop and synthetic recovery passed. Debug APK EA4657D9B75A5060FB51E815EB69A71AF08831294BFBE97557C69C3C79CC9E64 installed, hash verified and idle without warnings. Shooter presets unchanged. Physical confirmation needed.

### Dec 22 - 3180 RPM Nectar reference

Driver reports all scored for [session 1797988666584](hardware-map.md#red-station-1-nectar-all-scored-session-1797988666584), the last completed trial before the message. Station 1 Red audience (48,24,90 deg), 72 deg hood, +28.40 deg CW, 95% conveyor. Two visible flights followed by a recovery timeout with turret alignment lost. Keep the observed outcome separate from the timeout and from the subsequent 3250 RPM attempt. Reference recorded only, no change to installed settings.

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

### 2026-12-22 | Red station 3 manual collection
Driver confirmed placement at (72,24,90) after session 1797998736948 attempt 10. Next fresh Shot Route 2 session for this stop uses station 2 as a manual control interface. Attribute both lanes to station 3 until driver moves. Preserve raw logs. Attach physical pose separately and add measured displacement relative to (60,24,90) for estimated field pose. Raw station, range, model and aim deltas refer to station 2. Match the next session by ID before importing. No station 3 successes yet.
At x=72 the Red audience model returns Pollen -30.725 / 72 / 3003.21 and Nectar -17.434 / 73 / 2970.65 (turret, hood, RPM). Transferring station 2 command corrections at nominal pose and rounding to reachable steps from the original installed presets gives Pollen -30.99 / 68 / 3050 and Nectar -25.74 / 71 / 3170. Unverified trials only.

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


### RED pollen trial 1798052016185
Driver confirmed two launches, one score and one bottom-rim miss. Both are attributed to pollen because only its wheel spun up. The exit counter missed both. Nectar outcome unknown.
Local trial only. At (74.36, 10.65, 99.75 degrees), increase pollen from 3128.22 to 3143.22 RPM. The adjustment fades to zero at 3 inches or 6 degrees from this pose. Hood, turret, controls and the seven reference positions are unchanged. Retest before treating this as a successful setting. No deployment.

### RED audience trial | Dec 23, after 1798053441805
Controls unchanged. At the recorded headings the local nectar targets are 3102 RPM (69.86,9.75,93.62), 3037 RPM (63.25,13.69,79.60) and 3080 RPM (76.34,12.76,96.72). These are trial reductions of 15 RPM, fading to zero by 6 degrees or respectively 3, 0.31 and 1.24 inches. The earlier session did not identify which of its two poses produced the bounce. Pollen stays unchanged at these three points. The earlier pollen trial at (74.36,10.65,99.75) is 3143 RPM and fades out by 2.75 inches. Recheck on field.

### RED nectar trial 1798054453295
The driver reported excess nectar power. Attempts 4-6 first fed at 12.043, 12.437 and 12.629 V with 3000, 2957 and 2957 measured RPM against 3084 commanded. Counts unconfirmed. The previous local adjustments missed this pose. New local target 3069 RPM at (73.64, 13.26, 96.68 degrees), fading to zero correction at 0.74 inches or 6 degrees. Hood 69 degrees. No voltage scaling, controller changes or deployment. Log reached its size limit at 352.15 seconds. See Shooter-voltage.html and Voltage-feeds.csv in the ShotRoute folder. Rebuild with BuildVoltageView.py.

### RED extended logging | 23 December
Local TeleopMech RED build. Shot log on Driver Station shows percent used, capacity and a restart reminder at 90%. Complete the volley, then STOP and reinitialize with the correct pose. Bindings unchanged. Only TeleopTuned_RED gets 16 MiB with at least 48 MiB free, otherwise it retains 4 MiB above the 32 MiB minimum. The last 24 runs are retained. Unchanged empty hive waits sample at 2 seconds. Active shot trace cadence is still 75 ms plus transitions. CheckRunCapacity verified the limit and cadence on desktop. Replay estimates of 68-86% fewer bytes reflect long empty periods and do not promise a shot count.

### 23 Dec 2026 | TeleopMech rear pickup | e31e8cd
G1 holds RB with sticks centered to seek. Release ends seeking and leaves intake on. G2 B brakes and cancels. While held, an unread crossing can return to READY after both raw entrances stay clear for 200 ms. A valid obstruction without a usable color for 900 ms permits one timed reject per hold (60% reverse for 700 ms). Keep clear of the roller. No inferred inventory, no drive during recovery. An obstruction present before arming can block seeking. Check Seek telemetry, stop and clear the mechanism with power off if necessary. RED records SEEK diagnostics at roughly 5 Hz during requests. Logging capacity up to 16 MiB. The deployed build also includes the 3069 RPM local nectar trial near (73.64,13.26,96.68). The offline fitted surfaces remain separate.

### Adaptive Shot Practice RED | 2026-12-23

Separate calibration TeleOp. The [driver guide](../doc/controls/controls.md#adaptive-shot-practice-red) and [session notes](<../Robot Hardware/ShotRoute/AdaptivePractice.md>) cover controls, checkpoint modes, collection cadence and analysis. G1 drives between stationary shots and can reload during review. G2 labels each ball per lane and taps RT to commit the whole volley. Confirmed results adjust local practice offsets for subsequent shots. Keep the original match maps until separate field validation and approval. No moving shots, automatic seeking or autonomous route.

Installed and read back debug APK SHA-256 8986D9043B4FA3323DC1302D8320462DBD39D4BBEC3D4C10E9243B220C0769E1. Desktop replay and registration verified. Physical accuracy and Hub log capture await the first driver session. Check the first 3-5 confirmed volleys, then archive every 10-15 volleys or battery change and before a new build.

### Adaptive practice update | 23 Dec 2026
The first field test showed four X taps against only two Pollen confirmations. A second test recorded one Pollen and one Nectar with four reported Pollen loaded. After restart the previous pose was lost. Updated Adaptive Shot Practice RED with optional G1 Y pose resume during INIT, G2 LB/RB plus up/down to edit live or review counts and expansion of review labels to capacity. RT saves corrected counts. First use after repositioning is station 1 at (48,24,90). No inventory restore. No change to competition shooting settings.
Installed APK SHA-256 17A67A5F78C83A9CEC8138CDF0EC47A97AAA5F308D7395AF949949E762C1B184 and verified registration, idle and no warnings. Desktop tests passed for corrected 4/4, resumed pose, intake retry and timeouts. Live validation pending. See [field guide](../doc/controls/controls.md#adaptive-shot-practice-red).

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

### Latest code handoff | 25 Dec 2026
See [repository handoff](../BIOBUZZ_2026/HANDOFF.md) for the post-V5 intake fix, operator procedure, tuning limits and pending physical checks. version-5 remains fixed. Parent records and controller cards were retained.


### Adaptive paired-bed recovery | 25 Dec 2026
Adaptive Shot Practice RED now retains entrance color evidence through a short unread crossing for both Pollen and alliance Nectar. Recovery requires both entrance distances clear, fresh clear-to-blocked transitions on each sensor of the selected bed, and 150 ms of consecutive paired blocked readings. Missing or invalid bed samples reset the dwell. Opposite-bed crossings, conflicting colors, disallowed routes and capacity limits block this recovery. Existing single-edge Pollen paths remain available. The original 400 ms stopped verification window is retained. Confirmation logs LATE_POLLEN_STABLE_PAIR or LATE_NECTAR_STABLE_PAIR and starts bed release directly without additional forward transport. Only one inventory event is emitted.
The Pollen trace from Session-1798237427502 and a lane-mapped Nectar version pass, along with the existing intake recovery checks. Nectar replay is synthetic and both lanes require physical validation. No controller binding changes. Hold RB through storage, release at FULL or fault, and verify actual bed inventory before G1 A acknowledgement.

### Paired-bed recovery deployed | 25 Dec 2026
Commit 1bffea4 installed on Hub 7c39aa9f19f0a212. Pulled installed base.apk and verified matching SHA256 FC0B51B3373FC83F1B218BADCFFCCDB665022953AB631B5040414C5A67EE58F8. Robot remained in $Stop$Robot$ with no warning or error. Battery 11.305 V idle. Physical intake retest remains pending for Pollen and Nectar. No OpMode started during deployment.

### Dip diagnostics and operator lane confirmation | 25 Dec 2026
Adaptive Shot Practice RED preserves a Pollen speed reference and pending dip across feed pauses no longer than 250 ms. Existing replay and false-exit tests pass, including a new pause/resume case. Recent Pollen CSV replays remain 3/3, 0/0 and 1/1 baseline/updated estimates in sessions 1798243447504 attempts 1/2 and 1798244309564 attempt 2. These replays do not recover the operator-reported missed launches. Do not claim complete automatic counting. Nectar detection thresholds are retained to preserve the successful N2 result. POLLEN_DIP_CHECK and NECTAR_DIP_CHECK record candidate and confirmation evidence, wheel/reference speed, encoder drops, belt travel and acceptance guards.
While firing a single active lane, G2 right stick click explicitly confirms that the currently feeding lane is physically empty. Only use after observing every ball leave that lane. The control requires a live feed anchor and stationary chassis. It sets that lane inventory to zero without inventing automatic dip exits. A sequential volley may then advance using normal aim/speed checks. It grants up to 12 more seconds for completion, capped at 24 seconds from volley start. MANUAL_LANE_EMPTY records accepted or rejected confirmation. During review the same button still means launched with unknown score. Grade all actual results, including missed estimates, then RT save. Manual override with an estimate mismatch excludes timing-based model evidence through the existing reliability checks. Physical validation remains pending.

### Dip update installed | 25 Dec 2026
Commit 7258484 installed and read-back verified SHA256 1EC33FFB04E14ADFF1CA45464DB446D36666CE8AF0F9EED631ACBC93C5208166. After app initialization, Hub available in $Stop$Robot$, 12.585 V, no errors or warnings. No OpMode or drive started. New G2 right-stick firing empty-lane acknowledgement requires field validation. Confirm automatic counts against observed launches, then RT save every lane. The pause regression and existing detector checks pass. Recent raw replay undercounts remain, as recorded above.

### Nectar short entrance routing | 25 Dec 2026
User preference applies to all future work. Do not commit or push to Git until explicitly asked. Robot deployments requested in this session remain authorized.
Session 1798246208986 counted P2 correctly, then saw one Nectar entrance vote at decision 43197 ms. The splitter remained closed because normal voting needs two samples. No bed arrival followed and BED_UNCONFIRMED stopped intake. Operator confirms the Nectar gate failed to open. There were no shots in this imported session.
Adaptive RED now commands the Nectar splitter on an active entrance crossing with an unambiguous alliance Nectar reading, available capacity and a permitted route. If the entrance clears after this single reading, enter normal Nectar transport and refresh the existing gate hold. Bed evidence remains required for counting. No-color, opposing-color, mixed-color, Pollen-only route and full-Nectar cases cannot take the single-reading Nectar route. A Pollen-only or simultaneous bed crossing on this route stops with BED_LANE_MISMATCH. Existing dual-vote handling and Pollen storage remain. NECTAR_ENTRANCE_GATE and NECTAR_SHORT_CROSSING_ROUTE record the new actions.
The intake regression subset passes, including the exact entrance samples with a synthetic later Nectar bed arrival, wrong-color/capacity/route cases, lane conflict, prior recovery and Pollen indexing. Physical Nectar transport needs retesting. A replay cannot reconstruct the bed readings the corrected physical gate will produce.

Nectar short-crossing fix installed locally on 25 Dec 2026. Read-back APK SHA256 F716EB81CDCD26A2920B6058F3C68C0A49FDEE0ACA8EFDBD410D70A442D5AB38 matched the build. Hub returned available and stopped with 12.537 V and no warnings or errors. No OpMode started. Intake regressions and Android build passed. Physical one-Nectar gate test pending. User explicitly requires no Git commits or pushes until asked, and none were performed for this update.

### Nectar-only prefeed turret correction | 25 Dec 2026
Session 1798246861024 stored N2 with the Nectar entrance gate fix. The operator reports wheel spinning but no forward feed. Logged N target about 3200.68 RPM was reached. Feed remained zero because command +20.003 degrees measured +24.26 to +24.30, ending TIMEOUT with Waiting for turret, +4.30 degrees, no trims. Stored balls remain physically unlaunched.
Adaptive RED now permits the bounded encoder correction before first feed in Nectar-only attempts. Previously all correction eligibility required Pollen-only. Nectar accepts stable errors up to 5 degrees for correction, retaining the existing first step capped at 2.5 degrees, one 1-degree follow-up, one overshoot backoff and at most three steps. Normal Pollen correction limit stays 3.5 degrees. All commanded pulses remain within +/-105 degrees, each step must settle and the original firing tolerance remains. Correction is disabled once forward feed begins, while moving/loading, for mixed initial volleys and when both lanes are armed. TURRET_TRIM logs each correction.
CheckAdaptiveNectar.java replays the recorded encoder error for both signs and requests the first trim at 2246 ms in the desktop harness. Stuck feedback, excessive error, ineligible state and synthetic convergence checks passed. Build passed. Physical response needs validation. User has pressed STOP. Keep code local, no Git push without explicit request.

Nectar prefeed trim update installed locally and read-back verified. APK SHA256 EAABC7FE1E57A3A37C71FCC6641591C5BF892D035A9ED7B505E6F10C902939FA. Hub available and stopped, battery 12.471 V, no errors or warnings. Pollen turret regression and Nectar error replay passed. No Git commit or push. Physical correction response remains pending. The prior approximately 0.88-degree tuning result is not a guarantee across all approach directions and loads. This trace establishes zero Nectar correction steps and +4.30-degree residual error, not the mechanical cause of the initial positioning error.

### Nectar slow response final trim | 25 Dec 2026
Session 1798247797627 stored N2 correctly. Nectar reached target speed but forward feed stayed zero. First aim trim -2.5 degrees requested at 2012 ms with error 3.903; second total -3.5 at 3088 ms with error 3.991. Error slowly fell to 2.67 degrees at 12-second timeout, still beyond the normal 2.1-degree Nectar gate. No launches or confirmed outcomes. P0 N2 remains physically loaded per failed-feed report.
For Adaptive RED Nectar-only prefeed correction, a third same-direction 1-degree step is allowed only after at least 0.5 degrees of measured convergence relative to the first error, at least 1500 ms after the second move and the existing stable-error dwell. Maximum three steps, total trim up to 4.5 degrees. If the encoder has not responded, no third same-direction step occurs. A measured overshoot can instead use the existing bounded backoff. Pollen logic and Nectar feed tolerance remain unchanged. Commands remain within +/-105. No correction while feeding/moving/loading.
CheckAdaptiveNectar replays both failure traces and both signs. The slow-response trace requests the third step at 4728 ms; synthetic and stuck-feedback cases pass. The physical response after that extra step remains pending. Operator pressed STOP. Keep updates local and deploy only to robot, no Git commit or push.

Third bounded Nectar trim update installed and read-back verified. SHA256 6B457C31F152583F687EDF7A3052E2696E4C143843910F16B90F0A5B3EB651BF. Hub available in $Stop$Robot$, 12.371 V, no warnings or errors. Physical retest pending. No Git commit or push. Replay of slow response requests three steps at 2012, 3088, 4728 ms for each mirrored sign. Existing Pollen corrections and bounded-gate checks pass. Operator should restore physical station 1 and actual N2 after restart, then test one Nectar-only volley and confirm observed launches and grades.

### Adaptive intake color frames | 25 Dec 2026
Session 1798248362180 counted one Nectar and one Pollen before a second Nectar jammed at the gate. All classified colors were zero throughout that 1.2-second blocked entrance, ending COLOR_TIMEOUT, P1 N1. Left distance was 26-41 mm within its read window. Right was about 24-32 mm, beyond its 20 mm routing gate. No fresh bed arrival occurred. No raw channel values were available in the old intake CSV to explain the unknown hue.
Adaptive intake now reads a combined NormalizedRGBA frame per sampled sensor instead of separate red, green and blue calls. Convert to 65535-scaled channels and keep the existing maximum-normalized HSV classification and all thresholds. During an active crossing the right sensor may sample to 40 mm for raw diagnostics only. Routing still excludes samples outside the existing right routing threshold. Intake arming, stored counts and Nectar single-reading gate behavior remain unchanged.
INTAKE_COLOR_FRAME events record distances, scaled RGB, channel sum, normalized HSV, classified result and sampled flags for both sensors, at most once per 100 ms during collection and additionally on a fault. A zero class with sampled=false differs from a sampled unknown. Use empty, Pollen, Red Nectar and Blue Nectar measurements under current lighting before changing hue, saturation or gain. This update does not prove detection of the jammed ball. Mechanical position and sensor visibility still need physical confirmation. Build validation required before deployment. Keep changes local, no Git commit or push.

Final combined-color-frame APK installed and read-back verified SHA256 2C1F07932F9A9B6C3015BDBCCF73B1896580BD020B4F0842EABDE9D0FA36F8BC. Hub available and stopped, 12.257 V, no warnings or errors. Dark/zero frames correctly retain sampled=true when read. No OpMode started, no Git commit or push. Android build passed. Physical color recognition still needs a one-Nectar retest after clearing the jam and restoring actual stored inventory. The raw logs are needed before any hue/gain change.

### Red Nectar glancing-color fallback | 25 Dec 2026
Session 1798250152925 confirmed two Nectar launches with two detected exits, EMPTY and a saved review (one scored). Operator reports the subsequent first Nectar counted, second Nectar jammed. Logged second crossing ended COLOR_TIMEOUT with N1. Raw samples show left hue 46-56 degrees, saturation about .49-.54 and level 464-533 while inside 37-44 mm; Red Nectar classifier range is 15-35 degrees. Right sampled hue around 158-160 at 29-33 mm appears dominated by the ramp and remains outside its routing window.
Adaptive Practice now uses AdaptiveIntakeColor as a provisional left-only Red Nectar fallback on two consecutive active near samples no more than 200 ms apart. Require previously unknown class, finite 0-50 mm distance, hue greater than 35 through 60, saturation at least .45, normalized value at least .5 and 65535-scaled channel sum at least 300. Preserve existing known classes, reset evidence on nonqualifying samples and retain all bed/count/capacity checks. This adjustment is limited to Adaptive practice. It does not make a ball count before reaching the bed. Test class AdaptiveIntakeColorTest replays the observed values and stale/dark/far/inactive/conflicting-class cases. Physical false-routing and pickup validation remain pending.
Operator pressed STOP. User requires no Git commit or push until explicitly requested. Build and robot deployment records follow.

Deployment blocked after build and tests passed. ADB reports no connected devices, no mDNS robot service, and no route on the Hub subnets. The workstation is on a different Wi-Fi network. The installation attempt failed before any APK transfer. The glancing-color fallback remains local and has not been installed. The previously installed combined-color-frame version remains the last verified robot version. Reconnect the robot USB to install this prepared update. No Git commit or push.

Red Nectar glancing-color fallback installed after USB reconnection. Installed APK pulled back and verified SHA256 B3917B983CF8D31521306B7F5519FE7EA59CFCE8B972C58E6AF7522B2FB95362. Hub returned available in $Stop$Robot$ with no warnings or errors, 11.768 V idle. Physical pickup retest remains pending. No OpMode started and no Git commit or push. This installation supersedes the preceding blocked-deployment note.


### Prepared turret calibration in progress | 25 Dec 2026
See [live retune records](<../Robot Hardware/ShotRoute/TurretBench/Retune-2026-12-25/README.md>). Adaptive-only staged clockwise inverse-map aiming and encoder recovery are being tested. Empty encoder sweeps cover +/-92 with command clamp +/-105. Powered N selected-lane run1798257728037 acquired all7 targets within its unchanged2.1-degree running gate; median5036ms, no later excursion. Acquisition uses1.5 degrees plus a500ms bounded-spread window and freshness150ms. No encoder-zero changes are made to hide aiming error.
Combined-load testing exposed a repeated Pollen wheel slowdown on negative turret motion, most recently385.7RPM at about5.97A with N and conveyor still running. Protection stopped all motors. Static clear/free inspection was confirmed by the user. A stationary negative-angle test is pending to separate position from motion effects. The complete powered sweep is not yet accepted. Drive has not been run. No Git commit or push. Temporary bench APK currently installed; final production APK and deployment verification remain pending.


## Controlled pulse comparison: physical slowdown confirmed (2026-12-25)
User confirmed the Pollen wheel turned normally facing forward but barely moved in the second pulse at negative turret angle. This is physical slowdown, not merely missing encoder feedback. Root cause remains unproven.
Latest complete controlled test: feedback-run-1798264501325.csv, metadata and summary JSON in this folder. Turret raw command -90 degrees, all other motors OFF, Pollen open-loop 20%, two one-second pulses per state. BOTH_SPINUP moved 2/4 encoder ticks; P_ONLY_SPINUP 21/5; P_ONLY_FEED 37/10; BOTH_RETURN 28/34. Peak RPM 42.86..171.43; max current 1.84 A. Both measured hub supplies stayed >=12.961 V. Changing inactive Nectar hood and bed did not restore normal forward performance. Prior controlled forward 3-second pulse moved 707 ticks, peak642.86 RPM; same-run negative pulse only8 ticks, peak42.86 RPM (feedback-run-1798263571046.csv).
Do not conclude a specific wire/contact/hood fault from these data. Stop further powered negative-angle tests pending physical inspection with power OFF. Do not increase PIDF to force motion. Early powered-load tests lacked explicit hood/bed/gate setup and cannot validate production gains or a loaded turret inverse. Candidate low-voltage PIDFs and prepared turret changes are NOT accepted or ready for normal shooting. Temporary diagnostics currently remain installed; final production cleanup/build/readback verification is pending. No drive commands, Git commit, or Git push performed.

### Competition readiness execution target
Follow [.codex/competition-readiness.md](competition-readiness.md) as the user-approved milestone roadmap. Prioritize the reliable competition baseline and measured integrated tests. Current first blocker is the angle-dependent Pollen wheel slowdown; moving shots are a later upgrade. Track completion evidence rather than treating candidate code as validated. No Git commit/push without explicit request.



### Comprehensive competition plan | 25 December 2026
Team confirmed competition on the upcoming January 4 (2027) and full-field access. The expanded [competition readiness roadmap](competition-readiness.md) supersedes the earlier nine-milestone numbering with M1-M15. Scope explicitly includes ball seeker, Flower intake, Flower shots, simultaneous intake/shoot arbitration, moving shots, both alliances, autonomous handoff, failure recovery, inspection preparation and verified release. Target freeze January 2 and dress rehearsal January 3. M1 remains blocked by angle-dependent Pollen wheel slowdown. Code audit: existing combined Flower states service intake and transition to shooting when full/empty; they do not establish concurrent operation. No actual controls or hardware behavior changed in this planning update. Current event rules must be verified before legal/inspection acceptance. No Git commit/push without explicit request.


### Integrated readiness campaigns | 25 December 2026
User directs combined data collection across unresolved areas for faster resolution. Follow the integrated campaigns in competition-readiness.md and ../Robot Hardware/CompetitionReadiness/INTEGRATED-TESTS.md: A known-state repair/load characterization, B field pickup-to-Hive, C Flower pickup-to-shot, D stationary intake/shoot concurrency, E matched moving shots, F complete auto-to-TeleOp matches. Each cycle supplies multiple independent milestone measurements; preserve pass gates, observed versus estimated outcomes and UNKNOWN data. New concurrency/motion features need implementation and isolated entry checks first. Logger coverage audit is pending; documents do not claim it is implemented. Current first blocker and no-Git preference remain unchanged.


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


### Wide combined run and voltage report | 26 December 2026
Wide combined candidate run1798343292231 completed4poses(-92,+92,-50,+20), wheels3035/3245RPM and belt95%, no protection stop or recurrence of cable-dependent wheel stall. Selected-lane acquisition at-92 was3700ms and+20was3164ms. +92 and-50 did NOT acquire within8s; final500ms angle spreads6.548deg/1.714deg show correction still moving. Do NOT treat those as settled map errors or claim full-range aiming passed. Mechanical cable fault has not recurred in tested runs; M1 broad acceptance remains bounded by tested envelope, M4 still needs aiming-speed/correction work and loaded-ball validation.
Requested voltage correlation saved in Retune-2026-12-26/VOLTAGE-REPORT.md, per-step CSV/JSON and voltage-rpm-comparison PNG/PDF via analyze_voltage.py. All are empty mechanism trials. Pre-spin minhub medians~12.44-12.46V; cold-start minima10.942V baseline versus10.671/10.658V candidates; steady~11.7V. Candidate P first speed-band entry1705ms, acquired3173ms cold at+20. Baseline initialP steady2871RPM versus candidate~3021-3043RPM; profiles and harness changed, so not a pure causal voltage comparison. Do not derive compensation coefficients from these correlated transient samples. Need matched battery-condition ball trials; keep per-lane real outcome grades.
Robot stopped after wide trial. User asked next step: physically place robot center48,24 heading90(+Y), select Adaptive Shot Practice RED station1 in INIT and verify displayed pose. Start, holdG1RB and supply ONE Pollen, report count/final storage. No shooting requested yet. This starts M3 integrated collection checks; M2 full drive/vision checks remain pending and no drive was commanded here. Parallel preparation installed/readback verified; no Git push/commit.


### M3 first Pollen check | 26 December 2026
Session1798343518661 station1(48,24,90),200tick storage: operator confirms one Pollen stored/counted; P1N0 bed-confirmed, release/reverse/reengage/index/settle completed, actual index196ticks. No shots requested. See session field-review.md. Next one Nectar into existingP1 to verify mixed routing/storage. M3 remains in progress, not passed.

M3 mixed follow-up: operator confirms P1/N1 and correct storage. Pull archived in Session1798343518661; next add Pollen then Nectar for P2/N2, waiting for each storage completion. No shot requested yet.


## Second Pollen mixed-load failure and fix
Operator confirms physical P2/N1 but inventory remainedP1/N1 and BED_UNCONFIRMED. STOP recorded255868ms. At192775ms entrance Pollen color was sampled once. Baseline Pbed64.77/41.27mm: right above trigger40 but below rearm45. Left then crossed to6.36mm; right also fell to6.36 but could not produce a rearmed edge. By192960ms both were still close, but held recovery lacked baseline evidence and was restricted to nectar==0. No vote majority, no count or storage release; transport overran into stopped verification and fault.
Fix (Adaptive practice only): capture valid above-trigger baseline even when one sensor is in40..45mm hysteresis, retain fresh edge requirement, and permit held Pollen recovery with stored Nectar under total capacity. Retain Pollen entrance evidence, clear entrance, fresh close edge, partner approach/drop, time bounds, route/gate/conflicting-lane and validity checks. No global threshold, count bypass or manual-success inference.
New regression reproduces original controller failure then passes corrected controller; mirrored positive and negative controls plus complete existing AdaptiveRecoveryTest suite pass. A previous test expecting valid mixed held recovery to fail was updated for intentional behavior. Build passed; stopped install/readback verified SHA2562ebe0c0a4c287775c7d1288b96753c6148b985069a9f947695ab470beb23a0fd. Controller SVG/PNG and guide updated. Graphify graph updated with label warning; lookup check follows. No Git commit/push.
Physical retest pending. Three balls remain physicallyP2/N1 by operator report. To avoid discarding valid stored balls, restart station1, restore known manual inventory at rest usingG1up twice/down once, then holdRB and offer ONE Pollen to test mixed/full-capacity recovery (expectedP3/N1). Alternatively powerOFF clear and reproduce Pollen,Nectar,Pollen. Manual restoration acknowledges known physical inventory after restart; it does not count the incoming test ball or bypass its sensor confirmation.

Operator subsequently removed ALL balls and confirmed clear. Retest now starts emptyP0/N0; do not restore old counts. Repeat Pollen -> Nectar -> Pollen, waiting for each storage cycle. ExpectedP2/N1 automatically after third ball; physical retest pending.


### Shared practice vote timing fix installed | 26 December 2026
Session1798344183379 confirmed operatorP1,N1,P2 storage, then fourth ballNectar stuck at gate with COLOR_TIMEOUT. It was NOT a bed-count confirmation failure in this attempt. First valid Nectar at36440ms and second36523ms were lost against expired blank vote timing; COLOR_TIMEOUT36696ms. Retain raw RGB and distance evidence. Gate-open field is command state, not physical servo feedback.
Simplified practice vote(): one knownColor predicate; first valid color starts the full vote window for every color, replacing the Pollen-only condition. Once evidence exists deadline does not extend. No new state, hue/gate-position/threshold changes, inventory bypass, or changes to normal non-practice timing. Bed evidence remains mandatory. Recorded-distance/timing regression fails before and passes after; negative controls plus complete AdaptiveRecoveryTest and AdaptiveIntakeColorTest pass. left/right arrays in the test are recorded entrance distances in mm, not runtime calibration or commanded settings.
Build passed. Installed while stopped and APK pulled/readback verified SHA256efd84f10548813792ccf80c1793b20dfaf0128498fad708a48a2cdaee76a6d09; Dashboard returned stopped, no warnings/errors,12.594V. No test motors started. Physical retest required: empty restartstation1, Pollen,Nectar,Pollen,Nectar with each storage finished before next, expectedP2/N2. Clear/remove balls only with powerOFF. Controller cards/guide and Graphify updated; graph label warning persists but IntakeController lookup resolves and checkout graphify-out absent. No Git commit/push.


### Complete mixed storage and active-lane shot recovery | 26 December 2026
Session1798344702614: user confirmed P2/N2 stored and counted; inventory/log ends FULL at20790ms with no fault. One complete mixed loading cycle passed, not M3's20-cycle gate. First mixed shot FIRE178386ms initial2/2 SEQUENTIAL, startV12.432/min10.898V. Pollen target3028.98RPM reached3000-3043RPM, turret14.5258command/16.6992measured (+2.1735), zero trims. Feed0 throughout; TIMEOUT12031ms. Operator confirms ZERO launches. STOP230040ms, then user removed ALL balls. No model update/confirmed shot grade from this failed attempt.
Root cause: duplicate guards in AdaptiveShotPracticeRed and MechController allowed correction only when initial/remaining inventory contained one type. Queued Nectar disabled active Pollen correction throughout a sequential mixed volley. Shared fix: HiveGuard.singleAimLane selects exactly one armed lane with stock; waiting opposite stock does not disable it. MechController shares one eligibility predicate for stationary/nonfeeding/nonloading/finite-speed preparation and dispatches existing bounded P/N corrections. Outer initial-load restriction and duplicate global3-trim cap removed; TurretController still caps corrections per aim target. Pollen prefeed speed assistance/dwell now follows active stream pattern instead of empty opposite inventory. Dual shared aim is not given an independent single-lane trim. Existing feed tolerance, travel limits and rate/readiness checks preserved. Normal non-Adaptive match paths not promoted yet.
Recorded mixed AIM replay now requests correction at3694ms while keeping feed blocked pending physical response. Prepared feedback/selector, correction caps and freshness regression passed; build succeeded. Installed/readback verified APK684621127dca1c3dd20289145fe670074bce15b36efb57f0c8ab49b8fa716b17, stopped/no errors,12.581V. No powered shot test started by host. Controller guides/cards and graph updated; label warning but symbol lookup expected. No Git commit/push. Next empty restartstation1, loadP,N,P,N, then driver-initiated mixed volley in clear flight path; observe launch/score counts separately. Physical validation pending.
Historical confirmed-review count audit (multiple older builds, not current accuracy): Pollen12reviews,30observed/18estimated launches (10under-count reviews,0over); Nectar10reviews,13observed/12estimated (1under-count,0over). Archived intake fault events11BED_UNCONFIRMED,4COLOR_TIMEOUT,2BED_TIMEOUT. CSV/JSON in Robot Hardware/CompetitionReadiness. Prioritize Pollen undercount after real mixed feeding is working; preserve manual grades and do not invent exits to force a lane switch.


### Loaded Nectar acquisition contradiction fixed | 26 December 2026
Session1798345778595 N2-only attempt: target20.14004deg, initial encoder22.324(+2.184), first bounded correction reached18.281(-1.859), subsequent unwind1deg barely changed reading18.325, third reached21.709(+1.569). Nspeed near3195target, minV11.195. ZERO feed/launches; timeout12014ms after3trims. Feedback supports a coarse/nonlinear loaded response, not a proven universal subdegree capability. Cause of refusal was stricter1.5deg prepared acquisition while established lane firing tolerance was2.1. It rejected both stable endpoints although inside the normal lane limit.
Fix: prepared acquisition uses arrivalToleranceDeg minus one encoder tick (P1.95605,N2.05605 at8192); running limits remain2.0/2.1,500ms spread<=.30,freshness150ms and existing settling preserved. Correction stops chasing accepted positions; travel limits and existing correction caps retained. Correct diagnostic labelcorrectionPending replaces obsoletecoastWait; telemetry no longer sayswaitingforwheels. No encoder-zero/ballistic target change.
Same recorded trace replay FAILS old1.5gate and PASSES newgate at5205ms with1boundedcorrection and error-1.85879. Prepared/reacquisition/false-ready/freshness/correction-bound checks pass, including recorded Npositions and one-tick hysteresis. Build/install/readback verified SHA25635d66aa0595ea39440e86ab467f87dd72e4e7a050655eb5e65a0833930f820dd, stopped/no errors,12.533V. Physical N2 retest pending; retain stored Nectar rather than repeat intake. Restartstation1,restoreknownP0/N2 at rest(G1down twice),thenG2A with clearflightpath. No host motor/drive test or Git actions.
Count issue remains separate: Session1798345318579 operator confirms2P launched but1estimated; N2neverarmed becausefalseP1remained. Log has PgradesBOUNCE,SHORT but noCONFIRM; Nentries blank, soRTcouldnotcommitallresults. Do not claim saved model update. Use explicitFAILED(stayed-in-bed) grade for unlaunched N when reviewing. Keep dip estimates separate from manual evidence; no new fusion counter is enabled yet.
Requested expanded testing saved in CompetitionReadiness/LOAD-COUNT-MATRIX.md andload-permutations.csv:13countconfigurations,29arrivalorders. Currentmodelrevision6 predictssharedpracticeaim atstation9(42,19,90),P21.90/N24.43/shared23.165deg, approximateRPM3081/3267. This is a computed candidate, not physically validated simultaneous scoring. Next dual trial1P1N then2P2N andasymmetric3P1N/1P3N; record feedmask3 independently from simultaneous spin-up. Do not force shared angle atstation1 wherecurrentplanisSEQUENTIAL.


# Nectar N2: launches/scoring confirmed, counter undercounted

Session1798346269138 at station1(48,24,90), user observed two Nectar launched and reviewed. Logs confirm automatic estimated_launched=1 versus confirmed launched=2,scored=2,missed=0. CONFIRM30347ms committed modelrevision6->7; inventory reconciled from falseN1 toN0. Both shots scored according to driver review. This is NOT a successful automatic-count test.

Turret acquisition fix physically progressed: no trim events, final aimerror+1.48deg, both balls fed/launched rather than refusal. Does not establish all-angle readiness. Start12.423V, firstfeed11.750V, minimum11.270V. Ntarget~3195RPM; firstfeed3300, minimumfeeding2828.57, max3385.71RPM. One accepted encoder/velocity dip at session12209ms, beltDelta859ticks. Remaining falseN1 kept empty conveyor feeding until12s TIMEOUT.

Root next task: lane-specific dip plus forward-conveyor-travel evidence across load configurations; do not guess a second exit from total initial inventory. Confirmed outcomes and automatic estimates remain separate. Next efficient calibration is one Nectar in same opmode/pose/settings, grade/save, then3N and mixed trials from coverage matrix. No code change or motor command made during pull.

First recorded feed at3450ms after request; actual feedgate accepted without turret trims.


### Nectar regulation unified across profiles | 26 December 2026
Session1798346269138 attempt2 singleN: operator/automatic both1,confirmed LONG,remaining0,revision7->8. Firstfeed3342.857RPM vs3195.198target(+4.62%). Previous twoN attemptfirst3300vs3195.3 andautomatic1vs2actual; current evidence does not prove which physical exit caused each speed feature. Found Nectar velocity-request regulator and overspeed readiness guard enabled only for combinedGains. LOADED_LOW was allowed above target, unlike Adaptive Pollen.
Fix applies Nectar regulation/2% upper-speed feed guard whenever Adaptive Nectar control is active across voltage profiles. Keep prior combined-only underspeed assist/short dwell (low profile still uses ordinary370ms first-ready dwell). No PIDF/ballistic target/dip threshold/manual count changes; ordinary non-Adaptive modes remain unchanged. Recorded3343vs3195guard check and existing velocity feedback/dwell/quantization/reset suite pass. Build/install/readback verified3e9c66994b3b94fb9894de1cd1244614daddd3662a0235d6422c5a1603be0f1d,stopped/noerrors,12.498V. User STOPconfirmed. Physical3N retest pending. No host motor tests or Git actions.
Expanded coverage pool:13countcombinations,29arrivalorders; plus22mixedorders at planner-compatible shared-angle candidate gives51 sequential/dual entries in CompetitionReadiness/load-and-feed-modes.csv. Not51mandatoryretestsperpatch. CurrentN2actual2/estimated1 andN1actual1/estimated1 provide initial travel constraints859vs1093ticks; no new fused counter is deployed yet. Need3N/4P andpartial-volley/empty negative controls before promoting merged-impact counts. Manual empty-lane confirmation remains explicit operator evidence.


# EXCLUDED: uncertain first Nectar placement

Operator explicitly disregards Session1798347061023 attempt1 because first Nectar may not have been stored correctly. Treat the entire N3 volley as INVALID for counting, scoring, timing/voltage model fitting and milestone acceptance. Keep raw sensor/motor logs for diagnosis only.

The log shows initialN3,estimated2,unfinished grades SHORT/HIT/HIT, noCONFIRM and STOP UNCONFIRMED at123346ms. Model-start and model-end both revision8: no learning update occurred, so no rollback is needed. Do not reinterpret these grades as confirmed launches/hits or use the2vs3 relationship to tune the dip/conveyor model.

Before retrying3N, verify one Nectar's final physical storage placement after the complete sequence. Entrance/bed arrival detection and displayed count alone do not prove final placement. Physical report is uncertain; no new timing/threshold change justified solely from this volley. Clear/inspect balls with powerOFF.


### Both lanes175tick storage trial | 26 December 2026
Operator clarified N1 reaches shooter when third Nectar stores, not an isolated first-N storage failure. Proposed third-N reverse400->550ms was implemented locally for evaluation but NEVER DEPLOYED and was removed at user direction before the next build. ProposedN200-only trial was superseded before deployment as well. Final user instruction: test4P and3N separately with both storage indexes175, original reverse400ms.
Adaptive practice defaults P175,N175; shared normal INDEX_TICKS250 remains. Explicit practice profiles allow recorded replay200/250; historical recovery tests retain their measured settings. INIT LB Pollen toggle now175/250, Nectar stays175. Pollen175 uses existing short-index position gain16/tolerance/settle behavior, Nectar remains existing open-loop forward stop-at-target with new actualtravel eventNECTAR_INDEX_TICKS_*. LastPollen4th/thirdNectar stillskipforwardindex. No shot-feed pitch, RPM/hood/turret, reversepower/time changes. STARTlogs bothstorageindices, reverse400 andthirdskip.
New regression simulates full4P and3N cycles at175, verifies400ms reverse and correct skip/index/placement states, and all previous adaptive recovery cases pass with explicit historical profiles. Build/install/readback verified48826bd38b19a5c89912cb70d84dd7c933203d9f87167603515c1db0d7f718c5, stopped/noerrors,12.415V. Physical trialpending. No hostmotor/drive tests orGitactions. Guide/controllerSVGPNGs andGraphify updated; graph labelwarning but IntakeController lookup works andno checkoutgraphify-out.
Next: emptyrobotstation1, INIT verifyP175/N175(noLBtoggle), START holdG1RB feed4P oneatatime, waitstorageeach, confirmP4/N0 andphysicalplacement before firing. Then3Nseparately. New storageprofile changes ballstartingpositions: doNOT pool first-exit belt travel from old200/250 storage trials without labeling the configuration.


###175tick P4 physical storage check
Session-1798347942734:operatorconfirmsP4/N0,all4seated/countcorrect. Shot trial pending;3Nstorage next after empty. No codeorrobotcommands during pull.


##175tick P4 volley, confirmed
Operator confirms all4launched/reviewed. CSV CONFIRMED:4launched,3hits,1short,0remaining; automaticestimated1, not4. CONFIRM89420ms,revision8unchanged. Physical/display inventory reconciledP0/N0. Trial is valid storage/scoring evidence; automatic-count failure retained, not a count milestone pass.

Start12.222V, firstfeed11.969V, minimum11.047V; one turret correction, finalerror+.39deg. One accepted dip atbeltDelta455; later candidates at257/316ticks sincecount and543ticks were rejected. At the first later pair, position-drop85/75TPS had mean80 but max85 below existing90TPS threshold, despite large velocity loss and sufficient forward travel. A later67/21TPS pair also failed confirmation while velocity was low. These are useful replay inputs, not proof each candidate equals one physical ball; operator provides total4only. Do not fillmissing3counts from initialinventory or weaken thresholds without empty/partial-volley controls.

Next same-opmode3N storage test at175,oneatatime,inspectwhole stack afterthird before shooting. Reverse400msunchanged;invalidprevious3Nvolley remains excluded. No newcountermodel orcodepush occurred during this pull.


Session1798347942734 subsequentNintake:COLOR_TIMEOUT,0Nstored, rightentrance17..20mmunknowncolor,left~70mm, no bededges. Needphysicalentrancevsbackground clarification before code change;175storage notexercised.


### Empty right-only waiting fixed | 26 December 2026
User confirms previousNintake stopped BEFORE any Nectar was offered. Root caseSession1798347942734 afterP4review: R28->19->18mmunknownhue160,L~70mm, no bededges/count, falseCOLOR_TIMEOUT andRB lock. Not anN175storage failure. User directs indefinite competition waiting; keep jam bounds only after a corroboratedpass.
Adaptive intake now treats clear-left/unknown-right-only entrance as provisional rightProbe, not pending transport. active() remains raw forRGBsampling; needsBed keeps freshbedbaselines; WAITING_FOR_BALL status, zero conveyor/shooter commands, bedsup, rolleravailable, no color deadline or inventory/episode increment. Validcolor(anyP/RedN/BlueN) or separatelyarmedleftcontact promotes ordinary pass. Clear/release/cancel/full resets; pair arming retained. confirmedEntrance telemetry separates rawprobe from genuinepass. Do not use this to infer ballcolor or disable truejam handling. Automaticseeker still conservatively checks rawcontact; emptybaselinemount/vision validation remains M7 work, not silentlybypassed.
Regression simulates60semptywait then eachP/RedN/BlueN intoempty/mixed/nearfullbeds, successfulsinglecount afterfreshbedarrival. Release stops; realleftunknownpass stillCOLOR_TIMEOUT. Existing175full4P/3Ncycles plusallhistorical recovery/rejection/grade/pose tests pass. Build/install/readback verifiedeca4b8ba96c1b13e0bb73745a9a3b0193d34760c6722255e33999d81bba472bc,stopped/noerrors,12.262V. No hostmotor/drive actuation. ControllerSVGPNG/guide andGraphify updated; labelwarning,lookupworks,nocheckoutgraphify-out. NoGitcommit/push.
Physicalnext: emptyrobotstation1,P175/N175,START holdG1RB for10sempty,thenwithoutrestart offerN1,N2,N3 withstoragecompletedbetween. Inspectall3positionsafterthird;donotshootuntilconfirmed. Reverse400ms unchanged. No new dip-fusion counter deployed;P4automatic1vs4 remainsunresolved while storage front-end is stabilized.


### Entrance corroboration and roller-only RGB capture | 26 December 2026
Session1798349191774 faulted COLOR_TIMEOUT with no ball offered: left44..45mm,hue123,class0; right34..35mm,class0,no bed evidence/count. Previous right-only safeguard was insufficient. Both entrance sides, including paired distance background, now remain provisional WAITING_FOR_BALL until recognized color or a fresh bed crossing corroborates arrival. No timed color pass, stored-ball transport, inventory increment or RB fault from distance-only waiting. Preserve bed observation after entrance clears for genuine colorless paired-Pollen recovery; retain first baseline and timestamp first fresh edge on promotion, so stale/weak/contradictory bed evidence cannot be accepted.
Default Adaptive profile adds120ms roller-only capture after corroboration; no conveyor override is introduced by capture. User explicitly rejects pausing conveyor. Capture does not delay RGB polling, does not repeat on every poll and spans early route decisions; cancellation clears it. Existing storage/conveyor phase sequencing retained. P175/N175,index skip unchanged; Nectar reverse500ms per operator, Pollen400ms. Explicit historical storage profiles retain zero capture duration; front-end corroboration is shared by all Adaptive profiles. No normal-match timing change.
Regression covers60s empty distance contacts(right,left,both,paired) for P/RedN/BlueN with empty/mixed/near-full inventories, followed by a counted real ball; full4P/3N175cycles, roller120ms timing, actual corroborated jam timeout and prior recovery/rejection/grade/pose cases. Obsolete empty-contact timeout assertions now expect waiting; jam/late-bed cases explicitly supply one corroborating color sample. Full suite passes; physical empty wait and3N storage test pending. No host motor or drive test, no Git commit/push.

Build/install/readback verified entrance-capture APK f98cfa1d3a63d7e2f74e148de4768c923fedad30452ca5939b63b97ced22f0e3. Stopped/no errors;12.048V. No powered test or Git action. Next Adaptive practice station1,empty10sRB then3N one-at-a-time with storage complete between,inspect final positions.


### Both shooter reverse powers40percent | 26 December 2026
Battery replaced by operator. Requested both Pollen/Nectar shooter motors -40% instead of -20% while reversing. Shared IntakeController.SHOOTER_REVERSE=0.40; existing intake/storage and pre-shot ShotLoad consumers both apply the negative sign. This updates normal/shared reverse consumers as well as Adaptive practice. Conveyor power, all timings, P175/N175 and Nectar500ms/Pollen400ms reverse durations unchanged. Recovery/storage regression passed with explicit -0.40 assertions. Physical placement under increased reverse power pending. No host motor/drive commands or Git push.

Reverse40 build/install/readback verified SHA256 97ebef638628b264b87d60beeb07ed3218217890bacb126c1b138e927af69d21. Robot stopped, no powered test; physical storage check pending. No Git action.


### Competition arrival handling and reverse30 | 26 December 2026
Operator reports Session1798350332397: first Nectar physically stored correctly; second jammed at gate. START station1(48,24,90). N1 color20564ms, bed20989ms,500msreverse, actualforward203ticks(request175). N2 at25068..25453ms has multiple strong validRedN samples hue24..30/sat0.56..0.64, but READY,pendingfalse, gateclosed,belt0,countN1. Not a color-classifier miss: left distance stayed~31mm after N1 and never cleared55mm, so rawactive never reset and the second validcolor was ignored. Raw logs retained; no shots or grades/model changes.
Voltage correlation: N2 sampled11.877..12.227V with no gate/feed command; N1 successfullystored despite11.30V minimum at belt forward reversal. Fresh battery alters open-loop speeds but does not explain the missing gate request. Keep voltage logged and separate command logic from physical speed/placement. Operator supersedes40percent reverse with BOTH shooters -30percent (shared constant0.30); timings unchanged(P400ms,N500ms),indexes175/175,120ms roller-onlyRGBcapture.
Fix classifies a fresh color after150ms colorless evidence without requiring a distanceclear. Observe that quiet interval during transport/storage as well as READY. If newcolor arrives during storage, queue its vote; never switch gate or belt for that queued ball until previous storage finishes. Default Adaptive profile meters rollerOFF during DELAY/RELEASE/REVERSE/REENGAGE/INDEX/SETTLE/GATE, then resumes automatically. Historical explicit replay profiles retain original roller output behavior. Unknown emptycontact waits indefinitely; long gaps do not impose a collection deadline. Genuine corroborated COLOR/BED/INDEX jam bounds remain. Counts still require fresh lane-bed evidence, not color or elapsedtime. Full/cancel behavior retained. No shooter firing setting or drive change.
AdaptiveRecoveryTest passes116 simulated cases:29 valid arrival orders(P/N capacity4,Nmax3),bothalliances,close160ms afterbedarrival or60second gaps. Entrance never distance-clears afterfirstball. Assertions cover storage rollerOFF,queuedvotes,correctlane/countonlyatfreshbed,allorderscomplete withoutfault. Existing empty60s contacts,full4P/3N,index/recovery/negative/rejection/grade/pose suite also pass. Recorded intake replay CheckSecondNectarGate.java now requestsgateonN2 color with no inventedsecondcount. Synthetic/replay validation only; physical cadence/storage pending. Previous gatefix a95213e installed before final continuous/reverse30 update; superseded by latest build. No hostpowered/drive tests or Gitactions.

Continuous-arrival/reverse30 build/install/readback verified 83968df51d96c136a4e002b85b626776c1fedc7644a462a9f97e04795864ec2e. Stopped/no errors,12.773V.116simulated cases and recordedN2gatereplay pass;physicalpending. No Gitaction or poweredhosttest. Nextstation1empty10sRB,then3N;thenemptyrobotmixedPNPN undercontinuousRB with one60s gap. Driverreportsphysicalplacement/countperball;dontshootuntilstorageconfirmed.


### Storage-phase phantom entrance fixed; reverse back20 | 26 December 2026
Session1798350924648: operator offered N1 only, says storage not going down/timeout before N2 offered. Count1 at20223ms; bed-command disengaged0.483 at20268, conveyor-1.0 and shooter-0.30. REVERSE exits20858(actualpoll590ms vs requested500ms), encoder814->264: net-550ticks. This proves belt motion and servo command, not physical servo release. Nforwardindex actual180ticks to444 at21249ms. A new distance-only crossing duringREVERSE at~20460 set pending=true (READY-only probeguard missed storage-phase path). All RGBclass0, yet finishINDEX startedCOLORwithgateclosed, belt+1, thenCOLOR_TIMEOUT22501. Encoder444->3132: unintended+2688ticks, likely disturbed N1 finalplacement. No secondball offered; no secondcount/shot/modelupdate.
Fix: all Adaptive new entrance crossings in READY or storage phases are provisional until color; unknown queuedprobe cannot switch to COLOR, run forward transport or fault. Continue active storage while probing(no earlyreturn except READYwait); don't treat current storage-bed motion as fresh next-ball corroboration. needsBed/unclassified only considerprobes inREADY, preserving true-colorqueue andpoststoragefreshbedevidence. Status displaysactualstoragephase ratherthanWAITINGwhilebusy. Real queuedcolors still vote without changing currentgate/belt untilstoragefinished. Userrequests restore bothsharedshooter reversepowers -20%(constant0.20); conveyor-100%,Nreverse500ms,P400ms,index175,capture120,meteredroller unchanged.
Recorded CheckNectarStoragePhantom.java replay now confirms N1bedrelease/reversecommands,exactly1count,thenzero belt/wheels/no pending/no fault afterindex. Prior CheckSecondNectarGate replay still requestsN2gate on validcolor, withoutinventedcount. Expandedcontinuous-arrival tests232cases:29validorders,bothalliances,160ms or60s gaps,stuck entrance OR repeated clear/unknown-distance rebounds duringstorage/waiting. Allcasescomplete;existingnegative/index/recovery/rejection/storage/grade/pose tests pass. Obsolete indexnoise assertions nowexpect provisional waiting insteadof pendinglogicalpass. Fullbuildpasses;physicalservo/placement andback-to-backperformance stillpending. No hostmotor/drive tests,noGitactions.

Storage-probe/reverse20 build/install/readback verified b700f9f0deb9c78f2d71c8e29bdef4da7642f7ff0234f29e8e5c1f3ba9ec31b9. Stopped/no errors.232arrivalcases andbothrecordedNreplayspass;physicalpending. NoGitaction orhostmotor/drive test. Nextemptyrobotstation1,oneNthen10semptyRBandobservebedrelease/finalplacement;onlythenN2,N3.


### Three-Nectar storage physically confirmed | 26 December 2026
Session1798351342606, station1(48,24,90), APKb700f9f0deb9c78f2d71c8e29bdef4da7642f7ff0234f29e8e5c1f3ba9ec31b9. Operator confirms all3N physicallystoredcorrectly. Logs agree: Nbedconfirmed12107/17238/23465ms,finalP0/N3,no intakefault/falseCOLOR_TIMEOUT. EachN commandsbeddisengaged,conveyor-1,shooters-0.20,reverse500ms. First2forwardindexes measured209/201ticks(request175);thirdskipsindex. Retainphysicalvalidatedsettings;do not silentlyreplace target175 with measured overshoot. Latestintakesnapshot28578msREADY,belt0,N3. Data pulled whileopmodeactive; noSTOPevent inthispull. No shotattempt,gradesormodelupdate; success applies tostorageonly,notshotcountorcompetitionwideacceptance.
Voltage telemetries10.30..12.52V; preserveinrawlogs forloadcorrelation. Currentmilestoneprogress: one completeN3storagecycle passes afterstorage-phase provisionalprobe fix. NextretainedN3shotwhenoperatorflightpathclear,G1RBreleased/robotstationary,G2A;driverconfirmactualNlaunches/hits,gradeeach,andRTcommit. ThenmixedPNPN andfasterarrivals/longidlewithcontinuousRB. No code/deploy/Gitaction duringthispull.


### Post-feed aim recovery both lanes; encoderless competition candidate | 26 December 2026
Session1798351342606 attempt1: operator2Nlaunched/2hits,thirdremained dueaim. Logs auto2agrees,initial3,reviewPENDING/TIMEOUT(noCONFIRM);retainmanualoperatorobservationwithoutinventingmodelupdate. Initialcmd20.130921,encoder21.577148(+1.446),firstfeed8172ms. Secondfeed9086ms(+1.930);by9311msencoder22.324219(+2.193),N2.10deg gateblocksfeed. N1remaining9427ms. No trims. Root eligibility !flowAnchorValid disabledallcorrectionafterfirstfeed, and prepared-motion permissionalsoused!flowAnchorValid;wronglyconflatedhistoricalfeedwithcurrentbeltmotion. Wheel/voltage changesmayexplaindrift butdonotjustifywaitingwithoutrecovery.
FixbothP/N: correctPracticeAim allowssingleactivelanewithremaininginventory whilecurrentbeltstopped,notloading,notmoving;historicaltravelanchorisretained. Onacceptedboundedtrim stopbelt,engagebothbeds,wait150msbeforepreparedmotion,resetreadydwell;preservecounters/dip/conveyortravelhistory andwheelcommands. Permitpreparedmotionwhen!flowing,finitefeedbackspeeds,bedsready. Existingfreshencoder/stableaim/750mssettling andP2.0/N2.1limits remain;per-targetcorrectioncapsand+-105unchanged. Acceptedtrim grantsatleast6sfurtherpracticewindowwithin24soverallcap,avoiding12sdeadlineabortingactualrecovery. No automaticfeedwithoutverifiedaim inpractice.
CheckPostFeedAim.java recordedrefusalrequestsboundedcorrection9624msafterpriorfeed;oldguardrejects.24syntheticpostfeedcases(P/N,sixangles-85,-45,0,20,45,85,bothdriftsigns)passfreshreacquisition,bedwait,unchangedtarget,bounds. Existingprepared/calibration/232arrival/recoverytests pass. PhysicalthirdNandfourPvolleyvalidationpending. UserSTOPconfirmed;nohostmotor/drivecommand orGitaction.
First-moveaccuracy goal remains,notclaimedsatisfiedbyrecovery. Audit3independentuntrimmedpost-cableNapproachesnear20.13..20.18deg yieldsmedianloadederror+1.446deg,range1.350..1.704,voltage12.144..12.288V;leave-one-approach-outresidualRMSE.224deg. Narrowone-positiondata cannotvalidateallangles,Pollen,voltagecompensationorshotgeometryaftermapchange. first-pulse-loaded-candidate.json savedOFFLINEONLY;productioninversemapunchanged pendingemptyloaded-anglequalification. Priorcable-sweep20percentwheeltests arenotfullspeedloadedinverse-mapcalibration.
Userwantseventualcompetitionwithoutthroughbore. AddedseparateTeleopMech RED Encoderless TEST;normalREDandAdaptivepracticekeepfeedback. EncoderlessTurretAimusesmeasuredPreparedTurretAimmap[-92,+92],rawservozeroreferenceandtimedCWapproach:INIT-12pulse1s,center1.2s;CWonefinalpulse>=750ms,CCWreversebackoff900ms+final750ms. Unsupported/nonfiniteangleblocksreadiness;allpulsecommandsbounded+-105. Estimatedmodelgoalnevermasqueradesasencoderreading:measured/slipNaN,home/modelstatuslabelsexplicit. Turret instancechoosesmodebeforehoming;calibration/practicerejectencoderlessselection. Noencoderreadinhoming,aimupdate,readiness,diagnostics;null-encoderintegrationpass. CalibratedcandidateinheritsmainREDcontrollerbindings;mainTeleopBaseonlyselectsmodewhennewsubclassoverridesdefaultfalse. Bothballlanesusecandidate;thisisnotcompetitiondefaultorphysicallyaccepted. No globalnewloadedbiasapplied.
Existingcontinuousmainshootingupdatesaim/spinwhiledriveandretainsmoving-feedinterlock. Usergoalincludesdriving,intake,shootreadyandfuturemovingfire. Sharedbeltstorage-reversevsfeed-forwardownership andmoving-shotvelocity/headingrate/exittimingcompensationremainmilestones;nofalseclaimofsimultaneousstorageandfeedormoving-shotaccuracy. Currentpose/time/logsallowofflinevelocityderivation. NextphysicaltestfeedbackAdaptivepractice:clearrobotpowerOFF,station1,load3N,fireG2Aatrest,verifyalllaunchesandhits/remaining;then4P. Encoderlessphysicalacceptancelaterwithemptyrobot,fullsweepclear,recordencoderasexternalvalidationbeforedisablingitforcompetition.

Aim-recovery+separateencoderlesscandidatebuild/install/readbackverified b7ab2a67fa9ca76cf0d6e38b883387caa5a11d227cf7255f6711dab9a8b65822. UserSTOPconfirmed;robotready/noerrors. NoGitpushorhostpoweredtest. UseAdaptive Shot Practice RED forthenext3N/4Pfeedbacktests;newencoderlessmenuitemisnotacceptedcompetitionrelease.


### Glancing color gaps and both-lane capture | 26 December 2026
Session1798352322171: N1stored/count1,secondNjammedgate;no falseCOLOR_TIMEOUTinthisrun. LatestN2leftqualifiedfallbacksamples25489ms(hue56.59,sat.4824,level466,43.60mm) and25775ms(hue55.68,sat.4902,level466,48.25mm),286msapart,interruptedbydistance/RGBocclusion. Existingfallback200msconsecutive/resetonunknowndiscardedbothevidence. No gateopenforN2,no secondbed/count. Thisisadifferentcausefrompreviousmissinglogicalpassandstorage-phantomfixes;do notundothose.
AdaptiveIntakeColor nowkeepsqualifiedRedNfallbackevidenceacrossunknown/distancegapsupto400ms. Onlyanewqualifiedsampleemitsclass;unknownneverrepeatsoldclass. Recognizedconflictingcolor,explicitcollectioncancel/reset,clockreversal/staleevidencecleartracker. Existinghue35..60,sat>=.45,value>=.5,level>=300,distance<50andtwoqualifiedsamplesunchanged;no wideningPollen/Blueclassificationorinferringcolorfromdistance. MechcancelpathsresetVisionevidence.
BothP/NandBlueNcapture:twoentrancesclose(L<25,R<23mm)canstart120msroller-onlypausebeforeclassification;no belt/wheelmotion,gateopen,count,logicalpassdeadlineorRBfaultfromthatunknowncontact. Maxonecaptureper1s preventsrepeateddistancebounceextendingpauseforever;release/cancelresets. Strongknownarrivalusesexistingcapturehelperwithoutdoublingpause. Normalemptybackgroundleft44/right35doesnotmeetclosepair;unknownwaitingremainsindefinite. Knowncolorqueue/232arrivaltestsretainfreshbedcountandstorageownership.
RecordedCheckGlancingNectarReplay recognizesN2at25775ms,requestsgatewithoutinventedsecondbedcount;physicalcontinuationnotreconstructed. Colorstale/conflicting/dark/far/backgroundchecks,both-lanecapturetiming,232mixedarrivalrecoverytestsandfullbuildpass. Installed/readbackverifiedAPK 95c7271f1bf56b375d41e6213a135a3eb512a9fa1e4814a6ef04bfb8657e0d63;bothshootersreverse-20%,N500/P400ms,index175unchanged;post-feedP/Naimrecoveryretained. Operatornowtesting3N;nostart/stop/motordrivecommandsfromhost,noGitaction.
Gatefeedbackquestion:currentgatePollenisstandardFTCServointerface;getPositioniscommandedposition,notshaft/loadfeedback(FTCServoAPI). Hardwaremapdoesnotidentifyafeedbackwire/loadsensor. Existingentrance/bedreadingscaninferblockagebutcannotprovephysicalgatepositionorpressure. Operatoracknowledgescurrenthardwaredoesnotsupportdirectgatefeedback.

Operator confirms all3Nstoredandcountedcorrectly oncolor-occlusion/capturebuild95c7271f1bf56b375d41e6213a135a3eb512a9fa1e4814a6ef04bfb8657e0d63. Session Session-1798352739678. LoggedNbedcounts [('15424', '1'), ('20201', '2'), ('23559', '3')],finalP0/N3,intakefaults0. Physical3Nstorage/countpass;shotvalidationpending. No code/deploy/Gitactionduringpull.


### Confirmed N3 count underestimation and fixed comparative test pair | 26 December 2026
Session1798352739678 attempt1 has CONFIRM148667ms: actualN3launched,2hits/1bounce,0remaining,automatic2;modelrevision8unchanged. CountsgradesBOUNCE,HIT,HIT;timing_reliablefalse. Firstfeed4916ms at3214RPM,target3190.50. Accepted dips5305/6089ms (belt476/485ticks sincepreviouscount);twoRPMvalleys,min2700/2443RPM,approxpositiveRPMdeficitareas160/265RPM*s. Driverprovidesaggregate3launches,notpreciseexit timestamps;cannotassignonevalley2ballsasfact. Laterfeednoobviousadditionalvelocitydrop,aimstayedwithinlimit(timeouterror+1.51,0trims),soall3launchedbutunder-countleftphantominventoryandcontinuedfeedto12sTIMEOUT. Preserveactual3/estimated2truth.
Historical N2confirmedactual2/estimated1 hasonevalley,~255RPM*s;olderN1actual1/estimated1traceendsbeforerecovery(only~29RPM*s observed),soitcannotcalibratetotalimpulsearea. Storageprofiles/overspeedguardchangedbetweenruns;do notfituniversalbeltpitchorarea multiplierfromthesefewtraces. shot-valley-comparison.json savedasdiagnosticcomparison,notmodelpromotion.
Userprioritizesmilestones:freeze currentAPK95c7271f1bf56b375d41e6213a135a3eb512a9fa1e4814a6ef04bfb8657e0d63 andsettings;runfull4Pstorage+shot+review,then3Nsamebuild/settings. Eachrunchecksintake/storage,count,feedcadence,aimrecovery,voltagesagandscoringtogether. Recordactual launched/hits/remainingindependentlyfromautocounter;FAILEDgradeforballremaininginrobot. Onlyafterpairedrunschooseonefocusedextra calibration ifambiguityremains. No livecountthresholds,shooterRPM/hood/gapchangesorcode/Gitpushduringanalysis. One validgetoutcome per sensorvalleyisnotreliablecountformergedimpacts;prospectivefusedestimatorneedsbothpositiveandempty/partial-volleynegativeexamples.


Confirmed4Pcomparative test Session1798353118815 attempt1:CONFIRM82812ms,actual4launched,2HIT/2SHORT,0remaining;automaticestimated3(threeacceptedPOLLEN_DIP events52267/53147/53957ms). Under-count1leavesphantomP1/emptyfeedtoTIMEOUT12.054s. Onepre-feedturrettrim(+2.567initialerror),timeoutaimerror+.77deg;noevidenceaimblockedfinallaunch. Start12.423V,firstfeed12.166V,min11.095V. Modelrevision8unchanged,timing_reliablefalse;donotassignreviewballordinaltoindividualdipasgroundtruth. SameAPK/settings95c727...;keepfixedfornext3Ncomparativevolley. Savedshot-count-review.json;no code/push/Gitaction.

ConfirmedpairedN3 Session1798353375978 attempt1:3actual/3hits/0remaining,auto2,CONFIRM43875ms updatesrevision8->9. Start12.38V,firstfeed12.161V,min10.785V;timeoutaimerror+.98deg,0trims. Twoaccepteddips28987/29750ms,lateempty-feedcandidate34407rejectedbyvelocityevidencecorrectly. Preservehitsettings;counterunder-count1unresolved. Usernowrunningrepeat4P,samecode;do notdeployinterruptingrun.


### Occupied-bed arrival confirmation, both lanes | 26 December 2026
Session1798353375978 afterNreview,repeat4Pcollection: P1/P2stored/counted;P3knownentrancecolor1at123987decisionms,exitclearat124048,baselinePbedboth6.357mm. DuringP3passbothsensorsmovedoutto34.116/33.769(at124289),thenreturned13.713/12.701(at124630),10.794/6.358,then6.358/6.358. Nevercleared40/45mmthresholds,sonofreshrisingcrossingarmed. VERIFY_BED124577->BED_UNCONFIRMED124984,countstuck2. UserconfirmsP3fullyinsidebedwithother2. Thisiscovered-bedmotionwithnonewclearcrossing,notphysicalmissingballorwrongthirdindex. SuggestedP200changeconsidered;operatoracceptsretain175forconfirmationtest(thirdindexneverranbecauseconfirmationfailed).
NewOccupiedBedArrivalsharedP/Nhelpercapturesbothclosedsensorbaselines<=20mm,thenrequiresfreshcurrentrecognizedlaneentranceandbothsensorsmoveaway>=12mm(eachpeak>=20),return<=20and<=baseline+8,on>=3freshpollsfor>=150ms. Invalid/static/onesided/weak/stale>150msfeedbackgaps/contradictorylaneorroutecannotqualify. Noauto-incrementfromoccupiedpresencealone. ArmwhileREADYprobe/currentCOLORallowsnextqueuedballbaseline;onlyobservecurrentCOLOR/VERIFY/TRANSPORT,notpreviousstorage-motion. Preservecurrentpassbed/color evidencewhileTRANSPORTawaitsarrival;clearafterconfirmation/storage/cancel. Currentinventorymustalreadycontainthesamelane,capacityandrouteguardsretained. ConfirmationeventsPOLLEN_OCCUPIED_BED_RETURN/NECTAR_OCCUPIED_BED_RETURNthenexistingbedrelease/reverse/indexsequence. BothP/Nstandardclear-crossingrulesremain. Noindices/RPM/hood/turret/feed-gapschanges;P175/N175,P400/N500ms,shootersreverse-20%.
RecordedCheckThirdPollenOccupied replaycountsP3exactlyonceat124825msandrequestsbedreleasewithoutBED_UNCONFIRMED. Replaydoesnotpredictphysicalnewstorageposition. UnitnegativecontrolsandfullAdaptiveRecoveryTestpass,includingbothoccupiedlanes/alliances/startingloads,route/knowncolor/onesidedmovementcontrolsand232continuousarrivalcases;buildpasses. UserSTOPinlog183088ms. Nohostpowered/driveorGitactions. Physicalnextemptyrobotstation1,full4Pcollection;confirmP1..P4andplacementbeforefiring. AutomaticEXITcounterunder-count(P4auto3vsactual4,N3auto2vsactual3)remainsseparatependingfusioncalibration,notclaimedfixedbyintakechange.

Occupied-bed build/install/readback verified 35a480e68483f2e2e344a93729627974331c9bc80e69268a1fcc95218dbc5ca9. Stopped/noerrors;physical4Ptestpending. NoGitaction. Full4PfromemptyafterpowerOFFclearing;donotfireuntilallstored/countcorrect.


### Integrated Adaptive-only audit and next build | 26 December 2026
UseragreeskeepAdaptivepracticeuntilvalidationcomplete;wholesaleTeleopREDpromotiondeferred. FullauditinRobot Hardware/CompetitionReadiness/SYSTEM-AUDIT-2026-12-26.md. Implementedshortdrivepausecheckpoint/resume(stoppedoutputs,<=1s),explicitinterruptionlogging,known-lanestrongband-bedcrossing,genericP/Noccupiedbedreturn,oneboundedfeedreloadwithoutinventedexits,andactualbedexitobserverlog. P200/N175,reverse20percent/P400/N500 unchanged.11desktop suites andfullbuildpass;N2bandreplaycounts8728ms. Archived3temporarybenchclassesoutsidecheckout;no userworkorGitpush. Automaticcounterquantityunder-countremainsobservability/validationtask:matchedN2gaps343..916overlapmissedN3gaps417..524;blind+1contradictedbyactualP3auto3/oneFAILED. Newexit_evidence.csvisindependentactualsensorinstrumentation,notafalseclaimofverifiedfusedcounts. Physicalnext4Pthen3Nwithoutsettingschanges.

Day-end checkpoint: robotinstallSuccess/READY a1746fb4605188591ac59bef745194ee0feea8859a1077788bd194c044c2b9c9,Gitpushed 6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca onrefactor/robot-structure,11desktopsuites/fullbuildpass,physicalvalidationpending. FinalAPKreadbackunavailableafterdisconnect(earlierintegratedbuildverified). UserauthorizedGitpush26Dec;work/untouched.
