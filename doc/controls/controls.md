# BIOBUZZ V4 controls | TeleopMech RED and BLUE

The controller cards cover the teleop and calibration packages. Find the standalone Hold Position OpMode in test.

For a manual start measurement use [Odometry Push](#odometry-push) and the [Gamepad 1 card](Controller-1-OdometryPush.png).

## Adaptive Shot Practice RED

[Both F310 cards](Controllers-AdaptiveShotPractice.png) · [Driver](Controller-1-AdaptiveShotPractice.png) · [Operator](Controller-2-AdaptiveShotPractice.png)

Choose **calibration → Adaptive Shot Practice RED** with the intake deployed and the turret mechanically centered. During INIT use G1 D-pad left/right to match the physical pose. Station 1 is robot center (48, 24), facing +Y at 90°. Zero is Red start (56, 12, 90°). Wait for Pinpoint READY and verify the displayed pose. G2 X cycles the learning mode. Keep ADAPTIVE to resume learning, use BASELINE for a comparison without learning, or PREVIOUS for the preceding checkpoint. Missing or invalid rollback data gives a baseline run. Release controls before START. Wait for the session ID.

**Battery changes** — Stop driving, wait for **Pose saved**, then STOP. If the robot stayed in place and the displayed saved coordinates are accurate, tap G1 Y during the next INIT to select RESUME. Tap Y again to return to station selection. Pose restore never drives the robot. Inspect the beds after every restart and re-enter any preloaded balls. Inventory starts at zero.

| When | Control | Action |
|---|---|---|
| INIT only | G1 tap LB | Automatic Pollen storage starts at **200 ticks**. Leave LB alone for 200. Tap once for 250 or again for 200. Verify before START. The selection lasts one session. Nectar, manual indexing and shots stay unchanged. |
| Play | G1 left stick, right stick X, hold LT past halfway | Field drive, turn, 35% precision |
| Play | G1 hold RB | Rear pickup with automatic split and storage. Start clear for half a second and feed one at a time. Hold through VERIFY_BED. With N0, check each P1 through P4 increment even on off-center pickups. Wait for storage to finish and verify placement before the next ball. At P4 the roller stops, the beds release and re-engage and the forward index is skipped. Release RB at FULL or lock. If a count is missing after two seconds, release and STOP. If RB and shooting lock, release RB, verify physical beds and counts, and tap **G1 A** at rest. Release it before tapping **G2 A** to shoot. |
| Idle at rest, outside review | G1 tap D-pad up / right, down / left | Add / subtract Pollen, add / subtract Nectar. Check actual beds. Four total, three Nectar maximum. |
| Idle at rest | G1 tap X / Y | Index Pollen / Nectar. G1 A acknowledges corrected counts only when prompted. |
| Idle at rest or review | G2 hold LB for Pollen or RB for Nectar, then tap D-pad up / down | Add / remove a ball in live inventory before firing. In review, change the expected number of results for that lane. Remove excess entries with LT first. |
| Ready | G2 tap A | Shoot at the Red audience hive. Compatible mixed loads try both lanes together and fall back to sequential feed when needed. COMBINED at 12.60 to 12.90 V tunes both wheels. Pollen alone starts aiming during load. Each selected wheel must reach speed. Stable wheel readings can shorten the dwell to 150 ms. Wait for feed and grade what launched. For Pollen alone, watch the commanded and measured angle. Watch the trim count. The turret can make a 1 degree follow-up and back off once if it overshoots. A timeout shows the last shot status and aim error in review. Keep the chassis still. Watch Estimated launches. The Pollen estimate uses wheel speed drops and forward belt travel. Grade what you observe, including missed counts. |
| Firing | G2 tap Y | End feed for review if all launches are over and the detector missed one. |
| Review | G2 tap LB / RB | Select Pollen / Nectar. Enter each lane in launch order. Selection advances when a lane is full. |
| Review | G2 tap X / Y | Hit / bounced out |
| Review | G2 tap D-pad up / down / left / right | Long / short / missed left / missed right as seen facing the hive |
| Review | G2 click left / right stick | Stayed in bed / launched with unknown result |
| Review | G2 squeeze LT / RT past halfway and release | Undo last entry across lanes / confirm all results and save |
| Any time | Either hold B | Brake and cancel. Moving the drive stick during shooting ends the volley. |

Release the bumper before grading. Extra labels expand the selected lane to the physical limit of four total and three Nectar. Check the selected lane after an automatic switch. Four Pollen hits can be entered as four separate X taps even if only two were sensed. Check the screen and squeeze RT once. G1 may drive and collect during review. An intake timeout stops feeding. Release RB, check for a stuck ball, verify the displayed counts and acknowledge with G1 A at rest after review. Wait for **saved #** to catch up before shooting again or pressing STOP. [Data collection and analysis](<../../Robot Hardware/ShotRoute/AdaptivePractice.md>).

## Shot Practice RED

[Driver card](Controller-1-ShotPractice.png) · [Operator card](Controller-2-ShotPractice.png)

This separate practice OpMode uses the normal Red intake, color vote, splitter gate, bed confirmation, reversal, 250-tick storage index and continuous conveyor. It does not consume match inventory or enable automatic seek. Start empty with the arm deployed. During INIT select the physical station with G1 D-pad Left/Right. Zero uses Red.START. Verify center, heading, Pinpoint READY and CSV session ID. Release buttons before START. Driving and Pedro hold are live in Play.

| Controller | Action |
|---|---|
| G1 sticks | Drive and turn. LT past halfway limits drive to 35%. Stick input ends an active shot. |
| G1 hold RB | Intake while driving. Release to stop collecting. Accepted storage finishes. Check the inventory before every shot. |
| G1 D-pad while idle | Correct actual inventory. Up adds Pollen, Right subtracts it. Down adds Nectar, Left subtracts it. Capacity is four total, at most three Nectar. |
| G1 X / Y tap | Idle and stationary only. Manually index Pollen / Nectar. |
| G2 tap A | When stationary, RB released and storage complete, request a Red audience shot. Check the raised hive first. An invalid request does not queue a shot. |
| G2 tap Y | End the current attempt and go to review. |
| Either B | Hold to brake and cancel. Release to review an interrupted shot. |
| G2 LB / RB | Select pending Pollen / Nectar results. |
| G2 D-pad | Tap Up/Down to correct launches. Right/Left changes goals. Reduce goals before reducing launches below them. |
| G2 tap X | Confirm the displayed lane. For mixed loads confirm each lane separately. Zero goals is a valid score. Recording a result never changes inventory. |

After a shot the driver can intake and drive during review. The next shot waits for saved counts. Brake or Y before clearing a jam. Power down before physical intervention.

Only practice considers dual feed. The calibrated Red audience region requires commands within 3 degrees, both flywheels ready, the encoder within 2 degrees of Pollen and 2.1 degrees of Nectar, plus the normal pose and steady checks. Station 9 is the first candidate. If the initial shared aim cannot settle, the planner falls back to sequential. This is an experimental setting. Review both lane counts after each mixed load.

Logs live at FIRST/ShotPractice/Red-<session>/ on the Hub. The samples file records one row per control loop during each request, including load and RPM recovery. The results file appends PENDING at stop and CONFIRMED on X. Use the latest row for each attempt and lane. Do not count PENDING as zero. Feed mask 1 means Pollen, 2 Nectar, 3 both. Missing feed data appears as NaN. The recorded pose is measured during the attempt and the summary uses the request pose. Voltage and RPM dips are sampled minima. Dips cannot verify goals. Use Get-ShotPractice.ps1 to copy the latest session, keep the original CSVs and produce a single latest result per lane and attempt. Compare recovered data with operator observations.

## Red audience hive testing

TeleopMech RED preserves the normal match start unless you choose a station. During INIT only, tap Gamepad 1 D-pad Right or Left to select a physical station 1–14 or return to Match at 0. Verify the center coordinates, heading +Y and Pinpoint READY before START. This sets odometry and never drives to the point. Release buttons before START. Blue has no station selector. Normal match driving and hold are enabled during Play.

Verify actual inventory and the raised Red audience hive. With the robot still and the area clear, tap Gamepad 2 A for a hive shot. Gamepad 1 A can drive to a different location. Hold Gamepad 2 B to cancel. Check Hive aim for Tuned or Base. The display lists range, RPM, hood and turret for each available lane. Test one lane at a time. Tuned mixed loads use sequential aim. These controls do not bypass inventory or motion checks. Logs in FIRST/RoboRoarLogs contain HIVE events with pose, targets, readings and battery voltage.

## FTC Dashboard cameras

Open the Camera panel on [FTC Dashboard](http://192.168.43.1:8080/dash) while the robot is in INIT or Play. The Field panel can stay open alongside it. Under **VisionController**, leave **DASHBOARD_STREAM** on and use **DASHBOARD_CAM** to switch the live view. Apply the change in Dashboard. Only one feed is shown at a time.

| Setting | Camera |
| --- | --- |
| 1 (default) | Turret Limelight looking at the Hive |
| 0 | Rear Logitech C270 looking at the intake |

Both TeleOp alliances, all Auto_Base routes, Robot Setup, Shot Route, Odometry Push and Hold Position support the selector. Stop releases both cameras. Allow the webcam a few seconds to start. If the Dashboard service itself is disabled, run Enable/Disable Dashboard to turn it on. Turning off DASHBOARD_STREAM stops the live preview without disabling target detection. On Robot Setup's LIMELIGHT page, X toggles the preview and Y swaps cameras. Shot Route continues to record Limelight frames even while the C270 is selected. The Dashboard selector does not change the Driver Station INIT snapshot source.

For the separate **Shot Route** calibration OpMode, use the [route instructions](#shot-route) and [Gamepad 1 route card](Controller-1-ShotRoute.png). Match bindings below are unchanged.

![Driver](Controller-1-Driver.png)

![Operator](Controller-2-Operator.png)

Use two Logitech F310 controllers with the 2590c9c layout. **G1 B drives to the Garden. Hold G2 B to stop drive and cancel mechanisms.** Release G2 B with both sticks centered. Driver Station Stop ends the OpMode.

Start with the arm deployed, turret at its stored zero, cameras connected and the launcher end facing field +Y. Wait for Pinpoint READY. Standalone starts use (56, 12) for Red and (88, 12) for Blue. A same-alliance autonomous handoff within 120 seconds supplies pose and counts instead.

| Driver | Action |
| --- | --- |
| Left stick / right stick horizontal | Field drive / turn. Blue reverses both translation axes. Turning stays the same. |
| Hold LT past halfway | Limit manual power to 35%. |
| Hold RB | Start field intake and seek a wanted ball. Releasing stops seeking. Collection stays on until canceled or superseded. |
| Tap A / B / Y | Drive to a Hive shooting point and request a shot / drive to Garden and collect / drive to Park. Stick movement overrides automatic travel. |
| Tap D-pad up / down / left | Add partner Pollen / Nectar / reset cell totals. |

| Operator | Action |
| --- | --- |
| Hold X | Collect from the field. Release stops the roller and finishes storage. |
| Tap Y / A | Drive to Flower and collect / request Hive shot. |
| Press LT / RT past halfway | Shoot Pollen / Nectar at a Flower. |
| Tap LB / RB | Index Pollen / Nectar once. |
| Click left stick | Drop both beds briefly. |
| Tap D-pad up / right | Increase / decrease Pollen count. |
| Tap D-pad down / left | Increase / decrease Nectar count. |
| Tap Back / Start | Clear inventory / return turret to stored zero. |
| Right stick horizontal | Trim turret. Right is positive clockwise, left negative counterclockwise. |
| Hold B | Cancel the path and mechanisms, brake drive. |

## Ball seeking

Hold G1 RB with sticks centered to track Pollen or alliance Nectar with the rear camera. Two matching frames start movement. TeleOp holds heading, strafes to align the roller, then slows near pickup. Release RB or move the sticks to take over. The intake stays on. Entrance detection stops seeking during storage. G2 B brakes and cancels.

## Collection

Hold GP2 X in TeleOp or GP1 Y in Robot Setup INDEX and CellShot. Start with an empty entrance. Left detects below 50 mm and clears at 55 mm. Right reads about 28 mm empty, detects below 20 mm and arms and clears at 25 mm. Tune RIGHT_TRIGGER_MM and RIGHT_CLEAR_MM in INDEX or CellShot. Check raw distances on COLOR. The roller starts at 100% with both beds engaged. Either armed sensor can stop the roller and start the conveyor at 100% and wheels at -20% for voting.

Use 100 ms color voting (VOTE_MS). Each loop contributes one combined color reading. Unknowns abstain. Require at least two matching readings and a strict majority. Repeat inconclusive windows with the roller stopped. Pollen stays at GATE. Alliance Nectar opens REST for 1 second in automatic mode. Reject opponent Nectar, excess Nectar or CellShot lane mismatches with roller -60% for 700 ms while held. During rejection both shooters and the conveyor stop.

The voted ball is pending until a bed sensor clears above 45 mm (BED_CLEAR_MM) and then crosses below 40 mm during transport. Ignore repeat entrance detections until that confirmation. Count the actual bed lane once. Simultaneous edges use the vote. A Nectar edge at three Nectar triggers rejection without incrementing. Stop the roller immediately on confirmation of ball four. This replaces the old 200 ms timer. Check pending inventory in Storage or Intake telemetry. There is no transport timeout. B cancels.

After bed confirmation, wait 50 ms, release both beds and reverse the conveyor for 400 ms with wheels still reversing. Engage both beds, stop the wheels and advance the belt 250 ticks unless the confirmed ball fills the robot (4 total) or is the third Nectar. With three Nectar alone there is room for one Pollen. During storage, the next arrival stops the roller and starts its vote. Routing waits for the prior storage and gate cycle to finish. Release stops the roller and lets pending storage finish. A shot waits for storage.

## Shot loading

Before forward spin-up, each new shot or continuous volley runs one load cycle. This applies to TeleOp, autonomous, FlowerShot and CellShot. Accepted intake storage finishes first. Both beds disengage, the conveyor runs at -100% and both shooters run at -20% for 400 ms. Both beds engage before spin-up. The load uses the shared BELT_POWER, SHOOTER_REVERSE and REVERSE_MS settings. There is no bed detection delay, inventory change or index during this load. B cancels. FlowerShot still uses manual Y feed.

## Autonomous

Auto_Base uses the same MechController with the 16 annotated routes from 2590c9c. Each alliance has garden sweep, S1, S2, S3, garden park, far Flower and two preload routes. Verify preload counts before START (default four Pollen). The routes can drive and fire. Check Pinpoint, pose, starting direction, field clearance and inventory before testing. STEP_MODE uses G1 A to release one step. Hold Position remains a separate stationary drive test.

## Active hold

Centered sticks and autonomous path endpoints use Pedro position hold. Existing V2 feedback assists manual driving. Drive inputs over the cancel threshold override a path. Check both alliances, precision, G2 B cancel and Driver Station Stop with clear paths. Confirm seek release, wait-for-color, rearming and rejection on each side. Test all automatic movements and shooter interlocks on the robot before match use.

## Off-robot regression check

Run [CheckDrive.java](CheckDrive.java) from the checkout after the Android build with JAVA_HOME set to the Android Studio JDK. It feeds synthetic poses and velocities through Pedro 3.0.2 and checks control direction and power limits. Physical grip and closed-loop stability still need floor tests.

```powershell
$coreJar = (Get-ChildItem "$env:USERPROFILE/.gradle/caches/modules-2/files-2.1/com.pedropathing/core/3.0.2" -Recurse -Filter '*.jar').FullName
$testDir = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ('biobuzz-hold-' + [guid]::NewGuid().ToString('N')))
$base = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/'
& "$env:JAVA_HOME/bin/javac.exe" -cp $coreJar -d $testDir.FullName "${base}robot/DriveController.java" "${base}robot/ActiveHold.java" "${base}pedro/HoldTuning.java" ../doc/controls/CheckDrive.java
if ($LASTEXITCODE -eq 0) { & "$env:JAVA_HOME/bin/java.exe" -cp "$coreJar;$($testDir.FullName)" CheckDrive }
```

### Intake regression check

Run CheckIntake.java with assertions enabled alongside robot/IntakeController.java. The test covers entrance arming, timing, capacity, routing and release. Verify motor direction, bed travel and encoder movement on the robot.
## Robot Setup

![Gamepad 1 calibration controls](Controller-1-Setup.png)

Select **calibration → Robot Setup**. Use the full V1 hardware configuration, including Webcam 1, limeLight, IMU, Pinpoint and the turret limit switch. Initialization resets the shared E3 turret encoder. Use the robot on blocks with a clear test area. Some pages command servos on entry and the firing tests can launch balls. Use Driver Station Stop to end the OpMode. The face buttons have different actions on each page.

| Pages | Functions |
| --- | --- |
| 1–3 | Devices, motor direction, servo limits |
| 4–12 | Deploy, scoop, beds, index, feed, Pollen hood, Nectar hood, shooter, dip |
| 13–16 | Color, ball detection, Limelight, Pinpoint |
| 17–25 | Digital input, encoder, PWM, switch polarity, turret sign, encoder sign, turret zero, home, turret |
| 26–29 | Range, fire, Flower Shot, Cell Shot |
| 30 | DUMP displays calibration results. Back jumps here and writes to the log. |

Idle hood positions are Pollen 0.4908 and Nectar 0.5239. These raw servo values replace the 56-degree parking command. Shooting calibration and manual hood pages remain unchanged.

On **SCOOP (5)**, check the new scoop (0.355) and rest (0.455) endpoints. The existing shake endpoint is 0.360.

Deploy before INDEX or CELLSHOT. Choose the alliance before loading. Hold Y to collect. In INDEX, A runs only the first two manual tick rows. In CELLSHOT, X selects Pollen (GATE) or Nectar (REST) and resets counts. A queues a shot during storage. B stops and resets counts.

INDEX parks both hoods before the first Y press and during idle. Hood commands shows servo commands only, without physical position feedback.

INDEX rows 4-6 tune BED_DELAY_MS (50 ms), REVERSE_MS (400 ms) and INDEX_TICKS (250 ticks). Select with D-pad up/down. LB/RB change times by 50 ms or travel by 10 ticks. LT/RT change times by 5 ms or travel by 1 tick. Finish storage before editing. Hold Y to test. A runs manual rows 1-2 only.

Both pages share all 16 collection settings. Review DUMP before changing defaults. Test one Pollen, one alliance Nectar and one opponent Nectar separately, then verify a mixed load and a queued shot.

## Updating the diagrams

Edit the [driver](Controller-1-Driver.svg), [operator](Controller-2-Operator.svg) or [setup](Controller-1-Setup.svg) SVG and regenerate its PNG from the `roboroar` folder above the repository. Check each export against the active bindings.

```powershell
uv run --no-project --with resvg-py python -c "from pathlib import Path; import resvg_py; p=Path('doc/controls/Controller-1-Driver.svg'); p.with_suffix('.png').write_bytes(resvg_py.svg_to_bytes(svg_path=str(p)))"
uv run --no-project --with resvg-py python -c "from pathlib import Path; import resvg_py; p=Path('doc/controls/Controller-1-Setup.svg'); p.with_suffix('.png').write_bytes(resvg_py.svg_to_bytes(svg_path=str(p)))"
```

## Pedro tuning

In the Pedro Driving and Localization tests, use Gamepad 1 left stick for translation and right stick X for turn. These tests command the drivetrain directly. In TeleopMech, manual motion uses ActiveHold and centering the sticks with no path active engages Pedro position hold.

## Fresh CellShot calibration (Step 29)

In Robot Setup, select alliance, ball and target position. Editing manual hood or turret now moves the selected servos while idle. B cancels preview. Enter center X and Y in Pedro inches and heading in degrees for each location along the crescent. Check the displayed target side. Use AUTO for baseline measurements. For MANUAL, check all three commands after changing pose because the previous manual settings stay on that lane.

Use A to start the shot. After the feed, verify the actual ball count, adjust missed balls and tap START once before the next trial. Record misses too. B clears the pending trial. Avoid changing dashboard settings during a feed. Keep single and magazine trials labeled separately. Each Robot Setup run saves a new FIRST/CellShot/CellShot-<timestamp>.csv on the Control Hub. BACK opens DUMP and logs the rows if file saving fails.

Sample left, middle and right at multiple distances with both ball types. Repeat trials and include some positions between the main test points to validate a future fit. The solver checks barrel range and confidence even in manual mode. Do not treat presets as measured robot coordinates.

## Odometry Push

![Odometry Push controls](Controller-1-OdometryPush.png)

Select **Odometry Push** under calibration. The four drive motors receive zero power and float by default. There is no position hold or mechanism command. Sticks and bumpers do nothing. Both alliances use the same Pedro coordinates.

1. With the intake retracted, set the **chassis center** (midpoint between the four wheel centers) over the (48, 24) tile crossing. Face the shooters along +Y. Keep still during INIT and wait for Pinpoint READY and the center reading.
2. Press Play. Tap A at that crossing to reset to the known pose. Wait for (48, 24, 90°) to appear. For another surveyed reference, set START_X, START_Y and START_H in Dashboard before resetting.
3. Push by hand toward the Y = 0 wall and sideways until the selected left landmark is at X = 48. Use the same physical landmark on each repeat. Keep the chassis square with the wall and the pods on the floor. Leave A and B alone at the wall. Tapping B snaps the reported heading to the nearest 45° without physically turning the robot.
4. Once still, tap X. Check the saved center and heading, then press Stop. The displacement from (48, 0) is (center X minus 48, center Y). Repeat from the known crossing to check consistency. An incorrect starting alignment carries through to each reading.

Each X tap appends to **FIRST/OdometryPush.csv** and prints to Logcat under OdometryPush. The Dashboard field view and shot previews use Red by default. Set ALLIANCE to 1 before INIT for Blue. Robot Setup step 29 MEASURED reads the latest live pose, even if the robot moves after X. The calibration pose does not supply match inventory or change Shot Route. Shot Route still assumes a deployed intake.

## Shot Route Main

![Shot Route Main controls](Controller-1-ShotRouteMain.png)

Red audience side only. Drive and hold stay off. Position the empty chassis center at the station facing +Y with the chute off. In INIT tap D-pad Left or Right to select the previous or next station. Release between taps. The list stops at 1 and 14. The default is 5. For the nine-position calibration, finish at stations 5, 7, 9, 11 and 14. Skip the other positions using separate taps. Check the displayed station, center and Pinpoint READY before START. Changing the selection resets the odometry reference. It does not measure physical placement.

START locks the choice for this session. Tap RB while still to enable trials. LT selects Pollen and RT selects Nectar. In READY, D-pad Left and Right adjust RPM by 5. Use the fixed shooting and scoring controls below. LS clicks save hits to the selected station in both combined and lane logs. Record results before STOP. Reposition with power disconnected and repeat INIT for the next station.

| Station | Center in inches, in order |
| --- | --- |
| 1–4 | (48,24), (60,24), (72,24), (84,24) |
| 5–9 | (84,19), (72,19), (60,19), (48,19), (42,19) |
| 10–14 | (42,29), (54,29), (66,29), (78,29), (84,29) |

Main station 2 uses the approved Pollen 3010 / 70° / −9.49° and Nectar 3160 / 72° / −1.75°. Station 3 uses Pollen 3090 / 65° / −49.99° and Nectar 3030 / 67.5° / −39.24°. Station 4 uses Pollen 3145 / 66° / −45.61° and Nectar 3120.82 / 73° / −36.54°. Stations 5, 7 and 9 also use saved settings. Other stops use the Red shooting map. Main station 1 Pollen uses the logged 3035 RPM, 70°, +14.58° shot. Record hits before changing lanes. Verify aim before firing.

## Shot Route

**Fixed Red trial at (48, 24, 90°).** From STOPPED tap RB once with the chute off. Both fixed Red and Red Drive stop 1 start Pollen at **3245 RPM, 72° hood and +28.4° clockwise**. This driver setting still needs a Pollen check. The previous Pollen result was 3035 RPM, 70° and +14.58°. Verify the selected lane and aim before firing. In READY, tap Left for 3240 or Right for 3250 from the preset. Click RS for the model. Press RT and release for the approved Nectar preset at this station. Check **3200 RPM, 71° hood and +20.14° clockwise**. The saved target is 3200.30 RPM from [session 1797993105884, attempt 3](../../Robot%20Hardware/ShotRoute/NECTAR-Red-48-24-Approved-1797993105884-3.csv). Other stops, Blue and match settings are unchanged.

**Shot Route Drive · Red audience · 14 stops**

[Gamepad 1 diagram](Controller-1-ShotRouteDrive.png) · [Nominal Red Pollen settings and coordinates](../../Robot%20Hardware/ShotRoute/Red-Drive-Stations.csv)

1. Start empty, chute removed, chassis center at (48, 24) facing +Y. INIT assumes that exact pose. Check Pinpoint and the raised cell. START with controls released. Wait for READY at stop 1.
2. Check the path and verify the robot is empty by sight. From READY, tap RB once to drive 12 inches right to (60, 24). B brakes. On lateral starts with at least 5 inches left in X and at most 1.25 inches of Y error, Shot Route Drive targets up to 75% wheel power on departure. Pedro uses a path speed limit of 0.61 until the first update showing 0.25 inches of motion or 300 ms elapsed. The normal limit is 0.30. These fractions set speed. A separate 75% wheel power cap applies throughout this mode, including turn corrections. Keep the path clear for a stronger start. This higher setting never repeats within a leg. If the wheels strain or spin without travel, brake, STOP and check the drivetrain before retrying. A shot returns to READY without moving. A fresh RB goes forward one stop and LB goes back one. During a travel pause, release all controls and check the pose before using RB to retry or LB to return. Stop the OpMode if placement or heading is wrong. If **No drive progress** appears, press STOP and inspect the wheels, path and Pinpoint before attempting another move. The drive stops after 850 ms without 0.25 inches of progress toward the next stop, outside the 1.25 inch arrival radius. Drive voltage shows the voltage just before travel and the lowest sample during that leg. If the robot stays still, record both values, STOP and inspect the drive log before retrying.
3. Wait for Drive OFF, READY and turret alignment. The first trial at stop 2 uses 3035 RPM, 70° hood and about −9.5° turret. Verify counterclockwise from above. D-pad left/right changes RPM by 5 per tap. Right stick horizontal adjusts turret and left stick vertical adjusts hood in 0.5° steps. Hold to repeat. Click right stick to reset to the model. Travel clears adjustments.
4. From READY press and release LT for Pollen or RT for Nectar. Wait for alignment and check the Aim line. Tap Down for one of the selected type. Up declares four Pollen and is blocked for Nectar. Confirm the lane and count on screen. Wait for LOAD. Use only the external chute, remove it and clear the area. Hold A alone for 1 second. Four Pollen get an 8 second cycle. If already loaded, wait for Manual READY with the chute off and the area clear. Hold A alone for one second to repeat one timed Nectar feed (RT) or the last Pollen load (LT, initially four), even with zero inventory. Release A after each attempt. At rest, hold X alone for intake or hold Y alone with chute off and wheels stopped to release the selected bed and reverse its shooter and the belt at −25% while held. Release Y and wait for Manual READY before holding A.
5. Manual shots return to READY at the same stop. Grading is optional. Click the left stick once per hit, or report the attempt number and hits separately. Wait for frame capture and verify empty before travel. After cancelling chute mode with B, remove the chute, clear the area and tap RB to unlock in place.

| Stops in travel order | Y (in) | X (in) |
| --- | --- | --- |
| 1–4 | 24 | 48, 60, 72, 84 |
| 5–9 | 19 | 84, 72, 60, 48, 42 |
| 10–14 | 29 | 42, 54, 66, 78, 84 |

**Recording by ball type.** Each arrival starts on Pollen. In READY, press RT past halfway and release to select Nectar. Use the Nectar chute only when the display shows LOAD, 1 NECTAR. The two lanes keep separate aim trims until leaving the stop. Each completed attempt appears in the combined Route-{session}.csv and in either POLLEN-{session}.csv or NECTAR-{session}.csv. Optional hits update the same row in both copies. Each lane retains its own RPM, turret and hood at that stop. Frames are grouped by lane under Route-{session}/POLLEN/shot-{attempt} or Route-{session}/NECTAR/shot-{attempt}. Use Get-ShotRoute.ps1 -Csv with either lane file for separate shot review. The combined file already includes both lanes, so use just one set for totals.

Only stop 1 has an approved Red Pollen setting. Target yaw uses the measured pose at arrival. Logs use RED_DRIVE and station numbers 1–14. The following fixed mode is a separate option for stationary testing.

**Red station 2 at (60, 24, 90°).** Record any hits, press STOP, remove the chute and verify the robot is empty. With power disconnected, move the chassis center 12 inches toward +X (right when facing +Y). This is half a tile right of (48, 24) on the same Y = 24 seam. Keep the shooters facing +Y. Restore power and choose **Shot Route 2 (60,24)** in calibration. INIT sets this position in Pedro. Confirm the displayed center, Drive OFF and Pinpoint READY. This entry always uses Red audience and never drives. RB enables shots in place. The first Pollen estimate is 3035 RPM, 70° hood and approximately −9.5° counterclockwise. The RT Nectar estimate is 3160 RPM, 73° hood and −1.74° counterclockwise. Both await field validation. Check direction with the robot empty. Once aligned, try Down for one Pollen, wait for LOAD, load by chute, remove it and clear the area, then hold A alone for 1 s. Check the single before trying four. CSV station 2 identifies this pose. To return to station 1, STOP and reposition before selecting the original fixed Shot Route.

**Nectar feed timing at calibration stops.** In timed manual Nectar trials, the belt runs at up to 95% power and pauses automatically if the wheel falls below 96% of its target or the turret loses alignment. Keep clear during pauses. The belt can restart automatically once the turret is aligned and the wheel stays at or above 98.5% for 150 ms. B cancels. Wait for the feed to end and all motors to stop. Use STOP before approaching. There is a 1.7 second powered belt budget, a 2.5 second recovery timeout and a 7.5 second limit on the feed phase. The existing 12.5 second overall cutoff still applies. One A hold produces one Nectar trial record. The belt can move multiple balls during a timed run. Record the actual loaded and scored counts separately. A speed dip alone cannot give an exact ball count.

**Already loaded with one Nectar.** In Shot Route or Shot Route 2, tap RB from STOPPED to enter READY. In Shot Route Drive, wait at the stop for READY and Drive OFF. Press RT past halfway and release it. Check that NECTAR is selected and wait for Manual READY. With the chute off, the other lane empty and the area clear, hold A alone for one second and release. This starts a single Nectar trial even if N is zero. No D-pad selection is needed for an already loaded ball. Use Down and wait for LOAD before inserting the external chute for a new ball. A short tap cannot fire a counted single in these modes. If nothing exits, use BACK and check the load before adding anything.

**Already loaded with four Pollen.** At either fixed station, tap RB from STOPPED and select Pollen (LT) if needed. With the chute off, confirm four Pollen and no Nectar, clear the area and wait for **Manual READY**. Hold A alone for 1 s. A short tap cancels. Confirm that the display shows four. Use Up to switch from a single back to four. The hold overrides inventory. For one Pollen tap Down first, then wait for LOAD and hold A. Use the chute procedure below for loading. Scoring is optional. Confirm the displayed load before each repeat.

**External chute at fixed stations and Shot Route Drive stops.** Both alliances can load with power on through a guarded external chute that keeps hands outside the mechanism. Keep the chute off during INIT, turret checks, aim adjustment and firing. At fixed stations use INIT, START and tap RB once still. Shot Route Drive enters READY automatically at station 1 and RB from READY moves the robot. In READY set the aim and RPM before selecting a load. A removable chute has no presence sensor. The operator must remove it and clear the flight path before firing. Power off, disconnect the battery and wait for motion to stop before reaching into the robot or clearing jams.

| Gamepad 1 | Manual preload action |
| --- | --- |
| Tap D-pad down / up in READY | Down declares one on the selected lane (LT Pollen or RT Nectar). Up declares four Pollen only. Both bypass inventory. Wait for LOAD and check count. Motors stop, the beds stay engaged and aiming is locked. |
| Release controls | Load the selected count through the chute. Remove the chute. Verify the raised cell and clear the area. Wait for LOAD again if a wheel moved. |
| Hold A alone for 1 second | Confirm the chute is removed and start the selected shot or volley. In manual Shot Route both beds stay engaged and spin-up starts directly. A works without Y. The intake roller stays off. Releasing early cancels the hold. |
| Hold Y alone at a fixed or Drive stop | With chute removed and both wheels stopped, hold Y in STOPPED or READY. Only the selected bed releases. Its shooter and conveyor run continuously at −25% while held. The intake and opposite shooter stay off. Release Y to stop and re-engage. Another input, B, or losing eligibility ends preload. Release all controls before trying again. Y is disabled in CHUTE, TRAVEL and FIRING. |
| A at Manual READY | With chute removed and path clear, hold A alone for 1 second. Each shot returns to READY on the same lane with its last RPM, turret, hood and feed selection. Pollen starts at four, Down selects one and Up selects four. Nectar repeats one timed feed. Wait for the displayed load and alignment each time. After a B brake at the station, release all controls and tap RB once to restore your lane and settings. Travel resets the setup. |
| B | Brake. A is locked in STOPPED. With chute off, release all buttons, tap RB once at the same stop and release. Verify the restored load, lane and aim before holding A at Manual READY. STOPPED servo checks do not change the saved shot. In Drive, RB during interrupted travel retries the leg. If CHUTE CANCELLED appears, remove the chute and clear the area before releasing controls and tapping RB to return to READY. Select a load again to retry. |
| Optional hits at READY | Click the left stick once per observed hit after feed. Each click saves immediately. Four Pollen cycles through 1, 2, 3, 4, 0. Nectar cycles through 1, 2, 3, 0. The denominator is the scoring limit. The Nectar feed still uses its single manual command. Single Pollen cycles 1, 0. BACK removes the latest count and marks an incomplete feed. Each lane has a session total. The next attempt closes editing for the previous row. No score leaves the hit field blank. |

**If the indexer waits for the turret**, keep the chute off and wait for aligned in READY before tapping Up. Check the Turret line for signed encoder error, limit and alignment. Manual Nectar uses ±2.10° in READY, CHUTE and FIRING. Pollen and unloaded checks use ±2.00° by default. Wait for Manual READY with buttons released, then hold A alone until FIRING appears. A steady error above the displayed limit through 3.5° for 300 ms allows a correction of up to 2.5° in READY or before the first four-ball feed. After settling and another stable reading, one further correction of 1° is possible if the error stays on the same side and has not grown by more than 0.25°. The combined offset is limited to 3.5°. If the second adjustment crosses the target and settles outside tolerance, the controller can unwind up to 2.5° once toward the original servo position. The command stays unchanged. A new 750 ms settling interval and the displayed encoder limit and normal RPM checks still apply. No correction in CHUTE or once feeding starts. A continuous 4 s turret hold at speed before the first four-ball feed stops the attempt. NO FEED means the previous balls may still be loaded. Do not add balls. With the chute removed, verify the remaining count. In aligned READY tap Up for four or Down for one, then wait for LOAD. A new hold in Manual READY repeats the displayed load.

**Turret during a fixed four-ball run.** The first feed still needs the normal ±2° alignment. The Driver Station shows the encoder reading at first feed and the drift from it. If the error goes just outside ±2°, the indexer may continue only within 0.22° (five E3 ticks) of that first reading and at most 2.20° off command. The reference stays fixed for this volley. A six-tick recoil within 2.20° of command pauses the belt while retaining the original reference. Larger excursions outside normal alignment, chassis motion, a command change or stopping clear it. The ±105° travel and wheel speed checks still apply. A loss of alignment stops the belt immediately. If it lasts 1 second the trial ends. Use BACK if incomplete and check how many balls remain before reloading.

Fixed trials require 370 ms at 98.5% of the requested speed or higher, plus full target speed on the first feed command. One A hold starts the whole four-ball run. The four-ball trial keeps the wheel on. The conveyor advances one fixed 250-tick step at a time. Whenever a step finishes with sufficient speed and alignment, the next step starts in the same control loop without a programmed stop. For a fixed four-ball trial on either alliance, the controller requests twice the normal position gain up to 20 so the belt slows later. It logs the readback, travel and time per step. The original gain is restored after the trial. If restoration fails, press STOP before another trial. Below 95% of target RPM the belt pauses. During fixed volleys the 80 ms aim check runs even while the wheel recovers. The next step may start at 95% RPM or higher once the robot is steady and the turret is aligned. The flywheel command stays at the selected RPM throughout the burst. A belt pause retains the chassis steady time unless motion was detected. The actual spacing depends on recovery and belt travel. Check the actual exits. Wheel dips are estimates. The four-ball shot ends at four detected exits or 8 s from acceptance of the A hold, whichever comes first. Spin-up, feeding and recovery all count toward the same 8 s. The Driver Station shows seconds left and powered belt time. At cutoff the trial returns to READY. Use BACK if fewer than four launched. Without forward feed, the trial times out and displays NO FEED. Check the remaining count before a new attempt. Less than 50 ticks of net forward travel over 1 s of powered feed also ends the trial. If stalled, press STOP and disconnect power before inspection. A brief loss of steadiness after feeding starts stops the belt. Within 0.25 inch and 0.5° of the firing pose it can resume after settling and rechecking speed and aim. Failure to settle within 1 s aborts the run. B still cancels immediately. After any partial feed, verify remaining balls before reloading. Disconnect power before clearing a jam. A new A hold repeats the previous load at this stop. Each volley records one CSV row with preload_count 4 and the operator's volley_hits, with camera frames through 1.8 s after completion. A manual single or timed Nectar feed records preload_count 1. The optional volley_hits field records observed hits independently of that feed count. A timeout keeps its diagnostic result. Sensor trials record 0.

**Fast pickups.** Hold X alone at fixed or Shot Route Drive stops, or Y on the older moving routes until the correct P or N count increases, then release and wait for IDLE. Shot Route keeps matching readings from one fast crossing until the 100 ms vote finishes even if the entrance clears first. A single reading or a tie cannot choose a lane. If the ball passes through and the count stays at zero, release the intake button and stop before clearing the robot.

![Shot Route controls](Controller-1-ShotRoute.png)

Select **Shot Route** under calibration. The default **FIXED_STATION = true** uses Pedro robot center **(48, 24, 90°)**, shooters facing +Y. No wall or intake offset is added. Keep the intake deployed. Start empty for the turret check or sensor trials. For declared preloads follow the instructions above. Keep the turret, intake and flight path clear. INIT commands stored turret zero. Verify **Drive OFF**, Pinpoint READY, and physically check that the Red audience cell is raised. A conflicting target blocks a shot. A missing detection leaves the visual check to the operator. This mode disables both travel and Pedro hold. Displacement beyond 1.25 inches or 3° pauses the test.

For sensor trials, after the unloaded check below, tap **RB** once for READY. Select LT Pollen, release, then click the right stick to preview the model. Check turret alignment before loading. Start with the entrance empty, hold X at the fixed station or Y on moving routes, then offer one Pollen. Wait for P 1 N 0. Release the intake button and wait for IDLE. Confirm the raised cell, flight path and aim. For fixed Pollen singles, tap Down, wait for LOAD and hold A alone for 1 s. At fixed or Shot Route Drive stops, select RT for one Nectar, release and wait for Manual READY, then hold A alone for 1 s. The older routes use a tap for a sensor-counted single. An early A is blocked and never queued. Let the camera finish. Only the older routes require GRADE. Inspect the first shot and repeat at unchanged settings to establish consistency. Change one variable at a time. Use RT for separate Nectar trials.

| Red audience estimate | Turret CW | Hood | RPM |
| --- | ---: | ---: | ---: |
| Pollen | +14.6° | 73° | 2975 |
| Nectar | +28.4° | 72° | 3000 |

These are model predictions after RS reset. The two lanes have separate pivots and independent trims. Blue Nectar falls outside the current model at this station.

**Optional moving routes.** Only when FIXED_STATION is off before INIT, the robot can travel and hold position. Check the full route and all clearances first.

[Open the interactive ten-mat map](ShotRoute.html) for both alliances. It uses the original biobuzz.png coordinates. Bottom left is (0, 0) and top right is (144, 144). Only the eight floor mats at X 24–120, Y 0–48 are used for driving. The two additional mats at X 48–96, Y 48–72 support the Hive. The green-check drawing defines coverage only. Use the actual wall at Y = 0.

For moving routes set Dashboard **ShotRouteOpMode** before INIT. TEN_MATS defaults on. Leave BLUE false for Red audience, or set BLUE true for Blue audience. Both start in the same place. Face the shooters toward +Y, align the left end of the intake at X = 48 and put the rearmost point against the wall. CAD defaults INTAKE_LEFT_IN = 192/25.4 and WALL_TO_CENTER_IN = 291.75/25.4 give the chassis center (55.56, 11.49, 90°). Adjust these offsets if the deployed mechanism differs. Stay still until Pinpoint READY and verify the displayed center. The raised opening is (59.242, 56.223) for Red or (84.758, 56.223) for Blue, height 59.537 inches. SCORING and START_X/Y apply only with TEN_MATS off, which retains the original seven-stop full-field route.

**Check direction with no balls after Play, before the first RB.** Wait for turret zero. Tap D-pad left and verify −15° is physically left from the robot's perspective, counterclockwise from above. Tap right for +15° and up for straight ahead at 0°. Pause between commands. Check that encoder angle follows the correct sign, returns to zero and stays there during intake. If the turret moves the wrong way, E3 is unresponsive or intake changes the reading, stop and check Robot Setup 21–23 and the E3 lead before testing shots. Stored servo zero assumes physical forward. This test does not automatically home against a switch.

| Gamepad 1 | Action |
| --- | --- |
| D-pad in STOPPED | Tap left for −15°, right for +15° or up for 0°. Only available while stationary and before travel or following a brake. |
| Tap RB / LB | Fixed mode uses RB to enter READY. LB has no travel function. In moving modes RB drives the first or next leg. LB returns one stop. No automatic travel after a shot. RB retries the current destination after travel interruption. |
| Hold X at the fixed station or Y on moving routes while stopped | Supply balls to the rear roller from clear of the robot. Wait for bed confirmation, release and let storage finish. Can load at start and refill at any stop. No automatic search or assumed preload. |
| Press LT / RT past halfway | Select Pollen / Nectar. Before an explicit selection, an available lane selects itself. |
| Right stick left / right | Adjust turret live by −0.5° / +0.5°. Hold to repeat, faster above 80%. |
| Left stick up / down | Adjust hood live by +0.5° / −0.5°. Release both sticks before A. |
| D-pad left / right in READY | Tap to subtract / add 5 RPM. Limit ±300 RPM from model within 2500–3500 RPM. |
| Click right stick in READY | Restore model hood, turret and speed for this lane and preview the aim. Travel or brake clears trims. Edits before RB only test the servos. |
| A in READY | Manual READY repeats the displayed load after a fresh 1 s hold, even with zero inventory. Check the lane and count first. Older moving routes use a tap for a counted single. |
| After feed | At fixed and Drive stops click LS to add a hit, or skip scoring. On older routes X saves a hit and Y marks a miss in GRADE. |
| Older routes in GRADE, tap D-pad up / down / left / right | Save high (overshot), low (undershot), left or right looking along the shot toward the Hive, including sideways shots. Use one direction. |
| After feed, tap Back | Mark NO_FEED. Check actual inventory before continuing. A completed conveyor cycle decrements the count even if a ball jams. Stop, clear and restart if inventory disagrees. |
| Hold B | Brake and cancel mechanisms. Release all controls. A pending grade survives. RB restarts a canceled leg. Driver Station Stop ends the session. |

**Stops 1–9** leave the wall straight to (55.56, 24) and trace two passes at heading +90°. Red then visits (43.24, 27), (55.30, 29), (63.18, 29), (75.24, 27), (74.24, 23), (69.24, 19), (59.24, 18), (48.24, 21). Blue mirrors stops 2–18 across X = 72. At Red stop 3 Pollen aims straight ahead and at 4 Nectar aims straight ahead. Those lanes swap on Blue.

**Shot Route intake.** This mode uses the Dec 21 21:32 intake profile. Both entrance sensors arm at 50 mm, trigger below 50 mm and clear at 55 mm. A side that starts blocked cannot trigger until armed. The right sensor may show STARTUP when the empty ramp reads 28 mm. The left side arms independently. Other modes retain the separate right threshold. Both Shot Route and Robot Setup INDEX use automatic routing, the same bed-confirmed storage cycle, and no standby spin. The roller and belt run at 100% during their forward stages. A 100 ms color vote needs a majority of at least two. A bed must clear above 45 mm then cross below 40 mm during transport. After confirmation, delay 50 ms, reverse the conveyor at 100% and both wheels at 20% for 400 ms with beds released, then engage and index 250 ticks. Capacity and rejection rules follow Collection.

If the ball is inside but inventory reads zero, stop the test. Keep the robot empty before the next INIT. Shot Route saves RR-*-ShotRoute_*.log under FIRST/ShotRoute alongside the CSVs even if A never starts a trial. Check BUTTON and TRIAL events, INDEX stages, armed flags, entrance distances, colors, last bed distances, belt ticks and counts. Get-ShotRoute.ps1 pulls these logs as well.

**Stationary check log.** For fixed station wait for zero, then use Right, Up, Left, Up with the robot empty and stationary. Keep each command for three seconds. Compare the two returns to 0°. The fixed station uses the stored servo midpoint in both directions with a test scale of 840° per normalized servo unit. Verify physical forward and ±2° agreement before RB. Other modes retain their existing mapping. Compare actual motion from above with the encoder and check forward zero. Each tap records the command, measured degrees, error, E3 ticks, servo position and alignment at the first loop and around 250, 750 and 1500 ms. The check CSV includes the Limelight age, latency and ID/tx/ty triples. Use the final sample of each step for comparison. Stop saves partial checks. Pull with Get-ShotRoute.ps1 even if no shot was fired. Check-&lt;session&gt;.csv is separate from graded attempts. Stop testing if direction is reversed or error stays outside ±2°.

**Paired shots.** [HiveRange](../HiveRange.html) shows simultaneous candidates in dark green. Choose Fixed heading to inspect the actual Pedro pose or ±90° to calculate a different chassis heading for each point. On the practice route, stops 12 and 16 line up both bearings. The match planner can command a pair when both lanes are loaded. Shot Route is intentionally single-lane for individual grades. This is a geometry prediction. Verify separately before trying both loaded in match mode.

**Stops 10–18** share one center at (59.242, 24) Red or (84.758, 24) Blue. Each RB requests one new pose. Chassis headings are 90°, 129.8°, 172.63°, 129.8°, 90°, 50.2°, 7.37°, 50.2°, 90°. The forward pivot offset makes stops 12 and 16 produce +90° and −90° turret requests for both lanes. Compare 11 against 13 and 15 against 17 with the same ball to measure backlash. Use the same lane through the sweep or check the recorded approach direction. The hard limit is ±105°. The nominal sweep leaves 15° margin.

One leg times out after 8 seconds. Arrival needs 350 ms steady within 1.25 in and 3°. A separate practice bounds check brakes if odometry leaves the route area. Shot Route requires finite turret encoder agreement within the displayed arrival tolerance (manual Nectar 2.10°, otherwise 2.00° by default) and normal settling before feeding. At manual stops, both lanes can correct small persistent turret drift in READY within the existing limits. The chassis stays still. After shooting, repeat at the same point or select another stop. At the last stop use LB to work back.

Check the route without balls first. Then collect five or more singles of each lane at each stop, recording every miss. Keep the raised side fixed. Check a known field reference periodically for odometry drift. Use separate sessions for changed starts, targets or hardware. This tool does not change solver coefficients.

Each session writes **FIRST/ShotRoute/Route-&lt;session&gt;.csv** on the Control Hub. Android Studio Logcat tag **ShotRoute** also prints saved rows. The CSV is authoritative because later edits replace the same attempt. PENDING with blank hits means unscored. A save error blocks the next request until A retries. Stop retries any unsaved rows. Copy files after Stop via [Get-ShotRoute.ps1](Get-ShotRoute.ps1) from the checkout.

```powershell
& ..\doc\controls\Get-ShotRoute.ps1
```

This pulls sessions to the parent Robot Hardware/ShotRoute folder and summarizes the newest file. Use -Serial for a particular ADB device or -Csv for an existing file. Only HIT, MISS, HIGH, LOW, LEFT and RIGHT count. PENDING, ABORTED, TIMEOUT, FAILED and NO_FEED stay available for diagnosis. New files include layout, hive_x/y, turret_before (previous command), lash_dir (last significant commanded direction), and turret_error (measured minus commanded at feed). The second summary groups by lane, nearest 15° and direction.

**Limelight review.** At INIT, check Limelight status and use the Driver Station camera stream for a still view. See the [stationary camera check](../../Robot%20Hardware/ShotRoute/CameraCheck-20261222/index.html). At first feed the CSV records ll_age_ms, ll_latency_ms (capture plus targeting) and ll_tags as space-separated ID/tx/ty triples in degrees. Samples older than 150 ms omit the bearings. Compare matched IDs across stops. A tag group can lose individual markers. Session IDs increase even when the Hub clock resets, so they may differ from request_ms. Shot Route starts reading the camera on an accepted A press when SAVE_LIMELIGHT_FRAMES is enabled (default). It saves continuous MJPEG frames from 400 ms before feed through 1800 ms after a single feed starts or a volley finishes. Pre-feed history is capped at 32 frames and 2 MiB. Let capture finish before pressing Stop. New CSV fields model_rpm and rpm_delta distinguish the prediction from the applied trim. Stay still for this window before moving or starting the next attempt. Check Limelight telemetry for a frame count or camera error. A missing stream does not block shooting or grading. Stop or brake can shorten the burst.

The pull command also creates a local HTML gallery beside the newest CSV. Keep the matching Route-&lt;session&gt; folder with it. Each frame_dir points to a shot folder with JPEGs timed relative to the first feed loop. Negative times show pre-feed aim. Timestamps mark receipt by the Hub, not exposure or ball exit. Scroll each strip and select frames for full resolution. Use the controller grade if the ball or opening is out of view. Compare like shots by lane, range, turret angle and approach before adjusting aim, hood or RPM. New logs mark turret_positive as CW. Keep older logs separate.

The goal columns describe commanded chassis waypoints. x/y/heading are measured when A is accepted. feed_x/feed_y/feed_deg and turret_meas are sampled at feed start. rpm is commanded wheel speed, rpm_feed is the wheel sample from the loop that starts the conveyor, rpm_min is the minimum sampled during feeding. None measures actual ball exit speed. Voltages are the lowest valid Hub reading at request, feed start and throughout the trial. Times are milliseconds. Missing data can be blank, NaN or −1 for absent timing.

After building TeamCode debug, run [CheckShotRoute.ps1](CheckShotRoute.ps1) from the checkout for desktop checks of waypoints, settling, labels, CSV and retry behavior. Verify travel, cancellation, ball transport, aiming, labeling and extraction on hardware before relying on results.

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

Adaptive RED paired-bed recovery uses clear intake distances and fresh paired bed crossings for Pollen and Nectar. A stable 150 ms pair can complete verification and start bed release. Continue holding RB through storage. Verify actual inventory after any fault.

Adaptive RED firing recovery. After observing that the currently feeding lane is empty, click G2 right stick once to confirm it empty and allow sequential feeding to advance. Never use with balls remaining. The command is logged separately from detected launches. In REVIEW, right stick still records unknown launched outcome. Grade all results and RT save.

Adaptive RED Nectar intake opens the splitter on a valid alliance Nectar entrance reading and requires bed confirmation before counting. Continue holding G1 RB through storage. A conflicting bed arrival stops with BED_LANE_MISMATCH. Verify physical placement before acknowledging any fault.

Adaptive RED Nectar-only shots can now apply bounded encoder trims before first feed. Watch TURRET_TRIM and measured aim. Wait for settling. An error that remains outside firing tolerance still prevents feed.

Adaptive RED Nectar prefeed aim can apply one last 1-degree step only after measured response to the previous steps and extra settling. Watch up to three trim steps. Feeding still requires the usual aim tolerance.

Adaptive RED intake records combined raw color frames for calibration. Gate faults still require STOP and checking the mechanism. No additional controls are needed. Right-side diagnostic sampling outside its routing distance does not classify a ball for routing.

Adaptive Practice has a provisional left-side Red Nectar fallback for two consecutive qualifying unknown-color samples. Counts still require bed confirmation. Test one ball at a time and verify the splitter sends Pollen and Nectar to their proper beds.


### Adaptive RED prepared turret aim | 25 Dec 2026
Wait for the INIT centering sequence to finish before shooting. It takes up backlash at -12 degrees, returns to the stored raw center pulse and zeroes only after encoder quiet. For a calibrated single-lane hive shot the turret first approaches from below its final pulse, then uses the measured clockwise inverse map and encoder gate. Keep the sweep clear. G2 A, intake, inventory and review bindings are unchanged.
Changed targets during a volley stop the conveyor before another preparation move. A caller that has not stopped feeding cannot bypass that preparation. The new fit is used within +/-92 degrees in Adaptive Shot Practice RED; the existing bounded mapping remains outside that range and in other OpModes. Command travel remains +/-105. Initial acquisition uses the lane firing tolerance minus one encoder tick (about1.956 degrees Pollen /2.056 Nectar at8192ticks/rev), plus the500ms stable window before feed. The prior1.5-degree first-shot gate was removed after the loaded Nectar failure. Once acquired, the running limits remain 2 degrees for Pollen and 2.1 for Nectar with fresh feedback. Readiness is an acceptance gate and does not establish perfect mechanical stillness. Recheck forward alignment and loaded shots on the field.


## Competition readiness plan

See the [January 4 milestone roadmap](../../.codex/competition-readiness.md) for planned seeker, Flower, simultaneous intake/shoot and moving-shot validation. This is a plan, not new controller bindings. During match integration, audit these cards against TeleopBase: current G1 Y requests PARK, while Flower pickup is G2 Y. Regenerate affected cards with implemented changes; do not use planned features as if they were enabled.


## Temporary turret cable diagnostic

[Pollen Feedback Pulse controller card](Controller-TurretCableCheck.png). This temporary bench mode is host-started, not match TeleOp. New sweep option uses Pollen only at20% open-loop for2 seconds at raw command angles0,-45,0,+45,0,-90,0,+90,0; wait for wheel coast before moving turret. Both gamepads B and Driver Station STOP cancel; all other motors stay off. Measured turret-angle guard remains105 degrees. Empty and clear only. Remove this temporary mode before the competition release.


### Parallel preparation | 26 December 2026

Adaptive Shot Practice RED now commands turret preparation, hood and shooter spin-up together after storage/preload. Normal aiming no longer waits for wheel coast, and aiming does not repeatedly reset wheel acceleration. Feed still waits for fresh encoder angle, settling and target RPM; changed aim stops feed before preparation, and nonfinite wheel speeds inhibit motion/spin. The short dual-wheel electrical stagger remains independent of turret settling. No controller bindings changed. Simultaneous loaded calibration remains pending acceptance; no moving-shot or concurrent-intake capability is enabled by this change.


### Mixed-load Pollen held-edge recovery | 26 December 2026

Adaptive intake preserves valid Pollen bed baseline distances above40mm even when one sensor has not rearmed above45mm. A fresh crossing on the other sensor, fresh Pollen color evidence, held close reading, substantial partner movement and clear entrance may confirm the incoming Pollen with Nectar already stored. Wrong-route, conflicting-lane, invalid/stale/preblocked evidence and capacity checks remain. HoldG1RB through each storage cycle; no bindings or global thresholds changed. Physical mixed-load retest required.


### Shared first-color practice vote | 26 December 2026

Adaptive intake starts a full vote window when the first valid color arrives after blank reads, for both Pollen and Nectar. It retains that deadline after evidence begins, still requires a two-sample majority for normal routing and fresh bed confirmation before counting. Existing short-Nectar routing checks remain. This replaces the Pollen-only timing exception; no hue, gate-position or controller changes.


### Active-lane aim recovery | 26 December 2026

Adaptive sequential volleys can correct the currently preparing Pollen or Nectar lane even when the other type waits in storage. No correction while feeding/loading/moving; dual shared aim keeps its separate overlap check. TurretController retains its per-target correction limits and settled-angle/RPM feed gate. The old per-volley single-type restriction and duplicated three-step wrapper were removed; log step is a volley total, while the controller bounds each target. Pollen prefeed speed assistance also follows active feed pattern instead of requiring no Nectar inventory. No binding changes. During live firing only, G2 right-stick click may confirm the active lane empty after observing every ball leave; this remains explicit manual evidence, not an automatic exit count.


### Adaptive Nectar speed envelope | 26 December 2026

Nectar velocity-request feedback and the2% upper-speed feed guard apply across Adaptive voltage profiles, including LOADED_LOW. Previously only COMBINED enabled them. Existing combined-profile underspeed assistance/short dwell stay profile-specific. No button changes; live physical3N test remains pending. This does not change dip thresholds or prove automatic count accuracy.


### 175-tick storage trial | 26 December 2026

Adaptive Shot Practice RED defaults to175ticks for both Pollen and Nectar forward storage indexing. Pollen still uses position control with the existing short-index gain/tolerance/settle safeguards; Nectar retains its existing open-loop stop-at-travel behavior. Log actual travel rather than assuming it equals the requested target. Reverse stays400ms at the existing powers; the proposed third-Nectar reverse extension was removed before deployment. Full-load skip behavior is retained: fourth Pollen and third Nectar do not forward-index. INIT LB toggles Pollen175/250 only; do not toggle during this trial. START events record both requested index values and reverse duration. Test4P then3N separately, inspecting placement before shooting. No match-mode storage defaults changed.


### Empty waiting versus confirmed transport | 26 December 2026

While Adaptive intake is held, an unrecognized right-only crossing with the left entrance clear remains WAITING_FOR_BALL. The roller can continue; conveyor/shooters stayoff, bedsengaged, no count/transport timer or RB fault starts. Keep sampling; recognized color or a separately armed left crossing starts the ordinary pass. Release/cancel/fullcapacity stillstop. A confirmed/unclassified physical pass keeps bounded jam handling. Raw contact remains separate from confirmed-pass telemetry; automatic seeking still conservatively checks raw contact pending its own field validation. StorageP175/N175,reverse400 unchanged. Test10semptythen3N without restarting, inspect placement before firing.


### Entrance corroboration and roller-only RGB capture | 26 December 2026
Session1798349191774 faulted COLOR_TIMEOUT with no ball offered: left44..45mm,hue123,class0; right34..35mm,class0,no bed evidence/count. Previous right-only safeguard was insufficient. Both entrance sides, including paired distance background, now remain provisional WAITING_FOR_BALL until recognized color or a fresh bed crossing corroborates arrival. No timed color pass, stored-ball transport, inventory increment or RB fault from distance-only waiting. Preserve bed observation after entrance clears for genuine colorless paired-Pollen recovery; retain first baseline and timestamp first fresh edge on promotion, so stale/weak/contradictory bed evidence cannot be accepted.
Default Adaptive profile adds120ms roller-only capture after corroboration; no conveyor override is introduced by capture. User explicitly rejects pausing conveyor. Capture does not delay RGB polling, does not repeat on every poll and spans early route decisions; cancellation clears it. Existing storage/conveyor phase sequencing retained. P175/N175,index skip unchanged; Nectar reverse500ms per operator, Pollen400ms. Explicit historical storage profiles retain zero capture duration; front-end corroboration is shared by all Adaptive profiles. No normal-match timing change.
Regression covers60s empty distance contacts(right,left,both,paired) for P/RedN/BlueN with empty/mixed/near-full inventories, followed by a counted real ball; full4P/3N175cycles, roller120ms timing, actual corroborated jam timeout and prior recovery/rejection/grade/pose cases. Obsolete empty-contact timeout assertions now expect waiting; jam/late-bed cases explicitly supply one corroborating color sample. Full suite passes; physical empty wait and3N storage test pending. No host motor or drive test, no Git commit/push.


### Both shooter reverse powers40percent | 26 December 2026
Battery replaced by operator. Requested both Pollen/Nectar shooter motors -40% instead of -20% while reversing. Shared IntakeController.SHOOTER_REVERSE=0.40; existing intake/storage and pre-shot ShotLoad consumers both apply the negative sign. This updates normal/shared reverse consumers as well as Adaptive practice. Conveyor power, all timings, P175/N175 and Nectar500ms/Pollen400ms reverse durations unchanged. Recovery/storage regression passed with explicit -0.40 assertions. Physical placement under increased reverse power pending. No host motor/drive commands or Git push.


### Competition arrival handling and reverse30 | 26 December 2026
Operator reports Session1798350332397: first Nectar physically stored correctly; second jammed at gate. START station1(48,24,90). N1 color20564ms, bed20989ms,500msreverse, actualforward203ticks(request175). N2 at25068..25453ms has multiple strong validRedN samples hue24..30/sat0.56..0.64, but READY,pendingfalse, gateclosed,belt0,countN1. Not a color-classifier miss: left distance stayed~31mm after N1 and never cleared55mm, so rawactive never reset and the second validcolor was ignored. Raw logs retained; no shots or grades/model changes.
Voltage correlation: N2 sampled11.877..12.227V with no gate/feed command; N1 successfullystored despite11.30V minimum at belt forward reversal. Fresh battery alters open-loop speeds but does not explain the missing gate request. Keep voltage logged and separate command logic from physical speed/placement. Operator supersedes40percent reverse with BOTH shooters -30percent (shared constant0.30); timings unchanged(P400ms,N500ms),indexes175/175,120ms roller-onlyRGBcapture.
Fix classifies a fresh color after150ms colorless evidence without requiring a distanceclear. Observe that quiet interval during transport/storage as well as READY. If newcolor arrives during storage, queue its vote; never switch gate or belt for that queued ball until previous storage finishes. Default Adaptive profile meters rollerOFF during DELAY/RELEASE/REVERSE/REENGAGE/INDEX/SETTLE/GATE, then resumes automatically. Historical explicit replay profiles retain original roller output behavior. Unknown emptycontact waits indefinitely; long gaps do not impose a collection deadline. Genuine corroborated COLOR/BED/INDEX jam bounds remain. Counts still require fresh lane-bed evidence, not color or elapsedtime. Full/cancel behavior retained. No shooter firing setting or drive change.
AdaptiveRecoveryTest passes116 simulated cases:29 valid arrival orders(P/N capacity4,Nmax3),bothalliances,close160ms afterbedarrival or60second gaps. Entrance never distance-clears afterfirstball. Assertions cover storage rollerOFF,queuedvotes,correctlane/countonlyatfreshbed,allorderscomplete withoutfault. Existing empty60s contacts,full4P/3N,index/recovery/negative/rejection/grade/pose suite also pass. Recorded intake replay CheckSecondNectarGate.java now requestsgateonN2 color with no inventedsecondcount. Synthetic/replay validation only; physical cadence/storage pending. Previous gatefix a95213e installed before final continuous/reverse30 update; superseded by latest build. No hostpowered/drive tests or Gitactions.


### Storage-phase phantom entrance fixed; reverse back20 | 26 December 2026
Session1798350924648: operator offered N1 only, says storage not going down/timeout before N2 offered. Count1 at20223ms; bed-command disengaged0.483 at20268, conveyor-1.0 and shooter-0.30. REVERSE exits20858(actualpoll590ms vs requested500ms), encoder814->264: net-550ticks. This proves belt motion and servo command, not physical servo release. Nforwardindex actual180ticks to444 at21249ms. A new distance-only crossing duringREVERSE at~20460 set pending=true (READY-only probeguard missed storage-phase path). All RGBclass0, yet finishINDEX startedCOLORwithgateclosed, belt+1, thenCOLOR_TIMEOUT22501. Encoder444->3132: unintended+2688ticks, likely disturbed N1 finalplacement. No secondball offered; no secondcount/shot/modelupdate.
Fix: all Adaptive new entrance crossings in READY or storage phases are provisional until color; unknown queuedprobe cannot switch to COLOR, run forward transport or fault. Continue active storage while probing(no earlyreturn except READYwait); don't treat current storage-bed motion as fresh next-ball corroboration. needsBed/unclassified only considerprobes inREADY, preserving true-colorqueue andpoststoragefreshbedevidence. Status displaysactualstoragephase ratherthanWAITINGwhilebusy. Real queuedcolors still vote without changing currentgate/belt untilstoragefinished. Userrequests restore bothsharedshooter reversepowers -20%(constant0.20); conveyor-100%,Nreverse500ms,P400ms,index175,capture120,meteredroller unchanged.
Recorded CheckNectarStoragePhantom.java replay now confirms N1bedrelease/reversecommands,exactly1count,thenzero belt/wheels/no pending/no fault afterindex. Prior CheckSecondNectarGate replay still requestsN2gate on validcolor, withoutinventedcount. Expandedcontinuous-arrival tests232cases:29validorders,bothalliances,160ms or60s gaps,stuck entrance OR repeated clear/unknown-distance rebounds duringstorage/waiting. Allcasescomplete;existingnegative/index/recovery/rejection/storage/grade/pose tests pass. Obsolete indexnoise assertions nowexpect provisional waiting insteadof pendinglogicalpass. Fullbuildpasses;physicalservo/placement andback-to-backperformance stillpending. No hostmotor/drive tests,noGitactions.


### Post-feed aim recovery both lanes; encoderless competition candidate | 26 December 2026
Session1798351342606 attempt1: operator2Nlaunched/2hits,thirdremained dueaim. Logs auto2agrees,initial3,reviewPENDING/TIMEOUT(noCONFIRM);retainmanualoperatorobservationwithoutinventingmodelupdate. Initialcmd20.130921,encoder21.577148(+1.446),firstfeed8172ms. Secondfeed9086ms(+1.930);by9311msencoder22.324219(+2.193),N2.10deg gateblocksfeed. N1remaining9427ms. No trims. Root eligibility !flowAnchorValid disabledallcorrectionafterfirstfeed, and prepared-motion permissionalsoused!flowAnchorValid;wronglyconflatedhistoricalfeedwithcurrentbeltmotion. Wheel/voltage changesmayexplaindrift butdonotjustifywaitingwithoutrecovery.
FixbothP/N: correctPracticeAim allowssingleactivelanewithremaininginventory whilecurrentbeltstopped,notloading,notmoving;historicaltravelanchorisretained. Onacceptedboundedtrim stopbelt,engagebothbeds,wait150msbeforepreparedmotion,resetreadydwell;preservecounters/dip/conveyortravelhistory andwheelcommands. Permitpreparedmotionwhen!flowing,finitefeedbackspeeds,bedsready. Existingfreshencoder/stableaim/750mssettling andP2.0/N2.1limits remain;per-targetcorrectioncapsand+-105unchanged. Acceptedtrim grantsatleast6sfurtherpracticewindowwithin24soverallcap,avoiding12sdeadlineabortingactualrecovery. No automaticfeedwithoutverifiedaim inpractice.
CheckPostFeedAim.java recordedrefusalrequestsboundedcorrection9624msafterpriorfeed;oldguardrejects.24syntheticpostfeedcases(P/N,sixangles-85,-45,0,20,45,85,bothdriftsigns)passfreshreacquisition,bedwait,unchangedtarget,bounds. Existingprepared/calibration/232arrival/recoverytests pass. PhysicalthirdNandfourPvolleyvalidationpending. UserSTOPconfirmed;nohostmotor/drivecommand orGitaction.
First-moveaccuracy goal remains,notclaimedsatisfiedbyrecovery. Audit3independentuntrimmedpost-cableNapproachesnear20.13..20.18deg yieldsmedianloadederror+1.446deg,range1.350..1.704,voltage12.144..12.288V;leave-one-approach-outresidualRMSE.224deg. Narrowone-positiondata cannotvalidateallangles,Pollen,voltagecompensationorshotgeometryaftermapchange. first-pulse-loaded-candidate.json savedOFFLINEONLY;productioninversemapunchanged pendingemptyloaded-anglequalification. Priorcable-sweep20percentwheeltests arenotfullspeedloadedinverse-mapcalibration.
Userwantseventualcompetitionwithoutthroughbore. AddedseparateTeleopMech RED Encoderless TEST;normalREDandAdaptivepracticekeepfeedback. EncoderlessTurretAimusesmeasuredPreparedTurretAimmap[-92,+92],rawservozeroreferenceandtimedCWapproach:INIT-12pulse1s,center1.2s;CWonefinalpulse>=750ms,CCWreversebackoff900ms+final750ms. Unsupported/nonfiniteangleblocksreadiness;allpulsecommandsbounded+-105. Estimatedmodelgoalnevermasqueradesasencoderreading:measured/slipNaN,home/modelstatuslabelsexplicit. Turret instancechoosesmodebeforehoming;calibration/practicerejectencoderlessselection. Noencoderreadinhoming,aimupdate,readiness,diagnostics;null-encoderintegrationpass. CalibratedcandidateinheritsmainREDcontrollerbindings;mainTeleopBaseonlyselectsmodewhennewsubclassoverridesdefaultfalse. Bothballlanesusecandidate;thisisnotcompetitiondefaultorphysicallyaccepted. No globalnewloadedbiasapplied.
Existingcontinuousmainshootingupdatesaim/spinwhiledriveandretainsmoving-feedinterlock. Usergoalincludesdriving,intake,shootreadyandfuturemovingfire. Sharedbeltstorage-reversevsfeed-forwardownership andmoving-shotvelocity/headingrate/exittimingcompensationremainmilestones;nofalseclaimofsimultaneousstorageandfeedormoving-shotaccuracy. Currentpose/time/logsallowofflinevelocityderivation. NextphysicaltestfeedbackAdaptivepractice:clearrobotpowerOFF,station1,load3N,fireG2Aatrest,verifyalllaunchesandhits/remaining;then4P. Encoderlessphysicalacceptancelaterwithemptyrobot,fullsweepclear,recordencoderasexternalvalidationbeforedisablingitforcompetition.


### Glancing color gaps and both-lane capture | 26 December 2026
Session1798352322171: N1stored/count1,secondNjammedgate;no falseCOLOR_TIMEOUTinthisrun. LatestN2leftqualifiedfallbacksamples25489ms(hue56.59,sat.4824,level466,43.60mm) and25775ms(hue55.68,sat.4902,level466,48.25mm),286msapart,interruptedbydistance/RGBocclusion. Existingfallback200msconsecutive/resetonunknowndiscardedbothevidence. No gateopenforN2,no secondbed/count. Thisisadifferentcausefrompreviousmissinglogicalpassandstorage-phantomfixes;do notundothose.
AdaptiveIntakeColor nowkeepsqualifiedRedNfallbackevidenceacrossunknown/distancegapsupto400ms. Onlyanewqualifiedsampleemitsclass;unknownneverrepeatsoldclass. Recognizedconflictingcolor,explicitcollectioncancel/reset,clockreversal/staleevidencecleartracker. Existinghue35..60,sat>=.45,value>=.5,level>=300,distance<50andtwoqualifiedsamplesunchanged;no wideningPollen/Blueclassificationorinferringcolorfromdistance. MechcancelpathsresetVisionevidence.
BothP/NandBlueNcapture:twoentrancesclose(L<25,R<23mm)canstart120msroller-onlypausebeforeclassification;no belt/wheelmotion,gateopen,count,logicalpassdeadlineorRBfaultfromthatunknowncontact. Maxonecaptureper1s preventsrepeateddistancebounceextendingpauseforever;release/cancelresets. Strongknownarrivalusesexistingcapturehelperwithoutdoublingpause. Normalemptybackgroundleft44/right35doesnotmeetclosepair;unknownwaitingremainsindefinite. Knowncolorqueue/232arrivaltestsretainfreshbedcountandstorageownership.
RecordedCheckGlancingNectarReplay recognizesN2at25775ms,requestsgatewithoutinventedsecondbedcount;physicalcontinuationnotreconstructed. Colorstale/conflicting/dark/far/backgroundchecks,both-lanecapturetiming,232mixedarrivalrecoverytestsandfullbuildpass. Installed/readbackverifiedAPK 95c7271f1bf56b375d41e6213a135a3eb512a9fa1e4814a6ef04bfb8657e0d63;bothshootersreverse-20%,N500/P400ms,index175unchanged;post-feedP/Naimrecoveryretained. Operatornowtesting3N;nostart/stop/motordrivecommandsfromhost,noGitaction.
Gatefeedbackquestion:currentgatePollenisstandardFTCServointerface;getPositioniscommandedposition,notshaft/loadfeedback(FTCServoAPI). Hardwaremapdoesnotidentifyafeedbackwire/loadsensor. Existingentrance/bedreadingscaninferblockagebutcannotprovephysicalgatepositionorpressure. Operatoracknowledgescurrenthardwaredoesnotsupportdirectgatefeedback.


### Occupied-bed arrival confirmation, both lanes | 26 December 2026
Session1798353375978 afterNreview,repeat4Pcollection: P1/P2stored/counted;P3knownentrancecolor1at123987decisionms,exitclearat124048,baselinePbedboth6.357mm. DuringP3passbothsensorsmovedoutto34.116/33.769(at124289),thenreturned13.713/12.701(at124630),10.794/6.358,then6.358/6.358. Nevercleared40/45mmthresholds,sonofreshrisingcrossingarmed. VERIFY_BED124577->BED_UNCONFIRMED124984,countstuck2. UserconfirmsP3fullyinsidebedwithother2. Thisiscovered-bedmotionwithnonewclearcrossing,notphysicalmissingballorwrongthirdindex. SuggestedP200changeconsidered;operatoracceptsretain175forconfirmationtest(thirdindexneverranbecauseconfirmationfailed).
NewOccupiedBedArrivalsharedP/Nhelpercapturesbothclosedsensorbaselines<=20mm,thenrequiresfreshcurrentrecognizedlaneentranceandbothsensorsmoveaway>=12mm(eachpeak>=20),return<=20and<=baseline+8,on>=3freshpollsfor>=150ms. Invalid/static/onesided/weak/stale>150msfeedbackgaps/contradictorylaneorroutecannotqualify. Noauto-incrementfromoccupiedpresencealone. ArmwhileREADYprobe/currentCOLORallowsnextqueuedballbaseline;onlyobservecurrentCOLOR/VERIFY/TRANSPORT,notpreviousstorage-motion. Preservecurrentpassbed/color evidencewhileTRANSPORTawaitsarrival;clearafterconfirmation/storage/cancel. Currentinventorymustalreadycontainthesamelane,capacityandrouteguardsretained. ConfirmationeventsPOLLEN_OCCUPIED_BED_RETURN/NECTAR_OCCUPIED_BED_RETURNthenexistingbedrelease/reverse/indexsequence. BothP/Nstandardclear-crossingrulesremain. Noindices/RPM/hood/turret/feed-gapschanges;P175/N175,P400/N500ms,shootersreverse-20%.
RecordedCheckThirdPollenOccupied replaycountsP3exactlyonceat124825msandrequestsbedreleasewithoutBED_UNCONFIRMED. Replaydoesnotpredictphysicalnewstorageposition. UnitnegativecontrolsandfullAdaptiveRecoveryTestpass,includingbothoccupiedlanes/alliances/startingloads,route/knowncolor/onesidedmovementcontrolsand232continuousarrivalcases;buildpasses. UserSTOPinlog183088ms. Nohostpowered/driveorGitactions. Physicalnextemptyrobotstation1,full4Pcollection;confirmP1..P4andplacementbeforefiring. AutomaticEXITcounterunder-count(P4auto3vsactual4,N3auto2vsactual3)remainsseparatependingfusioncalibration,notclaimedfixedbyintakechange.


### Integrated Adaptive-only audit and next build | 26 December 2026
UseragreeskeepAdaptivepracticeuntilvalidationcomplete;wholesaleTeleopREDpromotiondeferred. FullauditinRobot Hardware/CompetitionReadiness/SYSTEM-AUDIT-2026-12-26.md. Implementedshortdrivepausecheckpoint/resume(stoppedoutputs,<=1s),explicitinterruptionlogging,known-lanestrongband-bedcrossing,genericP/Noccupiedbedreturn,oneboundedfeedreloadwithoutinventedexits,andactualbedexitobserverlog. P200/N175,reverse20percent/P400/N500 unchanged.11desktop suites andfullbuildpass;N2bandreplaycounts8728ms. Archived3temporarybenchclassesoutsidecheckout;no userworkorGitpush. Automaticcounterquantityunder-countremainsobservability/validationtask:matchedN2gaps343..916overlapmissedN3gaps417..524;blind+1contradictedbyactualP3auto3/oneFAILED. Newexit_evidence.csvisindependentactualsensorinstrumentation,notafalseclaimofverifiedfusedcounts. Physicalnext4Pthen3Nwithoutsettingschanges.
