# Hive Drive RED and Hive Drive BLUE

Select the correct alliance under Match. **G1 A drives and fires both lanes.** For manual shooting, G2 selects one lane at a time. Neither mode requires a positive inventory count. Keep the route, moving mechanisms and shot path clear, even when telemetry says 0/0.

## Match controls

| Controller | Input | Action |
|---|---|---|
| G1 | Left stick / right stick horizontal | Field drive / turn. Blue rotates both left-stick axes 180° relative to Red. Turning is the same on both alliances. Translation reaches full command at 80% stick travel. LT has no effect on driving or turning. |
| G1 | Hold X / release | Shake flower scoop between 0.310 and 0.360 every 250 ms / raise to 0.435 |
| G1 | Tap A with sticks centered | Drive to the close mark, shoot pollen, pivot for nectar, shoot nectar and recenter |
| G1 RB or G2 X | Tap either | Toggle the same field intake. Either person can stop it. |
| G1 or G2 | B | Cancel the active operation and stop mechanisms. Drive stops while held. |
| G2 | LB / RB | One manual pollen / nectar index |
| G2 | Left stick click | Stop collection or shooting, drop both beds for 2 seconds and restore them. Tap intake again to restart. |
| G2 | Tap Y | Shoot close pollen immediately after spin-up. No D-pad needed. |
| G2 | Hold D-pad Up, then tap Y | Shoot far pollen |
| G2 | A + D-pad Down / Up | Shoot nectar close / far |

## G1 automatic shot

1. For a standalone start, place the **robot center** at the start shown in INIT, facing +Y. A fresh same-alliance autonomous handoff uses the saved pose instead. Verify that the displayed pose matches the floor. This routine uses Pinpoint odometry and has no camera correction or obstacle detection.
2. After the arm deploys, release both drive sticks and tap G1 A. The robot stops intake and follows a straight path to the shared close point. Start in the first two audience rows (0 < Y <= 48 inches). Check the route first. The robot will drive and shoot even with no balls detected.
3. The robot must finish its drive within 1.25 inches and 3 degrees of the target, then stay steady for 250 ms. It cancels after 6.5 seconds if it cannot settle. The chassis stays at the same point for both timed feeds.
4. Pollen runs first at **2952 RPM, 62.3 degree hood, 0 degree pivot**. Next, nectar runs at **3083 RPM, 70 degree hood, -21.8 degree pivot**. The turret returns to zero afterward. These are starting defaults. INIT adjustments to the two close presets also apply here. Each feed waits for the pivot settle timer and wheel speed.
5. Either B, a driver stick override or G2 jam clear cancels the sequence. Lost position, drift off the mark or a failed first feed also cancels the remaining shot. A request during an active cycle is not queued.

| Alliance | Standalone start (inches) | G1 A target (inches) | Heading |
|---|---|---|---|
| Red | (56, 12) | (55.30, 34.22) | 90 deg |
| Blue | (88, 12) | (80.82, 34.22) | 90 deg |

The Red point and angle commands come from the two 22-inch rows in CEllShot.pdf. Blue shifts the same setup by the 25.516-inch separation between hive centers. It still needs a field test. Test with an empty robot first and verify B cancels the approach. Then verify the stop point and the pivot before testing with balls.

## G2 manual shots

Wait for the arm to deploy after START. **Tap Y alone for close pollen.** Each press starts one timed shot, even at 0/0 inventory and without a position fix. Holding Y does not repeat it. For far pollen, hold Up before tapping Y. Pressing Up after Y cannot change a shot already in progress. Down plus Y still works for close pollen.

For nectar, use A with Down for close or Up for far in either order. Release the D-pad between combinations.

Look for **G2 shot accepted**. The Shooter line shows current RPM, target RPM and the minimum RPM for feeding. You can release both buttons while the wheel spins up. B cancels the shot immediately.

Release Y before START and after a cancel. New requests during a shot are ignored. Pressing A and Y together, A alone, either trigger, Left, Right or a diagonal cannot start a shot. The Translation line shows stick travel, translation command and odometry speed in inches per second.

### Straight shot marks

Measure horizontally from the floor projection of the target center to the **robot center**, along the direction of the shot. Face straight ahead. Set the close mark at 22 inches and back up **4.5 inches** to reach the far mark at 26.5 inches. Both marks are on the same tile in the field model.

| G2 input | Shot | Distance | RPM | Hood | Pivot | Audience field Y |
|---|---|---:|---:|---:|---:|---:|
| Y | Pollen close | 22 in | 2952 | 62.3 deg | 0 deg | 34.22 in |
| Hold Up, tap Y | Pollen far | 26.5 in | 2962 | 58.1 deg | 0 deg | 29.72 in |
| A + Down | Nectar close | 22 in | 3083 | 70 deg | 0 deg | 34.22 in |
| A + Up | Nectar far | 26.5 in | 3383 | 77 deg | 0 deg | 29.72 in |

For an audience-side hive at Y = 56.223 in, face +Y (90 deg). The two barrels sit about **7.87 inches apart**. When switching from pollen to nectar, strafe right by that amount without turning. Check the selected barrel against the center of the hive. Suggested robot-center X positions from the field model follow.

| Alliance | Pollen X | Nectar X |
|---|---:|---:|
| Red | 55.30 in | 63.18 in |
| Blue | 80.82 in | 88.70 in |

These lane-specific coordinates apply to G2 manual shooting. G1 A uses one shared position and pivots for nectar instead of strafing between shots.

## Autonomous pollen shots

**RED 2 Scoring close park** and **BLUE 2 Audience close park** wait for 200 ms of steady arrival, stop the drive, then hold still for another 500 ms before spinning up. Movement restarts the extra pause. Adjust `SHORT_PATH_SHOT_DELAY_MS` in `CloseParkAuto.java` to tune it. Route 1 and parking keep their original timing.

All Red and Blue shooting paths read the same POLLEN_CLOSE row as G2 Y. Shots use the forward pollen barrel with the same RPM, hood, reverse pulse, speed check and timed indexer feed. Match Leave still requires X in INIT to enable shooting. Dry runs stay dry.

**The intake stays at 0% throughout autonomous.** The arm stays stowed, including during shooting. The indexer feeds preloaded pollen at 100% once the wheel reaches speed. Garden and flower paths still drive their routes but cannot collect with the intake. Hive Drive deploys the arm at TeleOp start and retains 90% intake assist when feeding.

| Alliance | Audience shot center (in), +90° | Scoring shot center (in), −90° |
|---|---|---|
| Red | (55.30, 34.22) | (63.18, 109.78) |
| Blue | (80.82, 34.22) | (88.70, 109.78) |

Run `python tools/simulate_auto.py` with a JDK to check route decisions. The simulation assumes arrival at each waypoint and cannot verify physical drive direction, speed or accuracy.

## Calibration and testing

Both Hive Drive OpModes read [HiveShots.csv](TeamCode/src/main/assets/HiveShots.csv) at INIT. Pollen close uses the updated magazine calibration. The other three presets retain the RPM and hood values from CEllShot.pdf. The original nectar shots used -21.8 degrees at 22 inches and -7.8 degrees at 26.5 inches. G1 A uses the close rows' pose and auto pivot columns. Retest both manual nectar shots at zero pivot. If the file is missing or invalid, Hive Drive displays a warning and disables shots while leaving driving and intake available.

To check pollen close in **Robot Setup → CELLSHOT**, select stand **0 (R18)**, ball **0 (POLLEN)** and mode **1 (MAGAZINE)** at the default 90 degree heading. R18 places the robot center 22 inches from the hive. Check for **POLLEN CLOSE** and the values in the table. Manual adjustments take priority. Single mode and custom poses keep their own settings.

1. Clear the arm and shot path. In INIT, use the same G2 controls to select a preset. Tap G2 LB/RB to subtract/add 50 RPM. Push the G2 left stick up/down and center it for each 0.5 degree hood adjustment. INIT does not fire. The screen shows the selection.
2. Press START and wait for deployment. Test empty first. Check the scoop and the intake toggle. Try one shot and cancel it with B. Verify the belt stops and the shooter target goes to zero.
3. Test one pollen ball at 22 inches. Check the selected wheel, bed and hood. Record actual RPM, hood command, distance, lane and miss direction. Repeat at 26.5 inches. Line up the nectar barrel and repeat both tests. Change only one setting per trial.
4. Adjustments apply only to this run. Each preset is logged at START. For permanent changes, edit HiveShots.csv and rebuild the app. Run tools/simulate_hive.py with JAVA_HOME pointing to a JDK to repeat the software checks.

Each shot stops collection, spins the selected wheel and backs its belt at 25% for up to 180 ms or 65 ticks. After a 150 ms brake interval, the wheel must hold at least 95% of target for 120 ms before the belt runs forward at 100%. Intake assists at 90%. A speed dip pauses feed. Forward time is 900 ms for pollen or 1700 ms for nectar, even with zero count. A timed feed cannot confirm a ball exited. If a wheel stays below speed, the initial spin-up times out after 9 seconds. B cancels at any point. Watch actual versus target RPM before increasing the target.
