# RoboRoar 30449 | Close Park

Select the exact name below in the **Close Park** group on Driver Station. Coordinates are robot centers in inches, measured from the lower-left corner with the audience at the bottom. A heading of +90° faces increasing Y. A heading of −90° faces decreasing Y.

| Driver Station name | Start | Heading | Pollen shot | Clear | Park |
|---|---|---:|---|---|---|
| RED 1 Audience close park | (56.24, 9.09) | +90° | (55.30, 34.22) | (21.27, 34.36) | (12, 100) |
| BLUE 1 Scoring close park | (87.76, 134.91) | −90° | (88.70, 109.78) | (122.73, 109.64) | (132, 44) |
| RED 2 Scoring close park | (61.33, 131.69) | −90° | (63.18, 109.78) | Direct | (11, 115) |
| BLUE 2 Audience close park | (82.67, 12.31) | +90° | (80.82, 34.22) | Direct | (133, 29) |

Route 1 comes from `red_A_Shoot_PreL_Park_field.pp (1).json`. Route 2 comes from `auto_r1_s_g_p.pp.json`. Both use a straight approach to the close mark. The second file's two movement headings determine its start heading. Blue rotates Red 180° about (72, 72). The Blue audience, Red scoring and Blue scoring shot marks are calculated from the Red audience calibration. Confirm them on the field.

### Test on the field

1. Set up the robot empty. Confirm the start pose, heading and clear route. During INIT press **G1 B** and verify **DRY RUN**. Wait for Pinpoint to be ready. START drives the path without deployment or shooting. The selection resets each time the OpMode initializes.
2. For the uploaded 18 × 18 inch chassis, both Route 1 starts leave about 0.09 inches at the wall. Blue 2 has about 0.62 inches of extra square clearance by the audience flower. Both are below the file's 1-inch margin. Check the actual bumper and mechanism overhangs before driving. Test the route empty before loading.
3. For shooting, preload four pollen and no nectar. During INIT **G1 X** selects shooting, which is also the default. Verify the RPM, hood and side on the screen before START. Keep the shot path clear. Use Driver Station STOP to interrupt a run.
4. Check that the robot settles at the mark and stays there through the timed feed. Check actual exits, remaining inventory and final park position. Path completion does not confirm scoring.

### Audience direction check

Read X from the audience looking toward the hives. Right increases X. During a dry run, compare the displayed X movement with the planned change for the current leg. The controller measures movement using Pinpoint, so also check the actual direction against the floor.

| Routine | Approach X | After the shot |
|---|---:|---|
| RED 1 | −0.94 in | Left 34.03 in to clear, then another 9.27 in left to park |
| BLUE 2 | −1.85 in | Right 52.18 in to park |

The audience routes abort if Pinpoint reports more than 2 inches of travel opposite the commanded strafe. On the nearly straight approach, the same limit applies outside the interval between the starting X and the shot X. If the physical direction disagrees with the display, stop the run. In Odometry Push at +90°, pushing the robot right should increase X.

### What the robot runs

The .pp.json files describe path geometry. The Android robot code controls the arm, shot and feed timing. Editing a path in the visualizer does not update the installed application.

The four OpModes use `CloseParkAuto.java` and the `POLLEN_CLOSE` row in `TeamCode/src/main/assets/HiveShots.csv`. Current settings are **2,952 RPM, 62.3° hood, 0° turret**. The shot requires the robot within 1.25 inches and 3° of the mark, stationary with the arm deployed. The indexer backs up briefly and waits for the wheel to reach at least 95% of target for 120 ms before feeding. The feed uses 900 ms of forward belt time. A wrong-side detection skips the shot. A 5-second shot timeout stops the shot before the parking leg. A drive timeout or lost position aborts the run.

During the forward feed, the four Close Park routines command 100% intake assist. The intake pauses with the belt when RPM falls. Hive Drive retains 90% intake assist.

The original `Match RED Leave` and `Match BLUE Leave` modes remain separate. Select the numbered routines for these paths.
