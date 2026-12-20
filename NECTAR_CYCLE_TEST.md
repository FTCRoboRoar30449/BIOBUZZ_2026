# Nectar Cycle Test

Choose calibration → Nectar Cycle Test. Use Gamepad 1. Start empty with the robot secured, the linkage and rollers clear, and the shot path aimed at a backstop. This test does not aim the turret or set the hood. Stop the OpMode and disconnect power before clearing a jam.

Tap RB for the next page or LB for the previous one. Changing pages ends the current run. B stops all motors and closes the sorting gate. Release the buttons before the next command. Use Driver Station STOP to end the test.

| Page | Test | Look for |
| --- | --- | --- |
| 1 COLOR | Present red, blue and yellow separately. Remove each until both sides say CLEAR. | Live color, L/R distance and RGB, and a retained last pass. One crossing should add one result. |
| 2 GATE | Hold A to open, release to close. Tap X for a timed pulse. Hold Y while presenting nectar for automatic routing. | Verify actual movement at each command. A held ball should trigger one pulse. |
| 3 BED | Hold A to disengage the nectar bed. Release to engage. | Check both endpoints for binding. The bed and sorting gate are different servos. |
| 4 INTAKE | Hold A to run only the intake at cruise. Release to stop. | Check direction with no load. Slowdown applies on page 7. |
| 5 INDEX | Hold A to run the shared belt with the nectar bed engaged and the pollen bed disengaged. | Verify positive travel and changing encoder ticks. |
| 6 SHOOTER | Empty the lane. Hold A for the nectar flywheel only and release to stop. | Compare actual RPM to the target. Wait for the wheel to stop before loading. |
| 7 CYCLE | Clear the entrance and nectar bed. Load defaults to 3. Select 1 or 2 for shorter tests. Tap A and send red or blue balls. Wait for STAGED, gate closed and clear sensors. Check aim and tap Y once to shoot. | Observe gate timing, bed lift, indexing, RPM and discharge. Press B to interrupt. Verify actual exits. |

In CYCLE, either nectar color is accepted regardless of alliance. A pollen or unknown pass ends the run. The bed engages on every recognized nectar, including the first. After the entrance clears and the bed confirms arrival, the bed stays engaged for Bed advance (125 ms by default), then releases between balls. For a two-ball test, wait for Entry | Bed | Goal to show 1 | 1 | 2 and both bed sensors to clear before sending the second ball. The gate opens on entrance recognition. Intake and belt keep running until the entrance clears and either nectar bed sensor reports a new distance below 18 mm. The bed sensors confirm arrival by distance. Both must return to at least 20 mm before the next detection. The 1000 ms pulse applies only on page 2. After the final confirmation the belt advances for 125 ms by default. If stuck, press B immediately. Y is ignored during collection. Spin-up requires 92% of target continuously for 250 ms. Intake and belt then feed for the selected duration. The 15-second collection and 6-second spin-up limits stop a failed run. Timed feed does not confirm that a ball left.

B or timeout stops the motors and preserves both counts and the last confirming sensor distance. A new run, X while idle, or a page change clears both histories. A brief entry count ahead of bed confirmation is normal during travel.

## Nectar-only tuning

Page 7 starts each collection on LIVE Cruise. Tap A and release it. Each D-pad right tap adds 5 percentage points to cruise, and left subtracts 5. Up/down cycles through Cruise, Slow, Slow at, Slow time, Indexer, Bed advance and Reverse. These changes keep the current count and gate state. Cruise also sets intake speed during shot feed. Bed advance applies after confirmation. Changing Slow time does not restart the slowdown timer.

The live menu locks during advance, spin-up and feed. Set load, bed threshold, RPM and feed time before collecting. Both intake speeds have a 5% minimum and slow cannot exceed cruise.

While idle, D-pad up/down selects a row and left/right changes it. X resets pass history while idle except on GATE, where it pulses the servo. Record your settings before leaving the OpMode. They reset on reinitialization and never change match or pollen settings.

| Row | Initial | Step |
| --- | --- | --- |
| Cruise | 80% | 5 points |
| Slow | 20% | 5 points |
| Slow at | 22 mm | 1 mm |
| Slow time | 200 ms | 25 ms |
| Indexer | 100% | 5 points |
| Page 2 pulse | 1000 ms | 50 ms |
| Bed advance | 125 ms | 25 ms |
| Reverse | 20% | 5 points |
| Nectar RPM | 3123 | 50 |
| Feed time | 1700 ms | 50 ms |
| Load | 3 | 1 to 3 balls |
| Bed detect | 18 mm | 1 mm (clear at threshold + 2 mm) |

Repeat the one-ball cycle for each color before trying a larger load. Tune one variable at a time. Note whether the gate opens early enough, the bed catches the ball, and the belt clears the load. The USB log records phase, gate command, sensor classifications, counts and motor power. Read wheel RPM and belt ticks on the Driver Station.

## December 18 profile notes

The December 18 snapshot at 18:56:51 supplied the defaults except for the timed nectar gate, raised from 750 to 1000 ms for both TeleOps, the strategy test, the gate test and page 2. Screen 7 still waits for bed confirmation. The saved load is three balls. The 1700 ms feed still needs a complete physical test.

FTC Dashboard reported 65% cruise, 20% slow, 22 mm trigger, 100 ms slowdown, 80% belt, 20% reverse, 300 ms advance and 0% full hold for the pollen strategy. Match intake starts with pollen settings and switches on an accepted color. Nectar-only feeding uses nectar speeds. Timed nectar-only shots use 1700 ms. Pollen and simultaneous timed shots retain 900 ms. Continuous fire and encoder-based feeds retain their existing completion rules. Simultaneous feeding uses the pollen speeds on shared motors. Match aiming, shooter targets, capacity and timed gate logic are unchanged. The three-ball test goal and bed confirmation apply only to screen 7.

Both diagnostics log settings on changes, every two seconds while running and at stop. Search RoboRoar for "settings pct" to recover them before logs rotate.

## Reverse after intake

During normal staging, loaded wheels continue reversing at 20% for 500 ms from intake completion. The belt advances independently for 125 ms on nectar or 300 ms on pollen. These times overlap. A stop, fault or forward shot takes priority. Match pre-spin, manual indexing and rejection retain priority. On the pollen strategy test, A to stage also starts the timer. B stops immediately.

Verify with an empty firing area. On screen 7, set Load to 1, intake a single nectar ball and let the robot stage. The intake should stop, the belt should stop next, and the reverse command should end at 500 ms. Repeat with a full pollen load in the strategy test. Then check that B cancels reverse immediately. Wheel inertia can make physical motion outlast the power command.
