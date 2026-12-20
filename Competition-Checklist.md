# RoboRoar 30449 | December 19 competition checklist

Use these as proposed practice gates. Mark the actual results before picking a route. Stop the OpMode before clearing a jam. Keep people outside the shot path and moving mechanisms. Have one person on Driver Station STOP throughout testing.

## First 30 minutes

- [ ] Keep a known working Robot Controller APK, configuration and battery available. Verify the selected Control Hub configuration after installing the candidate.
- [ ] Check belts, loose hubs, servo horns, connectors, battery restraint and wheel fasteners. Confirm the Driver Station reconnects after a complete power cycle.
- [ ] In Odometry Push, verify forward, lateral and heading signs. Check pose after returning to tape marks. A bad pose invalidates shooter tuning.
- [ ] Verify turret center and hood travel before loading. Start with an empty robot for drive testing.

## Autonomous | Match RED Leave or Match BLUE Leave

Controller 1 during INIT only. Left selects audience, right selects scoring. X toggles preload shooting, Y toggles parking, B clears both options. Verify the actual selection on screen. Defaults are audience, leave only. The count assumes four pollen inside the robot. A dry run with an empty robot must have shooting OFF. Clear the simulated preload count in TeleOp before any empty driving test.

- [ ] Mark the actual robot center and heading. Audience RED (56, 12, +90), BLUE (88, 12, +90). Scoring RED (60.2, 131.7, -90), BLUE (83.8, 131.7, -90). Verify the assumed coordinates match the real wall-contact setup.
- [ ] Run LEAVE alone three times. Verify wall clearance at the end, no contact with partner path and no shooter feed. The robot moves roughly 19 inches toward the close shot.
- [ ] Try PARK with shooting off. Confirm the robot overlaps its loading zone without touching the wall at the end, three runs in a row. Reject any path that clips the field or partner.
- [ ] Test preload only after stationary calibration. Verify the intake stays at 0% with the arm stowed, the indexer feeds after spin-up, and the belt stops before leaving the mark. Check counts. Try both options together last.
- [ ] After AUTO STOP, start the matching Hive Drive RED or BLUE within 120 seconds. Check the saved pose and remaining load. Keep the arm clear and confirm it deploys at TeleOp start. Repeat on both alliances.
- [ ] If a route fails, deselect the failing option. A timed-out path stops the routine. A shot timeout ends the firing attempt and can still allow the parking path. Do not rely on a displayed path completion as proof of scoring.

## Match intake and shooting

- [ ] Test four pollen, three alliance nectar, then two of each. Repeat each sequence three times, including consecutive balls. Record actual vs displayed counts after each ball. Check that the first nectar seats independently, the gate returns, the fourth pollen seats and intake stops at four.
- [ ] Confirm the opposing nectar rejection and no fifth pickup. Check correction controls on controller 2. Up adds pollen, right subtracts pollen, down adds nectar, left subtracts nectar, Back clears both after unloading.
- [ ] Field intake X can auto-fire in a valid zone. Test intake outside that zone. Use a clear target area for loaded tests. B requests idle. Standby can rearm after neutral sticks and renewed driving.
- [ ] At each tested close pose, stop and verify target side. Controller 2 A shoots from here. Expect pollen about 2898 RPM, 78 degrees, straight ahead. Nectar about 2907 RPM, 76 degrees, turret -20.7 degrees. Verify actual behavior from the logs and a side video.
- [ ] Start with 10 single shots per lane at the close pose. Aim for at least 9 makes before adding distance. Change one variable per block. Check lateral error before adjusting RPM. A miss after entering the opening is a bounce-out.
- [ ] Repeat three full volleys per load. Compare first shot to last shot. Check all exits, conveyor stop, no uncommanded feed, RPM recovery and first vs last accuracy. An exit does not establish a make.
- [ ] Check loaded driving standby, B cancellation, manual stop, and low-battery behavior with a second match battery. Use only repeatable shot positions tomorrow.

## Flower Intake Test | controller 1

- [ ] Hold RB to deploy, or tap LB only when already extended. Release before the next input. Jog right to lower, left to retract, down to log a position. Verify physical travel. A command on the screen cannot prove the servo moved.
- [ ] X lowers, Y shakes, A runs pollen pickup, B stops. Use one command at a time. Unload and press D-pad up to reset the test count. Verify five clean pickup and retract cycles.
- [ ] If a command changes without motion, stop and check the configured flowerIntake port, cable orientation, servo power and linkage. Do not widen travel blindly. If unreliable, keep it stowed and skip flower routes.

## Record each run

Time | alliance | mode | pose | load P/N | target/actual RPM | hood | turret | exits | makes | miss direction | issue
--- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ---
 | | | | | | | | | | |

## Final sign-off

- [ ] Two match-length runs with the exact selected auto and TeleOp, including one power cycle. Print or photograph the chosen starting setup. Agree on partner routes and who uses the loading zone.
- [ ] Freeze the last passing version, save the logs and record the version installed. Charge batteries, pack tools, spare belts, servo, cables, controllers and backup APK. Leave time for driver rest.
