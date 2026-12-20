# Intake and Indexer Strategy Test

## Check the sorting gate first

Use **Nectar Gate Test** under calibration. This maps the gatePollen servo and two intake sensors only. Clear the linkage before INIT. This gate is distinct from the two bed lift servos.

1. START, then tap Gamepad 1 A once. Watch the gate move from 0.3100 to 0.5267 and back after 750 ms. B closes the gate and returns to manual. D-pad left/right adjusts the hold time in 50 ms steps. Try 1000 ms for easier observation.
2. Tap Y to enable automatic mode. Present a red or blue ball inside 18 mm. Expect one opening. Remove it until both sensors read CLEAR before the next pass. Yellow alone should leave the gate shut. The test accepts both nectar colors. Match intake only accepts alliance nectar with capacity remaining.
3. OPEN is a commanded position, not physical feedback. If the pulse counter increases without motion, stop and disconnect power before checking wiring, configuration, horn and linkage. The code labels gatePollen as C5. Verify the configured port on your robot.
4. If manual works but auto fails, record Verified L/R, Gate L/R, Closest L/R and pass order. A live color outside the entry distance cannot open the gate. Intake LR Sensor Test by itself never commands the servo.

## Quick start

Select **Intake Indexer Strategy Test** for the combined mechanism. **Intake LR Sensor Test** is still intake-only and uses hold-to-run A.

Strategy v3 starts automatically with 25 ms proximity and color periods. No profile selection is needed. Check Verified L/R and CLEAR / CLEAR during INIT. Press START then tap A once. Feed four pollen balls, then repeat with a mix of pollen and alliance nectar. Watch the bed rise on the fourth entry. The fourth exit starts the final 300 ms indexer run. Unknown colors count toward the four distance passes. If four balls have gone in but the robot keeps collecting, press B.

Tap Y to stop collecting, raise the bed and spool up from any idle or intake state. Tap A to switch back to intake once both wheels slow below 150 RPM. Pressing A and Y together stops the mechanisms until both buttons are released and a new command is given. B stops everything. After unloading, use X while stopped to reset counts. Starting a new intake after feeding or at four completed passes automatically resets the count.

## Gamepad 1 tuning

During INIT or operation, tap up/down to select a row and left/right to decrease/increase it. Changes are live. X clears counts only.

| Setting | Initial | Step |
| --- | --- | --- |
| Cruise | 65% | 5 points |
| Slow | 20% | 5 points |
| Slow time | 100 ms | 25 ms |
| Slow at | 22 mm | 1 mm |
| Indexer | 80% | 5 points |
| Bed advance | 300 ms | 25 ms |
| Reverse | 20% | 5 points |
| 4-ball hold | 0% | 5 points |
| Nectar gate | 750 ms | 50 ms |

The first reading at or below Slow at starts the timer. At zero ms the intake stays slow until clear. Both sensors must clear 24 mm and exceed the trigger distance to rearm. Keep Slow at below both empty-ramp readings. The counting threshold remains 18 mm.

## Goal

Check whether the intake L/R sensors can classify and count pollen and nectar at entry, the conveyor can continuously stage the balls with the shooter wheels reversed, and a forward shooter transition can feed the staged balls after all loaded wheels reach speed.

The diagnostic and match controller share defaults and the slowdown timer. The Nectar gate row shares MechController.pollenGateTimer with match intake and CELLSHOT during this app session. Other D-pad changes are diagnostic only. Match intake keeps its alliance rules, three-nectar limit, four-ball total, and existing unknown-color fallback. Shooting, rejection and manual indexing take priority over automatic staging. The diagnostic counts all crossings. It reads only `sensorIntakeL` and `sensorIntakeR`; it does not use the four bed sensors to decide when to index or shoot.

## Controls

| Control | Action |
| --- | --- |
| A | Start adaptive intake with the bed down or tap again to stage early |
| Y | Pause the indexer during spin-up. Use the 4-ball hold setting (default 0%) after four passes, otherwise 0%. Once all loaded wheels are ready, run intake at cruise and indexer at its selected power until B stops them or A switches modes. |
| B | Stop every motor immediately |
| X | Clear counts while stopped |

The bed rises when the fourth pass starts or when shooting is requested. Press B after the last shot to stop feeding.

## Before enabling the OpMode

- Put the robot on blocks or secure it so wheels and the conveyor can turn without contacting people or objects.
- Keep hands, hair, wires, and loose clothing clear of the intake, conveyor, and flywheels.
- Check that the battery is secured and the robot is on the correct configuration.
- Start with the settings above and change one value per run.
- Shooter RPM defaults are pollen 3813 and nectar 3123, copied from `ShooterCalibration`; these are starting targets and can be adjusted in FTC Dashboard. For an intake-only run, set both RPM targets to zero so Y cannot start the shooting sequence.
- Both tests use IntakeIndexerDiagnostic.DISTANCE_ENTER_MM (18 mm) and DISTANCE_CLEAR_MM (24 mm). Confirm CLEAR / CLEAR on the empty ramp before testing. The raw color can still show POLLEN on a yellow background.
- Keep a driver at the stop control. B and the Driver Station stop button should be immediately reachable.

## Test sequence

### 1. Sensor baseline and single-ball counts

1. Select `Intake Indexer Strategy Test` and initialize without pressing A.
2. Observe the L/R distances and types with the intake empty. They should read far/none, and all three counts should remain zero.
3. Set intake/indexer power low for this sensor test. Press A, then pass one ball slowly through the intake L/R sensors and fully clear both sensors before passing the next ball.
4. Look for NEAR on either side, then CLEAR on both sides. One completed pass should add one exit.
5. Pass one ball so both sensors see it at the same time, then another that hands off from L to R. Each complete pass must add exactly one count, not two.
6. Repeat each type five times in separate loads, emptying and resetting between loads. Record the expected type, observed count and unknown count.
7. Feed two same-color balls back-to-back at low power, then repeat at normal power. Compare pair exits with the classified total and unknown count.

| Ball type | Passes | Count delta | Unclassified delta | Duplicate/miss | Notes |
| --- | ---: | ---: | ---: | --- | --- |
| Pollen/yellow | 5 |  |  |  |  |
| Nectar red | 5 |  |  |  |  |
| Nectar blue | 5 |  |  |  |  |

If entries stay at zero, compare the closest reading with the entry threshold. If exits stay at zero, check which side remains NEAR or BETWEEN on the empty ramp. Set the exit threshold below both empty readings and above the entry threshold. Ties and missing colors count as unknown. Balls with no visible gap may merge.

### 2. Fourth-ball bed lift

1. Clear counts with X while stopped. Verify both bed gates show ENGAGED.
2. Press A. Verify the pollen bed shows DISENGAGED while the intake and indexer run.
3. Feed three yellow balls. Verify three exits, bed DOWN, and a return to cruise between balls.
4. As the fourth enters below 18 mm, check for FOURTH and bed UP. After both sensors clear, verify the selected hold power through the final belt advance (300 ms by default) and while STAGED.
5. From Cruise, tap D-pad Up twice to select 4-ball hold (8/9). Adjust with Left/Right in 5% steps from 0% to 100%. Verify intake power changes live while STAGED. Confirm Y is now available for shooter spin-up. Press B if the mechanism does not transition as expected.
6. Compare pollen plus nectar plus unknown against four exits. X clears history while stopped.

### 3. Motor direction and staging

1. Set RPM targets to zero for the intake-only direction check. Press A with no balls and verify the pollen bed disengages, the intake pulls inward, the conveyor moves in the intended upward direction, and both shooters stay stopped. After a classified pass, only the loaded lane should reverse at 20%.
2. Stop with B if any motor moves the wrong way. Do not test with balls until directions are confirmed.
3. Feed one ball at a time. Check that the type count increments once, the conveyor encoder changes steadily, and the ball travels toward the intended top staging area.
4. Repeat with one pollen and one nectar ball. Check that both can be staged without the gates shifting unexpectedly.
5. Test a small mixed load up to the normal capacity. Watch and listen for ball compression, slipping, stalled motion, or the shooter and conveyor fighting each other.
6. Press A again to finish intake early. Verify the intake, conveyor, and reverse shooter stop and the pollen bed reengages. Press B to stop/reset the test, then X while stopped to verify the counters reset.

### 4. Shooter spin-up and feed

The OpMode starts with shooter targets of 3813 RPM for pollen and 3123 RPM for nectar, matching the current `ShooterCalibration` defaults. Confirm the targets on the secured robot and tune them in FTC Dashboard if ball flight requires it.

1. Stage one ball of a known type using A, then press A again to finish intake and reengage the pollen bed.
2. Confirm or adjust both target RPM values in FTC Dashboard. Y requires a classified ball and valid RPM targets for loaded lanes only. Test pollen alone, nectar alone and a mixed load.
3. Press Y. Confirm intake uses the selected hold power with four passes or 0% with fewer, the conveyor pauses, and only loaded wheels spin toward their targets.
4. Confirm the conveyor stays stopped until all loaded shooters meet the configured ready fraction for the dwell time.
5. Confirm FEED shows 65% intake and 80% indexer at default settings. Check that both move forward and the staged ball exits cleanly.
6. Repeat with the other ball type and then a mixed pair. Record shot order, any jam, wheel speed at release, and whether the ball count matched the number that entered.
7. Press B immediately after the last ball exits. This test has no empty-magazine sensor, so it will keep feeding until stopped.

### 5. Stop and recovery

1. Press B during collect, during spin-up, and during feed in separate runs.
2. In each run, verify the intake, conveyor, and both shooters stop promptly.
3. Use the Driver Station stop button if B does not stop the motors.
4. Do not clear a jam by reaching into a mechanism while the OpMode is active. Stop the OpMode and disconnect power first.

## Record for each run

- Robot battery voltage and the power/RPM dashboard values.
- Ball sequence, count deltas, unclassified-pass delta, and sensor clear readings after every ball.
- Encoder ticks at start and end of each staging/feed run.
- Shooter RPM before feed and at each ball release.
- Slow-motion video showing the intake, top staging area, shooter, and operator controls if possible.
- Any missed/duplicate classification, ball bounce-back, jam, or unusual sound.

## What this test can establish

- Whether intake L/R color and distance readings classify and count single-ball passes reliably, including overlap and L/R handoff.
- Whether the bed rises on the fourth entry and indexing finishes after the fourth exit.
- Whether continuous low-speed indexing with reverse shooter motion stages balls without binding.
- Whether the shooter transition reaches its target before feed begins, and whether feeding clears the staged load.

Counts are completed entrance passes, not proof that a ball reached or stayed in the magazine. The L/R sensors are the only sensors used for this count; no bed or exit sensor verifies storage or a successful shot. Balls packed so tightly that both sensors never clear may register as one pass, so record spacing and `Unclassified passes` during the test. The feed sequence ends manually with B.
