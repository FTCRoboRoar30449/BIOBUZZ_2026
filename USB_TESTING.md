# Control Hub USB testing

## Flower Intake Test

Choose Flower Intake Test under calibration. Secure the robot, clear the linkage and start with an empty path. This stationary test never commands the drive or spins up a shooter. Use Gamepad 1 and release all buttons between steps.

1. Press START. If the arm is stowed, hold RB through the 600 ms deployment and 250 ms settling delay, then release. If the arm is already fully extended, tap LB instead. Check the arm visually. The code has no arm position feedback.
2. Hold X to lower the scoop to 0.310. Release to raise it to 0.435. Check both endpoints for binding.
3. Hold Y to alternate between 0.310 and 0.360 every 250 ms. Release to return to 0.435.
4. Hold A for yellow pollen only. This adds intake at 90%, a slowdown to 20% at 22 mm for 100 ms, and the belt at 80%. The test stops at four completed crossings, including unknowns. Release A to stop earlier. After unloading, tap D-pad up to clear counts.
5. B cancels and locks until release. Use Driver Station STOP to finish. Disconnect power before clearing jams.

After arming in Flower Intake Test, tap D-pad right to increase or left to decrease the command by 0.005 per press. Hold for 400 ms to start repeating every 150 ms. Release to hold the selected command. Manual adjustment can go beyond both pickup and rest positions. Stop before binding. Press D-pad down to mark the current command in the log and on screen. Marks do not change calibration. B returns to rest. The servo command is not a measurement of physical angle.

In Hive Drive RED and BLUE, hold Controller 1 X after deployment to shake the scoop. Release X to raise it to 0.435. Check the scoop command on the Belt telemetry line.

## Run history

Both TeleOps and the Flower Intake, Nectar Cycle, Nectar Gate, Intake LR Sensor and Intake Indexer Strategy tests record runs under `/sdcard/FIRST/RoboRoarLogs`. Use these PowerShell commands from the repository.

| Command | Result |
| --- | --- |
| `./Hub.ps1 Logs` | List saved runs, newest first. |
| `./Hub.ps1 Pull` | Copy the newest run, export CSV and a timeline, and print a summary. With no saved runs, try the rolling RoboRoar buffer. |
| `./Hub.ps1 Pull -Count 5` | Retrieve up to five recent runs in one timestamped folder. |
| `./Hub.ps1 Pull -LogFile NAME` | Select an exact filename returned by Logs. |
| `./Hub.ps1 Summary -LogFile PATH` | Analyze a previously copied log offline. |

Stop the test before pulling for a complete run. The local hub-logs folder is ignored by Git. Raw records start with milliseconds since initialization. Older logcat captures use Hub clock time. Blank CSV cells mean the field was not sampled on that record. Check the raw file for settings and diagnostic fields. The last STOP line reports queue drops. Missing STOP can indicate a partial capture. LIMIT indicates the file reached the size limit. The background writer flushes about every half second, keeps 24 run files at up to 4 MiB each and skips recording when free space is under 32 MiB. Look for RoboRoar warnings in logcat on storage failures.

Compare BUTTON events with state, gate and SCOOP commands. For shots, compare actual and target RPM (pollen/nectar), feed state and note. Bed and servo commands indicate requested positions only. The entrance count, bed arrival and feed command are separate observations. None confirms a physical shot.

Power the Control Hub, connect USB-C and open PowerShell in this project. The helper uses Android Studio's ADB server on 127.0.0.1 port 5037. It selects the physical USB device even with an emulator running.

1. Run `.\Hub.ps1 Status` to verify the Hub, serial and most recent OpMode event.
2. Run `.\Hub.ps1 Read` for recent events or `.\Hub.ps1 Follow` for live RoboRoar logs. Ctrl+C stops the viewer. The Hub's log buffer is finite.
3. Run `.\Hub.ps1 Build` with the team's local debug key and Android SDK installed. Review the build result.
4. Stop the OpMode on the Driver Station and keep it stopped. Deploying replaces and restarts Robot Controller. Use `.\Hub.ps1 Deploy -Serial <serial> -Apk <path-to-debug-apk>` with the values from steps 1 and 3. The helper checks recent stop events and refuses unknown state. A log check cannot lock out a new start by a driver.
5. Wait for the Driver Station to reconnect. Select the desired OpMode again. The helper never starts an OpMode.

For a first check, clear the gate linkage, select **Nectar Gate Test** and press START. Tap A once, then B. Read the logs for GateManual open and closed. Y enables automatic detection for a separate red or blue ball test. OPEN reports the command sent to the sorting servo, not measured travel. Watch the mechanism to confirm motion.

Strategy, Nectar Gate Test and the match mechanism log changes plus periodic samples with tag `RoboRoar`. P and N are software counts. L/R are distance-gated classifications. The combined strategy test records entrance history, while match counts also track departures. The separate Intake LR Sensor Test retains its existing Driver Station display.
