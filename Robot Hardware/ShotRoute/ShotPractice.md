
### Shot Practice RED | two-controller data collection
See [controls and CSV schema](../doc/controls/controls.md#shot-practice-red). Separate practice mode. Hold G1 RB for the existing TeleOp intake with manual drive. Original intake sensor thresholds, gate, sorting, reversal, beds, motor powers, storage index and manual indexing stay shared. No automatic seek or drive macros. G2 A requests a stationary shot. Dual trial requires a shared calibrated aim, both encoder tolerances and both speed checks. Otherwise sequential. Station 9 nominal center +23.165 degrees is a candidate only. G2 confirms launches and goals per lane with X. Keep confirmed counts distinct from exit estimates and inventory. CSV sessions under FIRST/ShotPractice, plus mechanism logs under FIRST/RoboRoarLogs. Hardware validation pending.## Shot Practice RED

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
