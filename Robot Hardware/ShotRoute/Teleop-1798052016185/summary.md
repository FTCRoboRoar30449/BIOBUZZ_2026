# TeleopMech RED | 23 December 2026 | 1798052016185

Saved both original Hub files and 144 HIVE_TRACE samples in trace.csv. The 92.119 s session ended with zero reported drops. Two pulls of the mechanism log matched.

The initial reported pose was the default Match (56, 12, 90 degrees). G2 A at 59.638 s requested a shot with inventory 2 pollen and 1 nectar. At plan start the pose was (74.34, 10.61, 99.55 degrees), outside RedShotMap coverage. This was a base-model shot. Do not use as a calibration anchor.

- First feed at 63.826 s, 4.188 s after A. Pollen target 3128 RPM, actual 3000 RPM, hood 68 degrees. Nectar did not spin up for feed.
- First feed command -14.43 degrees, encoder -19.38 degrees. Base mode reported settled despite roughly 5 degrees of error. Last feed sample error -6.10 degrees.
- Conveyor commanded +1.0 at first and last feeding samples. Encoder 15819 to 26298 (+10479 ticks). Six feed starts, with speed waits. These are not confirmed launches. Minimum sampled pollen speed after feed began was 2786 RPM.
- Voltage at plan start 11.571 V, first feed 11.077 V, minimum 10.326 V.
- Plan ended at 71.700 s. No counted exits, inventory still 2/1. Driver confirmed two launches, one score and one bottom-rim miss. Both are attributed to pollen because only its wheel spun up. The exit counter missed both. Nectar outcome unknown. Motor rotation does not establish bed engagement or ball transfer.

Next check a single pollen at Station 1 (48,24,90), with the physical center and INIT selection matched. Observe ball transfer externally and compare to exit detection. If nothing moves despite encoder travel, inspect the drive coupling and pollen bed with power off.


### RED pollen trial 1798052016185
Driver confirmed two launches, one score and one bottom-rim miss. Both are attributed to pollen because only its wheel spun up. The exit counter missed both. Nectar outcome unknown.
Local trial only. At (74.36, 10.65, 99.75 degrees), increase pollen from 3128.22 to 3143.22 RPM. The adjustment fades to zero at 3 inches or 6 degrees from this pose. Hood, turret, controls and the seven reference positions are unchanged. Retest before treating this as a successful setting. No deployment.
