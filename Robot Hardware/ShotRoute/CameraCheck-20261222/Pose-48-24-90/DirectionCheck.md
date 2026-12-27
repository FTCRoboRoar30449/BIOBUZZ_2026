# Fixed station turret test, 22 Dec 2026

The robot center was reported at (48, 24, 90 deg). Use [encoder steps 5-8](../../Check-1797965019281.csv) and [the realigned camera trace](realigned1.jsonl). Earlier images predate Hive realignment. The first zero sample after realignment was -1.450 deg at the start of step 5.

| Step | Command CW | Servo | E3 at 1.5 s | E3 from start | Camera change from start |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 | +15 | 0.4160 | +15.293 | +16.743 | +16.44 |
| 6 | 0 | 0.3905 | -6.108 | -4.658 | -4.71 |
| 7 | -15 | 0.3705 | -22.896 | -21.446 | -20.92 |
| 8 | 0 | 0.3960 | -1.494 | -0.044 | 0.00 |

The camera changes are approximate. Using each visible Red audience tag in camera space (X right, Y down, Z forward), take atan2(X, (Y+Z)/sqrt(2)) at the nominal 45 deg upward mount angle. Subtract the new bearing from its initial bearing and average across matched IDs. Sample windows in seconds since the first receipt were 25-36, 39-42.8, 44-44.6, 46-46.6, 50-56. This checks relative yaw. Optical offset, parallax, lens calibration and physical straight ahead remain unverified.

E3 measured 16.787 deg for the 0.0200 servo difference between steps 5 and 8 and 16.788 deg between 6 and 7. Both give approximately 840 deg per unit. The 0.0055 difference in the two zero pulses explains 4.62 deg at this scale, close to the 4.614 deg E3 difference. The previous 745 scale and direction correction are inappropriate for this small range. Test the fixed station with one stored midpoint 0.39335 and scale 840. This fit is local. Recheck the 15-degree moves and both zero returns unloaded, inspect physical forward, then check the predicted +14.58 and +28.39 deg with empty previews before loaded trials. Other modes keep the previous mapping.
