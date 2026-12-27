
### Red Main | Nine-position calibration
Keep the original 14 IDs and fixed drive-off mode. Main now opens on station 5. Use 1–4 already sampled, then 5, 7, 9, 11, 14. Main now recalls saved settings at stations 3 and 4. Station 3 has large residuals in both bearings. Recheck center and heading before generalizing them. Future presets use planner geometry plus differences between measured commands and the planner at stations 1, 2 and 4, interpolated by X with clamped endpoints. At 1 the Pollen reference is the earlier logged 3035 RPM run, not the unverified 3245 preset. Voltage is recorded at start, feed and minimum without compensation. Estimates require field checks. Log repeated attempts and hits at identical settings for both lanes before using them to measure accuracy.
| ID | Center | Pollen RPM / hood / turret | Nectar RPM / hood / turret |
|---|---|---|---|
|5|84,19|3175 / 65 / -40.93|3165 / 71 / -32.12|
|7|60,19|3060 / 68 / -8.08|3210 / 69 / -2.93|
|9|42,19|3095 / 68 / +21.90|3275 / 68 / +24.42|
|11|54,29|2975 / 72.5 / +3.23|3135 / 73.5 / +13.37|
|14|84,29|3105 / 68 / -51.18|3080 / 74 / -41.98|
### Driver-confirmed outcomes through station 9
Driver reports 100% hits for all settings selected and saved to date for Pollen and Nectar (stations 1, 2, 3, 4, 5, 7, 9). Use these as successful calibration points. This observation applies to saved settings only. It does not establish the number launched, a repeatability rate across all attempts or the accuracy of predictions at untested locations. Controller result and volley_hits remain as recorded. See Station-5-7-9-saved-minus-estimated.csv. Across six lane/station comparisons, mean absolute differences from the prior estimates were 40.83 RPM, 1.58 degrees hood and 3.335 degrees turret. Station 5 alone needed 8 and 12 degrees of turret correction.
