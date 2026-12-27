# BIOBUZZ field and optical geometry

Use the **Field** tab of the local [assembly explorer](<../Robot Hardware/BIOBUZZ Explorer.html>) alongside [BioBuzz Field.step](<../Robot Hardware/BioBuzz Field.step>). All measurements here describe the supplied CAD snapshot. The team identified the subjects of the four diagrams. V1 references are pinned in [the hardware map](hardware-map.md).

## Reading the field from above

With +Z up, center the origin on the playing surface. In this STEP file +X goes toward the Blue Hive and +Y toward the side labeled Scoring. The Audience panels face −Y. Viewed from the audience, Red is left. The STEP origin and the V1 drive origin differ. V1 uses inches and a nominal field center of (72, 72). For comparing landmarks, start with **(72 + X/25.4, 72 + Y/25.4)** for STEP millimeters. Calibrate against the actual field before using that conversion to drive. The 6 × 6 interlocking tile grid has about 597 mm pitch. The center planes of the transparent side walls are about 1,797 mm from center. A nominal 72-inch half field is 1,828.8 mm.

- **Center structure.** The A-frame has two feet, four legs and a crossbar. A Red and a Blue Hive share the support. Each has an audience cell and a scoring cell on a pivot with bearings, brackets and dampers. The opposing cells have different heights in this pose. The two Hive centerlines are about 648 mm (25.5 in) apart. Inspect one side by isolating its Hive and showing the AprilTag panels and A-frame.
- **Flowers.** The four stacks sit near the perimeter. Their approximate XY centers in mm are (+1728, +594), (+594, −1728), (−1728, −594) and (−594, +1728). Each has four vertical pipes, three named layers, a backstop, support and mounting hardware. Each encloses four modeled Pollen balls at about Z = 36, 109, 182 and 256 mm. The pipes reach about 540 mm and the backstop center is around 572 mm. Check the intended scoop contact surface directly before tuning approach distance.
- **Game pieces.** The export contains 40 Pollen, eight Red Nectar and eight Blue Nectar bodies, including pieces in trays and cells. These are model counts. Use current event instructions for match setup. The diameter difference of 20.32 mm matters for intake clearances and conveyor pitch.

## Limelight and the Hive

[Image 1](<../Robot Hardware/image (1).png>) shows the Limelight looking at the Hive AprilTag zone from two distances. [Image 2](<../Robot Hardware/image (2).png>) locates the rotating camera relative to ground center. Use the optical reference from the drawing for ray calculations. The reference sits **441.327 mm above ground and 15.066 mm behind center** at zero rotation. The center ray is pitched up 45°. The drawn vertical field of view is 42° (24° to 66° above horizontal). V1 assumes horizontal half-angle 27.25°. Rotating the mount changes the heading and the direction of the small optical offset.

The table uses bounding-box centers of the four named **panel bodies** in the supplied pose, rounded to the nearest mm. Individual tag centers can differ. IDs are from V1's ShooterRed and ShooterBlue lookup tables, ordered by their scoring and audience goal coordinates.

| Panel | STEP XYZ (mm) | Height (in) | V1 IDs |
| --- | --- | ---: | --- |
| Red audience | −324, −327, 1262 | 49.67 | 34–37 |
| Red scoring | −324, +289, 905 | 35.65 | 30–33 |
| Blue audience | +324, −289, 905 | 35.65 | 38–41 |
| Blue scoring | +324, +327, 1262 | 49.67 | 42–45 |

V1 uses a fixed tag height of **49.662 in**, a goal height of **59.537 in**, and separate XY points for tags and goals. Its tag Y values are 59.11 and 84.89 in. The goal Y values are 56.223 and 87.777 in. The raised panels agree closely with the tag model. Check Hive state before turning a detection into range. At the same observed elevation a lower target has a smaller vertical rise, so using the high value overestimates horizontal range.

For a level robot and a centered target, horizontal distance from the lens is height difference divided by the tangent of the elevation angle. At 49.662 in, the high reference lies within the vertical fan at roughly **14.4–72.5 in** horizontally from the lens, with the center ray crossing at **32.3 in**. At 35.65 in, the center ray crosses at **18.3 in**. These are ideal geometric intersections. Tag size, tilt, partial occlusion, motion and pipeline detection still matter. V1's HiveTagFix combines pairs of rays and accounts for the rotating camera offset. Check the actual pipeline, IDs, yaw sign, pose age and residuals at known positions on both alliances.

## Two launch geometries

The team identified [image 3](<../Robot Hardware/image (3).png>) as **right Pollen** and [image 4](<../Robot Hardware/image (4).png>) as **left Nectar**, looking forward with the robot. Values below are in mm. The drawings share a 105 mm forward reference. In the STEP assembly the lane centers are at X = +100 and −100 mm respectively. The common 72 mm flywheel diameter matches both modeled Rhino wheels and V1.

| Drawing quantity | Pollen | Nectar |
| --- | ---: | ---: |
| Ball diameter | 71.12 | 91.44 |
| Flywheel center, forward / up | 157.477 / 372.610 | 164.914 / 382.770 |
| First ball center, forward / up | 87.989 / 384.863 | 85.421 / 396.787 |
| Second ball center, forward / up | 99.677 / 413.082 | 98.792 / 429.069 |
| Dashed diameter around wheel | 141.12 | 161.44 |
| Exit angle marks | 55° and 80° | 55.5° and 80.5° |

The dashed diameters are each 2 mm below wheel diameter plus ball diameter, consistent with a modeled 1 mm radial interference. That is a geometry inference. Verify actual compression, slip and release angle separately for each ball. V1's HoodMap uses a common 55–80° software range and opposite servo directions. Preserve the half-degree difference in the Nectar sketch as a calibration question. The barrels are 200 mm apart, so switching lanes from a fixed chassis pose requires an aim correction even at the same goal.

## Ground camera

The C270 looks toward the rear intake. V1 uses a lens position 44 mm right of center, 148.882 mm behind and 312.790 mm up, with 180° yaw, −26.25° pitch and 43.75° diagonal field of view. The pitch is a fitted V1 value. The intake reference is also 44 mm right but 258.590 mm behind and 96.440 mm high. With the rear camera centered on a ball, approach on the **intake side**. Check the horizontal sign by moving a single ball from robot left to robot right. Compare several measured floor distances, then verify detection loss as the roller occludes the ball. Use the intake sensors to confirm passage.

## Ten-mat practice reference, 2026-12-22

The team confirmed the green-check sketch identifies available tiles only. Use TeamCode/src/main/assets/images/biobuzz.png with the full Pedro 144 inch frame. X increases right, Y increases up. The eight complete driving tiles span X 24 to 120 and Y 0 to 48. The two central Hive tiles span X 48 to 96 and Y 48 to 72. Original audience opening coordinates apply. See [Shot Route](../doc/controls/ShotRoute.html). Align the rear intake left edge with X 48 and the rearmost mechanism against Y 0. The shaft R528 is 384 mm wide centered on X 0. The scoop R038 reaches 291.75 mm behind center in the CAD pose. These two projected extents give (55.56, 11.49) at +90 degrees. The roller itself reaches about 283.85 mm back. Check actual deployed contact and use INTAKE_LEFT_IN and WALL_TO_CENTER_IN to adjust if needed.

### Shot Route camera evidence

ShotFrames shares the MJPEG reader with HiveSnapshot (172.29.0.1 port 5800, /stream.mjpg). Each accepted A starts a background reader when SAVE_LIMELIGHT_FRAMES is true. Keep one recent aiming JPEG up to 300 ms before feed and sample through +1200 ms at intervals of at least 75 ms. Times mark Hub receipt relative to first feed loop. Storage reserve is 128 MiB. Check frame count, camera view and motion blur on the first attempt. An empty burst can mean no feed, stream failure or cancellation. A controller grade is still needed.

Use FIRST/ShotRoute/Route-<session>/shot-<attempt>/feed_<delta>ms.jpg with the matching CSV frame_dir. The [pull script](../doc/controls/Get-ShotRoute.ps1) creates a gallery beside the newest local CSV. Compare repeated shots within each lane and approach direction. Forward turret is zero, positive clockwise from above. Pedro chassis angles stay counterclockwise positive.

### Stationary Hub check, 2026-12-22

[Live camera report](../Robot%20Hardware/ShotRoute/CameraCheck-20261222/index.html). Random chassis placement. No drive or mechanism actuation. Limelight pipeline 1 had 70 valid samples at distinct timestamps. IDs 34 and 35 stayed visible throughout, 36 through 40 were intermittent. Capture plus targeting averaged 63.4 ms. JPEG stream about 19 fps. The actual ShotFrames class saved 12 JPEGs from -9 to +1169 ms after a simulated feed signal. No real ball was fired. Do not use this unknown pose to update the CAD camera extrinsics or ballistic tables. Match individual tag IDs between known stops.

Shot Route now offers a Driver Station INIT still image. At feed, ll_age_ms, ll_latency_ms and ll_tags log result staleness, capture plus targeting latency, and ID/tx/ty triples in degrees. Ignore missing or stale bearings. The Hub wall clock was observed near epoch before Driver Station synchronization. ShotLog scans previous route session IDs including frame folders so reboot does not replace previous attempts.

### Paired shots, 2026-12-22

[HiveRange](../doc/HiveRange.html) shows the shared turret candidate region for a chosen heading or one of the two collinear headings at each point. Uses default range tables, accepted lane flags, at most 6 degrees bearing divergence, and +/-105 degrees shared travel. Cross-checked 9,600 poses against ShotPlanner.planForLoad and HiveGuard across both alliances and Hive sides. At Red (59.242,24) or Blue (84.758,24), audience side, +90 deg chassis requires two aims. At 172.6293 or 7.3707 deg chassis both bearings agree, requesting +90 or -90 turret. These are stops 12 and 16. No paired hit rate measured. Shot Route grades one ball at a time.

### Measuring the retracted wall pose

The CAD rear chassis edge at 225.675 mm is 8.885 in behind center. The model only shows the extended intake. Measure the actual retracted pose with [Odometry Push](../doc/controls/Controller-1-OdometryPush.png). Center the chassis on (48, 24) at +90 deg, wait for READY, reset there, then push the retracted robot square to the Y=0 wall with the selected left landmark at X=48. Record which landmark was used. X appends the measured center, heading and offset from (48, 0) in FIRST/OdometryPush.csv. The reference and start marker serve different purposes. Shot Route still uses the deployed offsets and its existing bounds.

## 2026-12-22 Limelight 3A pipeline 1

[Camera test, frames and settings backups](<../Robot Hardware/ShotRoute/CameraCheck-20261222/TagTune/index.html>). The [FIRST manual section 9.9 and Figure 9-15](https://ftc-resources.firstinspires.org/ftc/game/manual/#page=75) specify a 36h11 square 3.25 in across the outer black edges. The [Limelight size field](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags#marker-size) takes mm. Changed fiducial_size from 165.1 to 82.55, exposure from 20000 to 1200 and lcgain from 85 to 20 on AprilTag_1. Kept fiducial_resdiv 2. Saved to the camera and read back. No lens or mount calibration changes.

The original pipeline saw at least one Hive ID in 5/28 distinct samples and all four in 0/28. The final pipeline saw Red audience IDs 34 through 37 together in 120/120 samples with about 69 ms average capture plus processing latency. Outer tag camera-space center separation averaged 339.0 mm against nominal 330.2 mm. This is one stationary indoor check. Independently verify range, mount geometry, tracking in motion and the other panels before using vision for shot correction. The C270 faces the intake floor and showed no tags. Its separate optional AprilTag processor stays off by default.

## Fixed shot station (48,24,90 deg)

At the team-provided Pedro center the original pipeline 1 after tuning saw Red audience 34-37 in 100/100 samples, average outer spacing 332.93 mm. [Reference frame](<../Robot Hardware/ShotRoute/CameraCheck-20261222/Pose-48-24-90/reference.jpg>). Turret orientation unknown during Odometry Push. Do not infer zero from that image. No further exposure change. ShotFrames now records every distinct frame receipt time from -400 to +1800 ms. The rolling pre-feed buffer is capped at 32 frames and 2 MiB. Cancellation can cut the burst short. The Hub test used a software trigger only and saved 53 JPEGs from -390 to +1795 ms under dryrun in the reference folder. Check loaded ball visibility and impact before drawing conclusions.
