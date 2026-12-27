# BIOBUZZ 2026 · Robot walkthrough

[Open the standalone 3D explorer](<../Robot Hardware/BIOBUZZ Explorer.html>) · [Wiring and sensor map](hardware-map.md) · [Field and optical geometry](field-and-vision.md)

The team confirmed the installed mechanical arrangement follows [Robot.step](<../Robot Hardware/Robot.step>) and V1 is the wiring reference. Assume the hardware works as intended for planning. This record is based on the supplied assemblies, drawings, team explanations and V1 source. Physical verification is pending. Discuss V2 behavior one subsystem at a time. Apply the game manual when deciding starts, legal configurations and strategy.

## Which way is forward?

Use **Top** in the viewer. The two launchers are at the front (+Y) and the pickup rollers extend out the back (−Y). Looking forward from behind the robot, +X is right, −X is left and +Z is up. The smaller **Pollen** lane is on the right. The larger **Nectar** lane is on the left. These physical sides stay fixed on both alliances. The default 3D view looks in from the rear right.

| Landmark | Approximate geometry from the robot STEP, mm |
| --- | --- |
| Outer side plates | X = ±205, ends at Y = ±225.7. Inner plates near X = ±146 |
| Overall hardware envelope in this pose | X −214.2 to +214.2, Y −291.7 to +225.7, Z −0.5 to +453.0. About 428 × 517 × 453 including number holders, extended pickup and camera |
| Drive wheel centers | X = ±173.7, Y = ±173.7, Z = 52. About 347.4 mm between wheel centers in either direction |
| Rear pickup shaft | Across X at Y = −258.6, Z = 96.4. Upper roller near Y = −165.4, Z = 138 |
| Shooter axes at neutral | X = +100 for Pollen and −100 for Nectar, both at Y = +105 |
| High point | Limelight housing. Use image 2 for the optical reference |

The envelope excludes the modeled balls. The Flower scoop projects beyond the chassis in this export. The dimensions describe this pose only. Fit and starting-size checks need the actual stowed pose.

## Follow a ball

The team confirmed the mechanism processes **one ball at a time**. A single intake serves both holders. Intake color sensing determines the flap position, routing the ball toward the corresponding holder. The chosen side then feeds its own shooter. The CAD places many example balls simultaneously, including overlapping alternatives. They illustrate motion and clearances.

1. **Pickup.** The C270 sits above the rear opening and looks down toward the roller. The extended roller and the inner cross shaft sit on either side of the ramp entrance. Look for the side links, green scoop on the right, winch pulley and guide rollers. The intake motor drives pickup. The Flower servo changes the scoop position. The exact cord routing is difficult to reconstruct from the export.
2. **Detection and routing.** The incoming ball is offset about 44 mm to robot right. The two intake sensors flank that line. The physical ramp (R756) rises into the sorter (R758), with the Pollen Gate (R037) near the branch. In V1 the gate normally blocks Pollen from entering the Nectar side. It moves aside for accepted Nectar. The sorter and flap together form the fork.
3. **Holding and feeding.** The right tunnel top (R757) sits over the Pollen bed (R014). The left tunnel top (R759) sits over the Nectar bed (R017). The two beds have their own servo arms. Both lanes share a conveyor drive, so moving that drive can affect both stacks. V1 tracks four Pollen and three Nectar slots. Those figures are historical inventory assumptions, independent of the one-at-a-time feed requirement.
4. **Launch.** The ball rises under its lane's hood. Each lane has a separate motor and 72 mm Rhino wheel. The rotating wheel grips the ball against the curved hood. Hood angle changes elevation, wheel speed changes launch speed and the linked aiming mechanism changes horizontal direction. The two lane centers are 200 mm apart. Pollen and Nectar therefore have different release positions even at the same turret command.

### Trace the actual STEP placements

Use **Pollen path** or **Nectar path** in the explorer. Each arrow advances to a modeled ball center in the order inferred from the mechanism. Geometry stays fixed. The sequences do not simulate collisions, motion timing or flight. The two rows below give approximate robot-frame XYZ centers in mm at the important transitions.

| Stage | Right Pollen | Left Nectar |
| --- | --- | --- |
| Pickup | R327 (44, −259, 36) | R676 (44, −259, 46) |
| Flap approach | R408 (44, −139, 80) | R479 (44, −139, 90) |
| Just past fork | R227 (58, −25, 75) | R296 (−59, −33, 86) |
| Rising through holder | R099 (94, 87, 146) | R350 (−98, 98, 194) |
| Below launcher | R108 (100, 105, 325) | R813 (−100, 105, 329) |
| Wheel contact region | R303 (100, 88, 385) | R165 (−100, 85, 397) |

## Identify the assemblies

- **Drive and tracking.** The four corner wheels are simplified bodies named Ref Wheel. V1 identifies the drivetrain as mecanum. The exact drive gearbox and roller handedness cannot be read from the smooth reference cylinders. Two independent sprung 4-bar pods measure motion on perpendicular axes. R738 is the left tracking wheel, R777 the forward tracking wheel and R041 the Pinpoint computer.
- **Structure and power.** Inner and outer plate pairs enclose the wheels and flank the ball paths. Cross channels and a central vertical plate tie the chassis together. The Control Hub (R039) and Expansion Hub (R042) sit back to back near the front center. The slim 12 V battery (R011), holder and switch plate sit high on the left. The two rear 5203 gearbox assemblies are labeled 5.2:1. The viewer groups the left with pickup and the right with conveyor based on nearby pulleys. Trace each belt before relying on that side assignment.
- **Seven servo locations.** R204 and R419 sit beside the left and right beds. R571 sits at the gate. R304 and R611 sit at the Nectar and Pollen hood gears. R534 sits over the central aiming drive. The multi-turn model near the rear-right winch is represented by R505–R515. These location-based associations supplement the V1 channel map. CAD family labels alone cannot establish actual programmed servo travel.
- **Aim and feedback.** The central gear sits between the two circular shooter bases. The assembly includes a 47-tooth herringbone gear, 92-tooth GT2 belt, central shaft, feedback hardware and a rotating camera carrier. The magnetic switch (R021) and magnet (R076) align near the right shooter at X ≈ 100, Y ≈ 26. V1 uses the intake motor's encoder input for turret feedback. The two hood gears are different, with 20 teeth on Pollen and 19 on Nectar.
- **Cameras.** R016 is the rear Logitech C270. R050 is the elevated Limelight 3A on holder R077. The team identified images 1 and 2 as the Limelight viewing the Hive AprilTag zone and the rotating camera's mounting geometry. Images 3 and 4 describe the right Pollen and left Nectar shooters. See the field notes for the dimensions and optical calculations.

## Using the explorer

Open the local HTML directly in a WebGL2-capable browser. It contains its meshes and rendering library. Choose **Robot** or **Field**, drag to orbit, right-drag to pan, and scroll to zoom. Click a part to find its viewer ID, source STEP entity, bounding-box center and size. Search accepts a name, viewer ID or STEP number with a leading #. The **Assembly** button selects its functional group.

Use **Hide** to peel away a layer, **Solo** to isolate it, **Show** to add another group and **Undo** to reverse a visibility change. **Reset** restores the full view. For a first inspection hide Game pieces and Frame & covers, then move Explode assemblies slowly. Separate parts spreads components within each group. The axes and dimensions in the inspector always refer to the original assembly.

The [robot inventory](<../Robot Hardware/Robot parts.csv>) and [field inventory](<../Robot Hardware/Field parts.csv>) list every displayed occurrence. The explorer uses 817 robot occurrences from 231 distinct body definitions and 993 field occurrences from 104 definitions, including small surface fragments, reference geometry and game pieces. Repeated bearings can contribute several bodies. Use these counts for geometry lookup. The geometry was tessellated and reduced for interactive viewing. Colors aid identification, and small unnamed fittings were assigned to nearby systems. Explosion directions describe a viewing layout. Refer back to STEP for exact surfaces, fits and disassembly planning.

The CAD files, inventories and explorer live in the Robot Hardware folder beside the Android checkout. Viewer IDs refer to this export and may change with a new STEP revision.
