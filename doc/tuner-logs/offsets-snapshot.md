# Learned offsets on the robot, 1 Jan 2027

Copied from `FIRST/ShotTuner/offsets-red.txt` after 329 graded balls. Bucket keys decode as
`round(range/2)*1000 + round(turret/15)`, so each row is one range-and-turret cell. Station 4 is
saved alongside them, so a restart resumes where the robot stands.

| range | turret | turret offset | rpm offset | hood offset |
|---|---|---|---|---|
| 22 in | +0 | +0.0 | **-259** | **-3.5** |
| 24 in | +15 | +0.0 | **-164** | **-5.0** |
| 26 in | -15 | +0.0 | **-59** | **-3.5** |
| 28 in | -45 | +3.8 | **+0** | **+0.0** |
| 28 in | -15 | +0.0 | **-118** | **-3.5** |
| 32 in | -45 | +10.3 | **-163** | **+0.0** |

Three things hold across every cell that has been worked:

- **Every rpm offset is negative**, now spanning -59 to -259. The shot tables ask for more speed
  than the robot needs at every range measured, and the shortest range wants the largest cut.
- **Every well-scoring cell has a flattened hood.** The two still at 0.0 are the two large turret
  angles, which are also the least explored.
- **Turret offsets stay small** - 0 in four cells, +3.8 and +10.3 in the two large-angle ones.
  Lateral aim has needed almost no correction anywhere the turret is inside 30 degrees.
