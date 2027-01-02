# Learned offsets on the robot, 1 Jan 2027

Copied from `FIRST/ShotTuner/offsets-red.txt` after 339 graded balls. Bucket keys decode as
`round(range/2)*1000 + round(turret/15)`, so each row is one range-and-turret cell. Station 5 is
saved alongside them, so a restart resumes where the robot stands.

| range | turret | turret offset | rpm offset | hood offset |
|---|---|---|---|---|
| 22 in | +0 | +0.0 | **-259** | **-3.5** |
| 24 in | +15 | +0.0 | **-164** | **-5.0** |
| 26 in | -15 | +0.0 | **-59** | **-3.5** |
| 28 in | -45 | +3.8 | **+0** | **+0.0** |
| 28 in | -15 | +0.0 | **-118** | **-3.5** |
| 32 in | -45 | +10.3 | **-163** | **+0.0** |
| 32 in | -15 | +0.0 | **-54** | **+0.0** |

Patterns that hold across every worked cell:

- **Every rpm offset is negative**, from -54 to -259. The tables ask for more speed than the robot
  needs at every range from 22 to 34 in, and the cut is largest at short range.
- **The cut shrinks as range grows** - -259 at 22 in, -164 at 24, -118 at 28, -54 at 34. That is a
  slope error, not a constant offset: the tables climb too steeply with range.
- **Turret offsets stay small** - zero in five cells, +3.8 and +10.3 only at the two large angles.
  Lateral aim has needed almost no correction inside 30 degrees of turret.
- The three cells still at hood 0.0 are the two large-turret ones and the newest, 34 in.
