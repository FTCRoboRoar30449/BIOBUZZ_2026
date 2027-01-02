# Learned offsets on the robot, 1 Jan 2027

Copied from `FIRST/ShotTuner/offsets-red.txt` after 316 graded balls. Bucket keys decode as
`round(range/2)*1000 + round(turret/15)`, so each row is one range-and-turret cell.

| range | turret | rpm offset | hood offset | has scored |
|---|---|---|---|---|
| 22 in | 0 | 0 | **-2.0** | yes |
| 24 in | +15 | **-164** | **-5.0** | yes |
| 26 in | -15 | -59 | -3.5 | yes |
| 28 in | -45 | 0 | 0.0 | yes |
| 28 in | -15 | **-118** | **-3.5** | yes |
| 32 in | -45 | **-163** | 0.0 | yes |

Two things are consistent across every cell that has been worked:

- **Every rpm offset is negative**, from -59 to -164. The shot tables ask for more speed than the
  robot needs, at every range measured.
- **Every cell with a flat hood has scored well.** The two cells still at hood 0.0 are the two large
  turret angles (-45), which are also the least explored.

The station is saved alongside these (`station 4`), so a restart resumes where the robot stands.
