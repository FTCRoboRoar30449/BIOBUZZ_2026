# What 256 graded balls say

Every percentage below carries a 95% Wilson interval, because several of these groups are small
enough that a bare percentage would read as precision the data does not have.

| | scored | |
|---|---|---|
| NECTAR | 82/185 | 44% [37-52] |
| POLLEN | 38/71 | 54% [42-65] |

## 1. The hood is the finding. Everything else is smaller.

| pollen hood trim | scored | |
|---|---|---|
| zero | 21/51 | **41% [29-55]** |
| trimmed (-1 to -3.5 deg) | 17/20 | **85% [64-95]** |

The intervals do not overlap. On 71 balls this is the only effect in the dataset that is beyond
argument, and it is worth 44 points.

**This contradicts what the simulator told us, and the simulator was wrong.** Its sensitivity table
gives hood -7 mm of arrival height per degree at 30 in, which made hood look like a weak lever and
is why grades were deliberately wired to rpm instead. That number is not wrong about arrival height
- it is wrong about what matters. Hood sets the entry angle, and entry angle decides whether a ball
that arrives in the right place *stays*. Twenty balls beat the model.

## 2. rpm, by contrast, does almost nothing for pollen

Holding hood at zero so the two do not mix:

| roff | scored |
|---|---|
| -120 | 7/18 (39%) |
| -60 | 2/7 (29%) |
| 0 | 9/21 (43%) |
| +120 | 2/3 (67%) |

No trend, across a 300 rpm span. Pollen's speed window at this range is simply wider than the error
we were chasing with it.

Nectar is the opposite: at pose 2 the offset converged to **-239 rpm** with score falling off on
both sides of it, which is a real bracket. So **the two lanes want different levers** - hood for
pollen, speed for nectar - and that is the single most useful structural thing learned today.

## 3. The paced feed half-fixed the droop

Nectar, by ball position:

| | ball 1 | ball 2 | ball 3 |
|---|---|---|---|
| before the gate | 18/27 (67%) | 6/17 (35%) | 2/17 (**12%**) |
| with the gate | 27/46 (59%) | 16/40 (40%) | 13/38 (**34%**) |

Ball 3 nearly tripled. It is still well below ball 1, so the gate removed part of the droop and not
all of it.

Pollen's ball 4 is the unresolved one: **3/14, 21% [8-48]**. That interval is too wide to call
against ball 1's 63% [44-78] - they barely separate. It is the single cheapest uncertainty to
remove, and 30 balls would do it.

## 4. Voltage still matters, despite compensating for it

| pack | scored |
|---|---|
| under 11.8 V | 17/49 (35%) |
| 11.8-12.3 V | 38/83 (46%) |
| 12.3 V and up | 65/124 (52%) |

Monotonic across 256 balls. `serviceShooterVoltageComp` raises the feedforward but cannot create
headroom, and this is what that looks like from the outside. **Practical consequence: a tuning
session on a half-flat pack produces worse numbers, not just worse shots.** Tune on a fresh battery.

## 5. The turret at large angles - suggestive, and completely confounded

| \|turret\| | scored | sideways calls |
|---|---|---|
| 0-15 deg | 71/133 (53%) | **0** |
| 15-30 deg | 38/94 (40%) | **1** |
| 30+ deg | 11/29 (38%) | **22** |

Twenty-two of the twenty-three sideways misses in the entire dataset happen past 30 degrees of
turret. That looks damning until you check where they came from:

```
pose 1  |turret| <30 : 40/98   41%   sideways 1
pose 2  |turret| <30 : 69/129  53%   sideways 0
pose 3  |turret| 30+ : 11/29   38%   sideways 22
```

**Every large-turret ball is at pose 3, and pose 3 is the only station with a large turret.** So
"large turret angles miss sideways" and "pose 3 is new and untuned" are the same statement in this
data and cannot be separated. The 2.2 deg of mechanical slip found earlier makes the turret
explanation plausible, not proven.

Worth noting alongside it: at pose 3 the solver asks for **-43 deg of turret and 65 deg of hood**,
where the pose table predicted +30.7. Range agrees exactly (33.2 in) so the geometry is right; the
turret differs by 12 deg and the hood is below the 67 deg floor of `POLLEN_HOOD`. Pose 3 is a
different regime, not merely a longer shot.

## Where accuracy is cheapest to buy, in order

1. **Which pollen hood trim.** Four balls each at -1.0, -1.5, -2.5, -3.5 - 75% to 100%, utterly
   indistinguishable. ~15 balls at each of two candidates separates them. **Highest value: it turns
   the one solid finding into a number that can go in a table.**
2. **Pollen ball 4.** 14 balls, [8-48]. Thirty balls at one fixed setting says whether it is broken
   or noise.
3. **Disentangle turret from pose 3.** One station with a large turret angle at a *different* range
   breaks the confound. Pose 9 (78, 26, 105 deg) is the nearest candidate.
4. **Any range outside 28.7-33.2.** Every ball so far sits in a 4.5 in window, so there is still no
   slope from the robot - two points 4 in apart cannot give one. Poses 4 (22.7 in), 11 (16.8) and
   12 (43.4) are all untouched and would triple the span.

## What the data cannot say

- Nothing about simultaneous pollen and nectar.
- Nothing about shooting while moving.
- Nothing about blue.
- Nothing about the scoring window's *width* at any range, because no setting has enough repeats.
