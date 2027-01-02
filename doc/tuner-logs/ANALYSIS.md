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

## 4. Voltage: the compensation works, and the apparent effect was mostly confounded

| pack | scored |
|---|---|
| under 11.8 V | 17/49 (35%) |
| 11.8-12.3 V | 38/83 (46%) |
| 12.3 V and up | 65/124 (52%) |

Monotonic across 256 balls - but the mechanism is not what it looks like, and the first reading of
this was wrong.

**The compensation law is being applied exactly.** Across 106 launches carrying voltage and kF:

```
kF x volts = 169.5 +- 0.7      (0.4% spread, so SHOOTER_KF = 14.13)
```

A 0.4% spread over a 10.3-13.1 V range means `kF * 12 / volts` is doing precisely what it says.

**And the residual voltage dependence is small.** Regressing achieved/commanded against volts on the
same 106 launches:

```
ratio = 0.882 + 0.0100 per volt    SE 0.0047, R2 0.04, 2.1 sigma
```

Statistically present, but worth only **1.8 percentage points of ratio across the whole 11.2-13.0 V
span**, and voltage explains 4% of the variance in ratio. That cannot produce a 17 point swing in
score. So the compensation works, and something else is riding along with voltage.

**The confound is time.** Voltage falls through a session while tuning improves through it, so
"low voltage" and "early and untuned" are partly the same balls:

| volts | n | scored | hood trimmed | at pose 3 |
|---|---|---|---|---|
| under 11.8 | 49 | 35% | **0%** | 0% |
| 11.8-12.3 | 83 | 46% | 0% | 19% |
| 12.3 and up | 124 | 52% | **16%** | 10% |

Every hood-trimmed ball - the 85% group - was fired above 12.3 V. Restricting to nectar with the
hood never trimmed, so that effect cannot leak in:

| volts | scored |
|---|---|
| under 11.8 | 8/26 (31%) |
| 11.8-12.3 | 32/65 (49%) |
| 12.3 and up | 42/94 (45%) |

The monotonic trend disappears - the top two bands swap. **So most of the apparent voltage effect
was the hood finding and pose mix in disguise.** What survives is a real but smaller penalty below
about 11.8 V, which the 1.8 point ratio shift is too small to explain on its own and which more
likely reaches the turret servo and belt rather than the flywheel.

Practical consequence stands, for a different reason: **do not tune below 11.8 V.** Not because the
flywheel misses its target - it very nearly does not - but because something outside the compensated
path degrades there and has not been identified.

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

## What the data says about range

`hit` carries the speed that actually flew, so scored ball-1 shots are a direct measurement of the
speed a range requires - independent of whatever was commanded.

| NECTAR | n | mean hit | spread |
|---|---|---|---|
| 29 in | 17 | 3055 | 2871-3214 |
| 30 in | 4 | 3086 | 3043-3129 |
| 32 in | 24 | 3129 | 3043-3343 |

Slope from the end clusters: **+24.4 +- 10.4 rpm/in**, against `NECTAR_V`'s +9.6 and the simulator's
+8.0. That is **1.4 sigma - consistent with the table**, not the contradiction the bare +24 looks
like. Three inches of span cannot resolve a 10 rpm/in slope and it would be dishonest to report the
central value without the interval.

The level is the part that is solid: 17 scored samples at 29 in give the required speed to **+-26
rpm**, which is better than anything the simulator has produced.

Pollen cannot be fitted at all yet - two usable clusters, and the 33 in one is two balls both reading
exactly 3000.

### The quantisation trap

Every flywheel speed ever measured is one of twelve values:

```
2871 2914 2957 3000 3043 3086 3129 3171 3214 3257 3300 3343
```

A ~43 rpm step, so a two-ball cluster mean carries **+-21 rpm of pure rounding** before any physics.
Cluster means need a handful of samples before they mean anything.

### Span beats repeats, by a wide margin

Slope uncertainty in rpm/in, using the measured within-cluster SD of 107:

| balls at each end | span 3 in (where we are) | span 26.6 in (poses 11 and 12) |
|---|---|---|
| 10 | 16.0 | **1.8** |
| 20 | 11.3 | **1.3** |
| 50 | 7.1 | 0.8 |
| 200 | 3.6 | 0.4 |

**Twenty balls split between poses 11 and 12 beat two hundred more balls where we already are.**
Uncertainty falls as 1/sqrt(n) but divides by a span that is not growing, so more repeats in a 4.5 in
window buy almost nothing for the slope. The reverse holds for the *level*, which needs repeats and
not span - and already has them at 29 in.

## Where accuracy is cheapest to buy, in order

1. **Which pollen hood trim.** Four balls each at -1.0, -1.5, -2.5, -3.5 - 75% to 100%, utterly
   indistinguishable. ~15 balls at each of two candidates separates them. **Highest value: it turns
   the one solid finding into a number that can go in a table.**
2. **Pollen ball 4.** 14 balls, [8-48]. Thirty balls at one fixed setting says whether it is broken
   or noise.
3. **Disentangle turret from pose 3.** One station with a large turret angle at a *different* range
   breaks the confound. Pose 9 (78, 26, 105 deg) is the nearest candidate.
4. **Poses 11 (16.8 in) and 12 (43.4 in).** Quantified above: ten balls at each pins the slope to
   +-1.8 rpm/in, where two hundred more in the current window would only reach +-3.6. This is the
   highest-leverage data left on the field and it costs about twenty balls.

## What the data cannot say

- Nothing about simultaneous pollen and nectar.
- Nothing about shooting while moving.
- Nothing about blue.
- Nothing about the scoring window's *width* at any range, because no setting has enough repeats.
