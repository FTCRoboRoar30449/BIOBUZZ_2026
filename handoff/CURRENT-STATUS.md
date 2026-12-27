# Current authoritative status

Snapshot: 27 December 2026, code `6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca`. This page resolves historical conflicts; it does not erase old measurements. User explicitly authorized this GitHub handoff publication. The previous checkpoint was installed on the robot before it was pushed to GitHub.

| Item | Current value / disposition |
|---|---|
| Active test opmode | Adaptive Shot Practice RED |
| Robot-center baseline | Pedro (48,24), heading90 degrees, facing +Y |
| Field | (0,0) bottom-left; (144,144) top-right; inches |
| Turret | 0 forward, clockwise positive, CCW negative, physical commands limited to -105..+105 degrees |
| Turret sensor | SERVO_SIGN +1, ENCODER_SIGN -1,8192 ticks/revolution; stored zero0.39335; feedback remains enabled in practice |
| Pollen storage | index200 ticks, reverse400ms, shooter reverse-20% |
| Nectar storage | index175 ticks, reverse500ms, shooter reverse-20% |
| Reverse conveyor | -100%; do not equate reverse total travel with index target |
| Learned model | revision9 retained in robot app data and downloaded session start/end snapshots; preserve backups |
| Match promotion | Deferred by user until Adaptive validation passes |
| Encoderless | Separate TEST candidate; not competition accepted; model supported range +/-92, physical clamp +/-105 |
| Moving fire / intake+shoot / dual | Separate acceptance gates; not accepted by stationary success |
| Test evidence | 11 desktop suites + Android debug build PASS; recorded replay PASS; newest integrated physical repeat PENDING |
| Final APK | a1746fb4605188591ac59bef745194ee0feea8859a1077788bd194c044c2b9c9 |
| Deployment evidence | Install succeeded, robot stopped/ready; final pullback not verified after disconnect |

## What is implemented, but still needs acceptance

- Intake: distance-only contact is provisional, not an empty-field color timeout. Fresh color can queue even when entrance raw distance never clears. Storage owns shared belt/gate. Roller-only120ms color capture; conveyor is not paused by this capture.
- Bed arrival: normal clear crossings plus guarded paired occupied-bed excursion/return; strong known-lane40..45mm band crossing requires corroboration. Static occupancy alone must not count a new ball.
- Drive safety: drive stops immediately for invalid pose/long loop. Adaptive storage outputs pause but transaction survives a healthy recovery within1s; deadlines shift. Longer interruption needs verification. Brake/STOP cancels. Bad pose never permits firing.
- Aim: bounded post-feed correction can resume when belt is stopped; engage beds150ms first. Fresh feedback and lane readiness gates remain. No fabricated encoder zero or widened tolerance to make feed start.
- Feed: one bounded reload per lane after900ms actual forward feeding with no new exit and at least2pitches of travel, then stop if still no progress. No inventory decrements invented from elapsed time.
- Counter evidence: exit_evidence.csv samples actual selected bed distances about every120ms with RPM/targets/wheel+belt encoders/forward mask/voltage/counters/timing. It is an observer, not an accepted fused counter. Old p_bed/n_bed telemetry fields are servo commands, not measured distances.

## Blocking distinctions

Nectar3 actual launches with auto2 and Pollen4 actual with auto3 are undercounts. Pollen200 actual3 with auto3 and one retained ball is a true failed delivery with a correct estimate. A universal +1, fixed belt multiplier, forced empty inventory or blind impulse-area split fails these controls. Review quantity discrepancies set timing_reliable=false; driver grade order cannot identify precise per-dip exits.

Loaded turret first-move bias is locally observed near20degrees, not a global fitted correction. Cable slack was previously freed; full range under simultaneous load still requires repeated validation. Do not increase reverse motor power to mask a blocked wheel.

The final integrated build has not yet generated the new independent bed-exit data. Next priority is a fixed-setting4P/3N pair, followed by a retained-ball negative control and mixed loads. Keep independent actual counts and grade every ball before updating the model.
