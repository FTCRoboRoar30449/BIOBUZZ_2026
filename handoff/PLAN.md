# Competition readiness plan and gates

Event:4January2027; full-field access available. Target freeze2January, rehearsal3January. These are planned deadlines, not achieved gates. The complete steps and acceptance criteria remain in ../.codex/competition-readiness.md. Status below is conservative as of this handoff.

| ID | Milestone | Progress | What closes it |
|---|---|---|---|
| M1 | Mechanical, cable and power health | Partial | Repeat loaded wheel/turret checks across intended angles and healthy battery conditions; no unexplained slowdown/current |
| M2 | Drive, pose, vision and instrumentation | In progress | Full-field pose return, camera/extrinsics/pipeline/time checks, safe loss handling; exit observer timing measured |
| M3 | Intake, routing, storage, inventory | In progress | Repeated P200/N175 full and mixed cycles; initial gate20 complete cycles correct placement/counts with composition/failures recorded |
| M4 | Loaded aiming and wheel regulation | In progress | Both approach directions/angles/voltages; first-ready/recovery distributions, fresh feedback, no persistent gate chatter |
| M5 | Single, full, mixed and dual Hive volleys/counts | In progress | Repeated full delivery and retained-ball controls; precision/recall assessed separately; dual geometry physically validated |
| M6 | Full-field scoring model | Revision9 retained | Held-out pose/heading/voltage trials; proposed initial90% representative stationary scoring target agreed with drivers |
| M7 | Ball seeker | Code exists | Wanted-ball collection and takeover/stale-target tests; proposed10 consecutive supported-layout collections |
| M8 | Flower intake | Code exists | Approach/deploy/scoop/stow, full/empty/unknown and cancel behavior physically repeatable |
| M9 | Flower shot | Initial parameters | Separate scoring/clearance/aim/feed/pose acceptance for both relevant ball types |
| M10 | Intake while shooting | Not validated | Explicit shared conveyor ownership/arbitration; simultaneous arrival/feed/count/recovery tests |
| M11 | Shooting while driving | Not validated | Pose/velocity/latency/lead validation, lateral/forward/turn tests; safe abort on stale pose |
| M12 | Competition RED/BLUE integration | Deferred | Promote only accepted Adaptive changes; preserve original intake/split controls and alliance behavior, diagrams updated |
| M13 | Autonomous and TeleOp handoff | Pending full run | Primary/fallback routes, start poses, takeover and inventory/pose transfer verified on field |
| M14 | Match endurance / recovery | Pending | Full-duration matches, mixed operation, late battery, jams, STOP/restart; driver rehearsal |
| M15 | Release / rollback / event prep | Pending | Pinned source+model+APK, install/readback, backups, known limitations, Jan2freeze/Jan3rehearsal |

## Fastest evidence campaign

1. Freeze current practice build/settings. Empty robot, station1 robot-center(48,24,90). Run4P then3N storage and stationary volleys, grade all outcomes. These two trials jointly test sensing, storage, inventory, aim, speed recovery, feed, voltage sag and counter evidence. Pull logs after the pair or immediately after any fault. Do not continue over a storage uncertainty.
2. Run retained-ball/partial-volley and empty-spin negative controls, then mixedP/N orders. Compare sensor passage, dips and signed belt motion against operator actual launches; do not tune to guessed timestamps.
3. If the pair passes, continue the existing 29-order/13-composition loading matrix plus relevant sequential/dual modes, not all51 permutations after every isolated patch. Re-run affected cases and representative regressions. Repeated full cycles closeM3/M5; trace failures to shared ownership/transaction logic before adding special cases.
4. Add varied stationary positions/headings and battery conditions during collection/drive between shots. This gathersM2/M4/M6 evidence in the same runs. Keep held-out positions and log hit/bounce/directional misses separately; confirm model updates only on reliable graded data.
5. Promote a verified stationary competition baseline at checkpointA(M1-M6), preserving rollback. In parallel only where independent, validate seeker and Flower collection, then Flower shots. Shared conveyor intake+shoot and motion-compensated firing each retain separate gates.
6. Integrate both alliances, autonomous and full-match rehearsal. Keep incomplete advanced capabilities switchable; record honest fallback and scope at freeze.

## How to work efficiently without losing causality

Log one time-aligned trial ID/build/model/config/pose/heading/voltage with every pass or failure. Change one causal group between comparisons. Collect telemetry continuously, pull after each small campaign or fault, and back up before battery/app restarts. Software tests/replays can run while a physical mechanical issue is being repaired, but do not use them to claim physical acceptance. Optimize measured readiness/cycle-time percentiles only after correctness gates hold. Overlap aim, hood and wheel spin where mechanically safe; shared belt ownership cannot be bypassed for apparent speed.
