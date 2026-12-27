# Integrated test campaigns

Planning specification, not a claim that a new logger, control or concurrent feature has been implemented. Authoritative milestone gates and January 4 schedule are in the [roadmap](../../.codex/competition-readiness.md).

## One cycle, multiple independent measurements

Use a continuous session with linked collection, transport, shot and grading events. Record the pose at each event and at actual release; do not use only the start station as the position of every shot. Each trial has an immutable configuration/model identifier and joins all events, telemetry and available frames. Reuse shared sensor reads where practical and measure logger overhead; collecting more fields must not delay mechanism control or vision processing.

Milestone evidence is independent: correct storage can pass its trial even when aiming blocks release. A failed release is not a shooting accuracy sample, but is a mechanism/reliability failure. A successfully launched miss is a scoring sample. Missing operator confirmation is UNKNOWN, not a hit, miss or zero-ball run. Automatically estimated launches remain distinguishable from observed launches.

## Campaign matrix

| Campaign | Physical cycle | Evidence gathered together | Entry gate |
| --- | --- | --- | --- |
| A | Known-state low-power wheel/turret comparison; add loads progressively after repair | Physical movement, encoder agreement, angle, clearance dependence, current, both hub voltages, servo states; later settling and regulation | Current physical readiness; no escalating powered tests while slowdown persists |
| B | Drive, manual/validated-seeker pickup, storage, stop, Hive volley, driver grade | Localization/vision, intake routing, beds/counts, readiness, angle/RPM, feed/recovery, dips versus observed exits, scoring | Relevant A/mechanism checks; introduce seeker only after its controlled checks |
| C | Flower approach, collect/stow, Flower or Hive shot, grade | Scoop/approach clearance, Flower empty/unknown handling, storage, target selection, lane-specific aiming and scoring | Stable collection/shooting foundations; initial Flower actions supervised |
| D | Same stationary trial sequentially, then with an incoming ball during spin/feed/recovery | Shared-actuator arbitration, queues, counts/capacities, combined electrical load, throughput and score | Concurrent scheduling implemented; independent storage/feed proven |
| E | Matched stationary and controlled-motion volleys; later add intake | Velocity/heading, release delay, prediction, actual release pose, aim tracking, hit rate and fallback | Motion compensation implemented and stationary baseline verified; D before combined intake |
| F | Primary autonomous, handoff, complete driver match and recovery | Integrated functionality, route time, pose/count transfer, driver conflicts, voltage/heat drift, camera/loop timing, sustained throughput | Each enabled feature already has component evidence |

The first controlled use of a new feature is an isolated entry check, then it joins the integrated cycle. Unsafe/unimplemented combinations are not exercised merely to fill the matrix. Retain separate power-off inspection, rule verification, failure injection and independent reference checks where a normal cycle cannot establish the requirement.

## Compact coverage instead of every possible combination

1. Begin at the measured reference pose with one ball from each lane and a known configuration. Reconfirm reference behavior after a repair, battery change or configuration change before expanding.
2. Cover near/middle/far supported shooting positions, positive/negative turret angles and different chassis headings. Choose actual waypoints from the available/full field after measuring safe clearances; this document introduces no drive route or coordinate command.
3. Rotate loads across 4 Pollen, 3 Nectar, 2 Pollen + 2 Nectar and 1 Pollen + 3 Nectar, respecting current capacity and rules. Use singles to diagnose first-versus-later shot differences. Record pickup order as well as final inventory.
4. Distribute alliance, target, battery condition and collection source across trials so each important factor and interaction is exercised without a full factorial sweep. Explicitly cover lane x voltage, turret-angle x load, arrival x feed phase, camera-age x motion and target x shot type. Do not infer omitted combinations passed.
5. Repeat reference trials and reserve new poses for held-out model validation. Balance Pollen and Nectar evidence rather than allowing the more frequently shot lane to dominate the fit.
6. For a change, compare baseline and candidate at matched conditions; alternate order when practical and track voltage/temperature drift. Change one parameter group at a time for diagnosis; production validation then uses the complete cycle.
7. Expand sampling where error, failures or uncertainty are largest. Keep independent milestone gates and list untested regions/modes. No specific velocity, voltage or angle is competition-approved until tested.

## Required event/data groups

- Identity: session, cycle, collection, volley, lane, ball/exit ordinal where supported, monotonic time, alliance, HIVE/FLOWER, collection source, software/APK/config/model revision, baseline/candidate label.
- Motion: measured robot-center pose, heading, velocity/angular velocity and data age/validity; requested drive mode and commands; actual release pose when observable. Log uncertainty estimates if available and identify unavailable fields explicitly.
- Mechanisms: intake/bed sensor distance and color evidence, raw classification/decision, gate/bed/hood commands, turret command/feedback/error/sample age, conveyor mode/target/position/velocity/power, shared resource owner/queued requests and state transitions. Servo commands are not physical feedback unless an independent sensor exists.
- Electrical/control: both identified hub voltages, motor requested and measured speed, current, readiness/feed gate reasons, recovery times, fault/timeout/cancel details and measured loop/logging timing.
- Vision: camera/pipeline, frame timestamp/age, detection/target quality, target-lost reason and existing frame references; correlate image time rather than assuming it equals ball release. Bound capture rate/storage and report dropped frames.
- Truth/outcomes: physical initial/final counts, automatic count estimates, observed launches, scored balls, bounce/short/long/left/right/stayed/unknown, driver corrections, grade-save confirmation and whether the trial is eligible for fitting.

Persist events and sufficient surrounding telemetry during collection, loading, waiting, aiming, firing and failure, not only when feed is active. Record actual achieved sample rate and missing fields. Do not claim requested high-rate logging is implemented without measuring it.

## Driver workflow and review cadence

1. Driver 1 drives and collects; Driver 2 requests shots and records observed launches/results using the implemented controls. Do not introduce undocumented combinations or bindings from this plan.
2. Before each trial, verify displayed pose/configuration and physical inventory. A saved station label is not a physical pose measurement.
3. Complete the supported cycle, grade each lane and confirm save before beginning the next graded attempt. Do not allow ungraded results to be overwritten.
4. Review/pull after a small initial batch of 3-5 graded volleys, every battery change and immediately after any malfunction. Preserve failed sessions. Extend batch length only after logging/reliability are demonstrated.
5. Stop on abnormal current, wheel slowdown, unexpected motion or a jam; preserve the event. Diagnose with the narrowest useful comparison, then rerun a full cycle after the fix. Do not repeatedly force a blocked mechanism for more data.
6. End each batch with a short report: milestones supplied with evidence, configuration, attempted/completed cycles, observed/estimated counts, scoring by lane/target, readiness/recovery/throughput, worst faults, data gaps, and the next highest-value trial.

## Pending implementation audit

Before collecting an integrated dataset, map each required field to the existing logger and mark PRESENT, DERIVED, MANUAL or MISSING. Add only necessary missing instrumentation in one coherent change and verify that it preserves control timing and storage capacity. The roadmap is not evidence that this audit or implementation is complete. Preserve existing raw files and link outcomes instead of rewriting historical data.

Current next action remains Campaign A / milestone M1: powered-off inspection of the negative-angle Pollen wheel slowdown. No robot commands, code deployment or Git actions are authorized by this document.


## Explicit invalid-trial exclusions

Check [excluded-trials.csv](excluded-trials.csv) and per-session trial-validity.json before fitting models, validating counts or accepting milestones. Retain excluded raw logs for mechanism diagnosis. Session1798347061023 attempt1 is excluded by operator instruction due to uncertain first-Nectar storage; no confirmed learning update occurred.
