# Competition readiness roadmap

Updated 25 December 2026. User target: competition on the upcoming January 4 (2027), with full-field access available. Reach a dependable competition release ASAP; validate every requested capability and preserve a working baseline. This document supersedes the previous nine-milestone numbering.

## Scope and release strategy

Required scope: drive and collect Pollen/alliance Nectar; reliable storage and counts; Hive shots for both lanes, mixed sequential and compatible dual volleys; ball seeker; Flower intake; Flower shots; shooting while intaking; shooting while driving; integrated competition TeleOp and selected autonomous; recoveries, match rehearsals and verified deployment. A feature existing in code is not evidence of physical readiness.

Build a usable stationary-shot competition baseline as soon as milestones 1-6 pass. Continue the full requested scope in measured increments, keeping features independently switchable. A failed advanced feature must not break that baseline. Do not silently drop a requested capability: record any incomplete feature, evidence and fallback at freeze. Simultaneous intake/shoot and moving shots are separate capabilities and need separate evidence.

## Current evidence and blockers

Updated26December:useAdaptive Shot Practice RED;Pollenindex200,Nectar175,shootersreverse-20%. Modelrevision9 retained. N3storageand3/3scoringhavepassedindividualruns;P4latest200profilelaunched3(auto3),2hits/1short/1retained. EarlierfullP4andN3volleysundercountedbyone. Do not callautomaticcountingvalidated.

Integratedauditfoundtwo sharedstoragefaults: drive-safetypausecanceledanunfinishedreverse,and40..45mmbedbaselinescouldnotarmarealarrival. Newcheckpoint/resumeandstrongband-crossingfixespassreplay. Covered-bedpairedreturn,glancingcolorretentionandbetween-shotaimrecoveryareimplemented. Newboundedfeedreloadandactualbedexitobserverneedphysicalvalidation. All11desktop suites/buildpass. See[completeaudit](../Robot%20Hardware/CompetitionReadiness/SYSTEM-AUDIT-2026-12-26.md).

NormalTeleopMechREDpromotionisexplicitlydeferredbyuseruntilpracticepasses. EncoderlesscandidateandmovingfireareNOTaccepted. Sharedconveyorintake/shootarbitration,full-fielddrive/vision,Flower,seekerandmatchrehearsalstillrequiremilestonevalidation. Threeobsoletebenchclassesarchivedoutsidecheckout;noGitpushauthorized. Nextcombinedvalidation4Pthen3N,currentbuild/settings,confirmactualremainingballsandgradeeveryshot.

## Milestones and steps

### M1. Resolve wheel slowdown and establish mechanical/power health
Status: IN PROGRESS. Two low-power forward/left comparisons passed after operator freed cable slack; durable routing and broader/load checks remain.
1. Power OFF. Inspect wheel/hood clearance, shaft/belt movement and wire slack at forward and representative negative/positive angles. Inspect drivetrain, scoop, beds, fasteners and connectors for obvious faults at the same time.
2. After physical readiness confirmation, repeat bounded known-state low-power pulses. Log raw position, velocity, current, commanded state and both hub voltages.
3. Repair the demonstrated cause and reproduce the comparison. Then increase load gradually; retain limits and fault stops.
Pass: both wheels operate repeatably across intended turret/hood positions without unexplained slowdown, overheating or excessive current. Record usable range and evidence; do not assume all +/-105 degrees are validated.
Dependencies: none. Do not perform loaded calibration until this passes.

### M2. Validate drive, pose, vision and test instrumentation
Status: IN PROGRESS. Pose/vision code and time-aligned practice logging exist; independent exit-bed sensing added. Full-field pose/camera acceptance and observer timing validation remain.
1. Confirm Pedro conventions, robot-center start, heading, Pinpoint readiness and positive turret direction. Check forward/strafe/turn, hold and driver takeover on both alliances. Preserve team-confirmed drivetrain constants unless measurements justify change.
2. Measure pose return error after short routes and turns. Verify auto-to-TeleOp handoff, restart and stale/missing pose handling.
3. Verify C270 and Limelight startup, calibration/extrinsics, timestamps, correct pipelines and raised/lowered Hive recognition at known full-field locations. Check turret-dependent camera transform and reject stale, wrong-alliance or implausible detections.
4. Verify one time-aligned record for control input, state, pose/velocity, angle, hood, RPM/current, voltage, sensor/bed/gate/belt events, inventory and grades. Capture frames around shots/faults without blocking the control loop; measure loop/frame rate and dropped samples.
Pass: measured coordinate/vision checks and control timing support aiming/collection; loss of camera or bad pose has a demonstrated predictable fallback. Define numerical pose budget from shot sensitivity before moving-shot acceptance.
Dependencies: M1 for powered shared-load checks. Non-powered audits and replay checks can proceed while M1 is blocked.

### M3. Prove field intake, routing, storage and inventory
Status: IN PROGRESS. FullP4/N3storage has passed individual runs. Newoccupied-bed,40..45mmband-crossinganddrive-pause fixes pass replay; repeatedphysicalacceptance on P200/N175 remains pending.
1. Test single Pollen, alliance Nectar, full lane loads and mixed arrival orders; both entrance and bed sensors must agree with observed storage.
2. Include ball four, third Nectar, capacity/rejection limits, brief sensor crossings, different lighting, preloaded inventory and restart/manual correction.
3. Repeat driving collection at progressively higher speed and during turns. Measure pickup-to-ready time and misrouting/jam rates.
4. Verify cancel/release, fault explanation, safe reverse/jam clearing and resuming after a partial sequence without false counts.
Pass: initial gate is 20 consecutive complete loading cycles with correct placement/counts and no unexplained lock; cover both lanes and mixed loads. Publish the composition and failures, not just an aggregate total. This sample is an initial acceptance target, not a reliability guarantee.
Dependencies: M1-M2.

### M4. Validate loaded aiming and wheel regulation; shorten readiness
Status: IN PROGRESS. Parallel aim/spin and bounded P/N correction are implemented. First-moveaccuracy underload,repeatability,charged/lowbatterycoverage and fullangles remain;encoderlesscandidateunaccepted.
1. Test turret goals in both approach directions at small, middle and near-limit angles; vary chassis headings and repeat after warm-up.
2. Run Pollen, Nectar and combined shooter/conveyor/intake loads with known servo states and representative healthy battery conditions. Validate PIDF and voltage behavior before accepting changes.
3. Measure backlash, steady error, drift, first-shot readiness and wheel recovery. Overlap turret, hood and spin-up only where reliable.
4. Require fresh encoder feedback, acceptable angle and stable speed before feeding; bounded corrections and explicit timeout reasons. Avoid fixed delays unless required by measured mechanics.
Pass: repeated loaded aiming within the validated per-lane feed tolerance, both wheels reach/regain requested speed, and no persistent readiness chatter. Report time distributions, worst cases and validated angle/voltage limits.
Dependencies: M1-M3; stationary trials first.

### M5. Prove single, full-lane and mixed Hive volleys
Status: IN PROGRESS. N3scored3/3 inoneconfirmedrun;latestP200volleylaunched3of4withauto3correctandoneactualthroatretention. PriorfullP4/N3undercountedbyone. Boundedreloadandindependentexit-evidenceobserverneedphysicalvalidation;automaticcountfusionnotaccepted.
1. Test one ball, full Pollen, full Nectar and mixed load orders. Check correct beds, preload, lane switching and compatible dual-shot geometry.
2. Reduce feed spacing based on recovery while preserving accuracy. Separate target-speed failure, aim failure and belt/bed failure in logs.
3. Compare dip estimates against observed launches, retained inventory and driver grading. Keep explicit manual recovery until counts are proven.
4. Test no-ball request, cancel during each phase, partial feed, timeout and safe retry. No duplicate count decrements or unexplained stranded balls.
Pass: repeated complete volleys with correct lane behavior and observed counts. Automatic dip counting is accepted separately by precision/recall, including false counts during empty runs; a dip never proves a score.
Dependencies: M3-M4.

### M6. Validate the Hive scoring model on the full field
Status: IN PROGRESS. Savedstationfitandconfirmedmodelrevision9available. Full-field/heading/voltagecoverageandscoringconsistencyneedvalidation.
1. Start with near/middle/far positions, different turret signs/headings and both target/alliance configurations; verify field geometry against the real Hive.
2. Use drive-and-collect between stationary shots. Record actual hits, bounce-outs and directional misses separately for each lane, with RPM, hood and voltage.
3. Fit confirmed evidence; validate held-out locations and voltage conditions, not just saved stations. Identify areas where no reliable solution exists.
4. Freeze a proven model checkpoint; bound experimental updates in practice mode and preserve rollback. Do not train on uncertain inventory, bad localization or ungraded outcomes.
Pass: report lane-specific scoring percentage and sample sizes by tested condition. Proposed initial readiness target: at least 90% observed scoring in representative stationary trials; agree final performance target with drivers before closing. Do not claim full-field accuracy outside tested coverage.
Dependencies: M2, M4-M5. Checkpoint A: deploy a verified stationary-shot baseline to actual match code once validated, without waiting for advanced features.

### M7. Validate ball seeker and assisted field collection
Status: PENDING; seeker code exists.
1. Verify ball type/alliance filtering, camera-to-field projection, roller offset and target selection with single and clustered balls under representative lighting.
2. Test acquire/confirm, approach/strafe, near-roller occlusion, stale frames, target loss, partial intake, full storage and reacquisition.
3. Verify stick takeover, button release and cancel immediately return predictable control. Reject out-of-field/unreachable targets; driver must supervise because ball tracking is not a demonstrated obstacle-avoidance system.
4. Run seek-to-stored cycles with Pollen, Nectar and mixed distractors on the full field; measure collection success and time.
Pass: repeated wanted-ball collection with no wrong-color routing, stale-target motion or failed takeover. Proposed initial gate: 10 consecutive supported-layout collections, then adversarial/loss tests separately.
Dependencies: M2-M3. Can be tested independently of scoring after collection is dependable.

### M8. Validate Flower intake and approach
Status: PENDING; scoop/approach/count logic exists.
1. Confirm deploy, scoop, shake and stow clearances; tune contact/approach distances from measured field behavior.
2. Test Flower alignment, pickup through the available stack, routing into beds, near-full robot and safe withdrawal/retraction.
3. Distinguish confirmed empty Flower from unknown, stale, occluded or unavailable camera output. Verify no unwanted transition while storage remains active.
4. Verify cancel, driver takeover, restart and jam recovery; log Flower pickup separately from field pickup.
Pass: repeatable Flower-to-storage cycles with correct inventory and no damaging contact, premature empty decisions or unstowed mechanism during travel.
Dependencies: M2-M3, plus M7 only if reusing its assistance.

### M9. Validate Flower shots for both ball types
Status: PENDING; existing settings are estimates requiring validation.
1. Confirm the intended Flower target, target geometry and permitted use against the current event manual.
2. Calibrate each lane's release offset, turret trim, hood and RPM at supported approach positions; do not copy Hive parameters without evidence.
3. Test singles then repeated shots, target-zone selection, out-of-zone rejection, correct bed/feed and inventory updates.
4. Verify cancel/recovery, both alliances and power conditions. Log FLOWER versus HIVE and Pollen versus Nectar separately.
Pass: repeated scoring within a measured supported Flower zone, with counts correct and an explicit no-solution response outside it. Use the agreed scoring target and report sample sizes.
Dependencies: M4-M5 and validated Flower positioning from M2/M8.

### M10. Implement and validate shooting while intaking
Status: PENDING; current combined Flower state names do not establish concurrency.
1. Define ownership and priorities for intake roller, splitter, shared conveyor, both beds and shooter motors. One controller decides conflicting commands each loop.
2. Permit collection/aim/spin-up overlap where compatible. Queue arrivals at a measured safe boundary while storage reversal or forward feed owns the conveyor; do not command opposing belt directions in one loop.
3. Track arriving, confirmed stored, reserved-for-shot and launched balls separately. Check capacities and prevent a new ball from being counted or fed twice.
4. Test field-intake-to-Hive, Flower-intake-to-Hive and Flower-intake-to-Flower combinations separately where geometry/rules permit. Include same-lane and opposite-lane arrivals, full/empty transitions and cancel.
5. Measure true simultaneous motion versus coordinated alternation. If hardware requires alternation, document its throughput and limitations rather than calling it continuous simultaneous feed.
Pass: demonstrated faster collection-to-score throughput without more jams, wrong routing, count errors or lost accuracy; safe behavior under conflicting requests and faults.
Dependencies: M3-M6; Flower combinations also need M8-M9. Shared hardware may constrain achievable concurrency.

### M11. Implement and validate shooting while driving
Status: PENDING; current Hive paths include motion gates, so new behavior requires explicit implementation.
1. Verify timestamped velocity/heading estimates and their uncertainty. Model shooter offsets, chassis translation/rotation, command-to-release delay and flight time for each ball type.
2. Predict release pose and lead aim/RPM/hood as necessary; include turret rate limits, reachable angle and wheel recovery. Do not simply remove stationary interlocks.
3. Begin slow straight travel; progress to strafe, turning and changing speed. Compare matched stationary and moving trials.
4. Permit moving feed only inside measured speed/acceleration/localization/angle limits; otherwise request or require a stop. Verify camera loss and boundary transitions.
5. Add intake overlap only after M10 and moving shots independently pass; test combined peak power and timing.
Pass: moving scoring approaches agreed stationary performance within a documented motion envelope, with a reliable stop-to-shoot fallback. No assumption of arbitrary-speed operation.
Dependencies: M2, M4-M6. M10 required for intake-plus-moving-shot trials.

### M12. Integrate and validate competition TeleOp on RED and BLUE
Status: PENDING; create baseline checkpoint A earlier, then incorporate accepted upgrades incrementally.
1. Promote validated practice fixes and parameters deliberately; audit shared MechController effects on setup, Flower and auto.
2. Resolve controller conflicts and priority between manual drive, seeker, paths, intake, Flower actions and shots. Clearly display active mode, blocking reason, inventory and recovery action.
3. Verify station/pose initialization, turret zero, preloads, auto handoff, manual count correction, cancel and Driver Station Stop. No unintended restart from held controls.
4. Audit guide and regenerate affected controller SVG/PNG for implemented controls. Test both alliances physically; mirrored code is not sufficient evidence.
Pass: both drivers perform supported actions and recoveries in actual match modes without developer intervention; each enabled capability has a passed test record. Keep unvalidated features visibly disabled.
Dependencies: M1-M6 for baseline; M7-M11 for each respective upgrade.

### M13. Validate selected autonomous strategy and handoff
Status: PENDING; many routes exist, choose a primary and simple fallback instead of validating every route.
1. Confirm event rules, actual start configuration, preload counts and field geometry. Select highest-value repeatable primary route and conservative fallback with drivers.
2. Test path clearances, localization, collection and scoring stepwise; exercise no-ball, lost target, blocked route, timeout and cancel behavior.
3. Verify supported Flower/seeker actions only after their milestone passes. Measure total route time and leave operational margin.
4. Test actual auto-to-TeleOp pose/count transfer, fresh start, stale saved state and wrong-alliance state rejection.
Pass: proposed initial gate is five consecutive full successful primary-route runs and demonstrated fallback/handoff, with all timings inside the applicable event limits. Confirm actual limits from the manual; this plan does not assert them.
Dependencies: M2-M6, M12 baseline, plus whichever advanced actions the selected route uses.

### M14. Full-match endurance, failure recovery and event preparation
Status: PENDING.
1. Run at least three complete match rehearsals with both drivers, realistic ball traffic, fresh/used batteries and enabled mechanisms under peak combined load.
2. Log throughput, score, jams, recovery time, voltage minima, current, motor temperature observations, pose drift, loop/vision timing and missed driver inputs. Recheck aiming after warm-up and battery swaps.
3. Exercise disconnect/camera failure, rejected shot, stuck ball, count mismatch, low battery, stop/restart and manual takeover in controlled tests. Prevent automatic resumption of dangerous actions after restart.
4. Verify physical inspection readiness and current event rules: size/configuration, legal hardware/software/game pieces, mechanism constraints and match procedures. Inspect cable restraint, guards, fasteners, batteries and connectors; prepare spares, charged batteries and offline tools/APK.
Pass: rehearsals complete without unresolved critical faults; recoveries are repeatable and understood. All rules/inspection items need current authoritative verification, not assumptions from code/CAD.
Dependencies: M12-M13 and every feature enabled for competition.

### M15. Freeze, verify and document the release
Status: PENDING.
1. Freeze validated settings and enabled features; remove temporary bench OpModes. Run meaningful regression/build checks and recheck match bindings.
2. Install while stopped, pull installed APK back and verify SHA256; confirm correct OpModes, initialization and no warnings/errors. Smoke-test the frozen release on the robot.
3. Preserve release APK, configuration/model files, version identifier, exact calibration coverage and rollback build. Commit/push only when explicitly requested.
4. Finalize controller cards, start/preload checklist, battery policy, recovery guide and one-page pit handoff. Close milestones with evidence or clearly recorded limitations.
Pass: team can install, start, operate and recover the exact rehearsed build without developer help; no unresolved critical faults or ambiguously enabled experimental features.
Dependencies: M12-M14. Feature additions after freeze need their own test and repeat of relevant rehearsal checks.

## Calendar and acceleration plan

This is a target schedule, not a guarantee; blockers and physical test evidence control promotion.
- Dec 26-27: M1 first, then core M2-M5. Audit logs/controls and prepare regression checks while physical fixes occur. Demonstrate basic intake-to-score and preserve baseline.
- Dec 28-29: M6 full-field scoring coverage, M7 seeker, M8 Flower intake and M9 Flower shots. Combine collection and stationary scoring in the same sessions once independently ready.
- Dec 30-31: M10 intake/shoot arbitration and M11 bounded moving-shot experiments; M12 integration continuously as features pass. Start the simplest M13 auto earlier when baseline is ready.
- Jan 1: complete selected M13 auto and M12 driver integration, close highest-impact failures and rehearse. Do not allow advanced experiments to destabilize the match baseline.
- Jan 2: M14 endurance and M15 competition code/parameter freeze. Record any incomplete feature explicitly with driver-visible fallback.
- Jan 3: full-field dress rehearsal of the frozen APK, inspection/pit checklist and backups. Make only necessary fault fixes, with focused regression and rehearsal afterward.
- Jan 4: competition; use the rehearsed build and documented startup/recovery procedures.

## Expanded load and dual-shot coverage

Use [LOAD-COUNT-MATRIX.md](../Robot%20Hardware/CompetitionReadiness/LOAD-COUNT-MATRIX.md):13 valid count combinations /29 arrival orders. First prioritize singles,4P,3N,3P1N,2P2N,1P3N. Test true dual feed separately from sequential feed at a planner-compatible pose; currentmodel6 candidate station9(42,19,90) has shared23.165deg. Begin1P1N, then2P2N/asymmetricloads; physical validation pending. Shot-count fusion must separate first-ball travel, subsequent spacing, voltage/load response and ambiguous impacts; no new automatic merged-impact counter is deployed.

## Test efficiency and evidence

### Integrated campaigns: default execution method

User direction: combine data collection across all unresolved areas wherever practical. Milestones remain acceptance gates; campaigns below are the field execution units. A run may contribute evidence to several milestones, but passing one subsystem never automatically passes the others. See the [campaign matrix and trial record](../Robot%20Hardware/CompetitionReadiness/INTEGRATED-TESTS.md).

1. Campaign A - known-state mechanical and power characterization (M1, M2, M4; early M14 observations). Resolve the current wheel blocker first. Record wheel motion, encoder, current, both hub voltages, turret angle and hood/bed state together in each bounded test. After normal operation is established, add loads progressively and measure aiming/wheel recovery in the same run. No added load while the fault persists.
2. Campaign B - field collection to stationary Hive volley (M2-M7, M12, M14). Drive to a test area, collect a labeled load, stop, shoot, grade, and continue. Once seeker is validated, alternate manual and seeker pickup. Each cycle tests drive/pose/cameras, intake/storage, inventory, loaded aiming, RPM, feed/counting and scoring. Use actual match mode for a replay of accepted practice behavior.
3. Campaign C - Flower collection to Flower/Hive volley (M2-M6, M8-M9, M12, M14). Approach a Flower, collect/stow, then shoot at the supported target. Grade Flower and Hive outcomes separately. Reuse the same synchronized data and recovery checks; do not assume Flower settings equal Hive settings.
4. Campaign D - intake/shoot concurrency with stationary chassis (M3-M6, M8-M10, M12, M14). After scheduling is implemented, compare matched sequential and overlapping trials, including an arrival during wheel spin-up, feed and recovery. Log every shared-actuator owner and queued event. Test field/Flower sources and Hive/Flower targets only in feasible combinations. Establish concurrency independently before adding chassis motion.
5. Campaign E - matched stationary/moving shots (M2, M4-M6, M11-M12, M14). After motion compensation is implemented, compare the same lane, load, location, heading and settings at rest and at controlled increasing speeds. Then add intake overlap only after Campaign D passes. Collect latency/velocity/angle evidence as well as hit rate; rejected moving shots are useful data, not silent omissions.
6. Campaign F - complete autonomous-to-TeleOp matches (M2-M15 as applicable). Run the actual primary route, handoff, driver collection/Flower actions, supported stationary/moving shots, recoveries and end-of-run checks using the candidate release. Collect warm-up, battery, loop/vision performance and throughput in the same session. Rule/inspection checks and deliberate fault injection remain separate where needed.

While physical testing is blocked, prepare data summaries, regression replays, controller audits and event verification from existing evidence. This does not require simultaneous robot commands or a second hardware test process.

- One session ID and synchronized log for intake, beds/gate, conveyor, pose/velocity, turret command/feedback, hood, requested/actual wheel speed, currents, both hub voltages, camera timestamps/frame references, driver inputs and outcome grades. Separate ball type, Hive/Flower, alliance and feature mode.
- Driver 1 drives/collects; Driver 2 requests shots and confirms launched/scored/miss counts. Match controls are finalized by M12. Automatic dips remain estimates until independently validated.
- Pull logs after each fault, battery change or short group of graded volleys. Generate summary and next-trial recommendations; preserve raw data, model version and rejected-trial reasons.
- Use a compact planned matrix first: near/middle/far, positive/negative turret goals, both lane types, mixed loads and representative voltage conditions. Expand where residuals/failures are largest; reserve held-out trials.
- Track loading success/time, storage/count errors, ready time median/tail, angle error, speed recovery, shot spacing, scoring rate, seeker collection time, Flower performance, recovery duration and match score/throughput. Report trial counts and worst cases.
- Parallelize non-actuating preparation, log review and code checks with field setup. Only one process/operator commands the robot; never run competing hardware tests.
- Change bounded parameters deliberately, preserve a known working checkpoint, and rerun impacted earlier milestones after shared-code changes. Build once per coherent change group where practical.
- Keep physical readiness authorization separate from roadmap approval. Respect +/-105 degree turret command limit and validated smaller operating envelope. Do not drive during bench tests unless separately authorized.
- No actual feature bindings, robot actuation, build/install or Git operations were changed by this planning update. Update control diagrams alongside future implemented binding/behavior changes.

## Session tracker

At each session record date, milestone/status, concrete next action, tested configuration/APK/model, sample sizes, failures, pass evidence and remaining limitation. Current: M1 and M4 IN PROGRESS; M2-M3 and M5-M15 pending with partial evidence. Cable stall has not recurred after adjustment; large-angle readiness remains unresolved. Next operator action: station1 one-Pollen intake/storage check. Review voltage report while collecting; no drive commanded by bench tests.


## Current controlled storage experiment

26December: trialP175/N175, reverse400ms unchanged. Physical4Pthen3N storage acceptance pending. Current verifiedAPK48826bd38b19a5c89912cb70d84dd7c933203d9f87167603515c1db0d7f718c5. Do not reuse old first-release travel calibration without the storage profile label. ThirdNectar reverse extension was not deployed.


## Current intake waiting regression

26December: false right-only unknown contact after a volley is now provisional WAITING_FOR_BALL with no transport/timer;60ssimulatedwait thenP/RedN/BlueNarrival checks pass. Physical10semptythen3N175storage test pending. VerifiedAPKeca4b8ba96c1b13e0bb73745a9a3b0193d34760c6722255e33999d81bba472bc. Seeking remains conservative on rawcontact; M7 not accepted.


### Confirmed N3 count underestimation and fixed comparative test pair | 26 December 2026
Session1798352739678 attempt1 has CONFIRM148667ms: actualN3launched,2hits/1bounce,0remaining,automatic2;modelrevision8unchanged. CountsgradesBOUNCE,HIT,HIT;timing_reliablefalse. Firstfeed4916ms at3214RPM,target3190.50. Accepted dips5305/6089ms (belt476/485ticks sincepreviouscount);twoRPMvalleys,min2700/2443RPM,approxpositiveRPMdeficitareas160/265RPM*s. Driverprovidesaggregate3launches,notpreciseexit timestamps;cannotassignonevalley2ballsasfact. Laterfeednoobviousadditionalvelocitydrop,aimstayedwithinlimit(timeouterror+1.51,0trims),soall3launchedbutunder-countleftphantominventoryandcontinuedfeedto12sTIMEOUT. Preserveactual3/estimated2truth.
Historical N2confirmedactual2/estimated1 hasonevalley,~255RPM*s;olderN1actual1/estimated1traceendsbeforerecovery(only~29RPM*s observed),soitcannotcalibratetotalimpulsearea. Storageprofiles/overspeedguardchangedbetweenruns;do notfituniversalbeltpitchorarea multiplierfromthesefewtraces. shot-valley-comparison.json savedasdiagnosticcomparison,notmodelpromotion.
Userprioritizesmilestones:freeze currentAPK95c7271f1bf56b375d41e6213a135a3eb512a9fa1e4814a6ef04bfb8657e0d63 andsettings;runfull4Pstorage+shot+review,then3Nsamebuild/settings. Eachrunchecksintake/storage,count,feedcadence,aimrecovery,voltagesagandscoringtogether. Recordactual launched/hits/remainingindependentlyfromautocounter;FAILEDgradeforballremaininginrobot. Onlyafterpairedrunschooseonefocusedextra calibration ifambiguityremains. No livecountthresholds,shooterRPM/hood/gapchangesorcode/Gitpushduringanalysis. One validgetoutcome per sensorvalleyisnotreliablecountformergedimpacts;prospectivefusedestimatorneedsbothpositiveandempty/partial-volleynegativeexamples.


### Integrated Adaptive-only audit and next build | 26 December 2026
UseragreeskeepAdaptivepracticeuntilvalidationcomplete;wholesaleTeleopREDpromotiondeferred. FullauditinRobot Hardware/CompetitionReadiness/SYSTEM-AUDIT-2026-12-26.md. Implementedshortdrivepausecheckpoint/resume(stoppedoutputs,<=1s),explicitinterruptionlogging,known-lanestrongband-bedcrossing,genericP/Noccupiedbedreturn,oneboundedfeedreloadwithoutinventedexits,andactualbedexitobserverlog. P200/N175,reverse20percent/P400/N500 unchanged.11desktop suites andfullbuildpass;N2bandreplaycounts8728ms. Archived3temporarybenchclassesoutsidecheckout;no userworkorGitpush. Automaticcounterquantityunder-countremainsobservability/validationtask:matchedN2gaps343..916overlapmissedN3gaps417..524;blind+1contradictedbyactualP3auto3/oneFAILED. Newexit_evidence.csvisindependentactualsensorinstrumentation,notafalseclaimofverifiedfusedcounts. Physicalnext4Pthen3Nwithoutsettingschanges.
