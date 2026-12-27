# Integrated Adaptive RED audit - 26 December 2026

Stay on Adaptive Shot Practice RED until physical validation passes. Do not promote experimental behavior wholesale to TeleopMech RED. No Git push is authorized.

## Current test configuration
Pollen storage index200 ticks; Nectar175. Shooter reverse commands both-20%; Pollen reverse400ms,Nectar500ms. Existing hood/RPM model retained; latest confirmed learning revision9. Encoder feedback remains enabled in practice; encoderless mode is a separate unaccepted candidate. No host drive or firing test performed.

## Findings and disposition
| Problem | Evidence | Change / remaining validation |
|---|---|---|
| Empty entrance caused COLOR_TIMEOUT | Empty left/right class0 distance contacts in1798347942734/1798349191774 | Distance-only contacts provisional; no logical pass/count/timeout.60s empty/various-contact replays pass. |
| Real Nectar ignored after previous ball |1798350332397 N2 class2 repeatedly but READY/gateclosed | Fresh recognized color can queue after quiet evidence even if rawdistance neverclears. Storage owns belt/gate untilcomplete. |
| Phantom next ball during storage |1798350924648 unknown-distance rebound queued COLOR; unintended2688 forwardticks | Provisional crossings cover READY AND storage. No old storage-bed motion as newarrival. Recorded replay passes. |
| Glancing Nectar lost across distance gaps |1798352322171 hue56.59/55.68,286msapart |400ms qualified-evidence window, unknown gaps abstain; conflicting/stale evidence resets. Roller-only120ms capture on close entrancepair,onepersecond; bothballtypes. PhysicalN3subsequentlypassed. |
| Covered Pollen bed never rearms |1798353375978 P3 physicallyinside,baseline6/6->34/34->6/6,zeroedges | OccupiedBedArrival needs recognizedlane pluspairedmovementandstablefreshreturn. SharedP/N; static/invalid/one-sidedreject. ReplayconfirmsP3exactlyonce. |
| N2 crosses from40..45mm baseline but no edge |1798354722537 Nleft44->6->38.7;partner65->52->40.7,validNcolor | New-pass band arming only with strongdrop,matchingrecognizedlane,twoobservations,validnearpartner. Replaycounts8728msbeforeoldBED_TIMEOUT. No globalbedthresholdincrease. |
| Storage aborted by unrelated drive safety stop |1798354502259 reverse18750ms,PAUSE/IDLE19192ms,countN3retained | Drive stillstops immediately. Adaptive storage motoroutputsstop; transaction/timers retained for shortpause<=1s. Healthyloopresumes remainingphase;longinterruption faults and requiresphysicalinventoryverification. Brake/STOP cancels; no shooting on badpose. Newexactpause reasonslogged. |
| Turret cannot recover after initial feed |1798351342606 cmd20.13,drift+2.19 after2N;historicalfeedanchorblocksalltrims | PermitboundedP/Ncorrectionwhenbeltstopped;engagebeds150msbeforemotion;freshencoder/acquisitionlimitsretained. Recordedcorrectionrequested9624ms;24angles/signcasespass. No tolerancewidening. Physicalall-angle acceptancepending. |
| Ball remains at throat despite belt moving |1798354288167 actual3P/auto3,oneFAILEDnearshooter;beltcontinues>3000ticks | FeedProgressGuard:900ms actualforwardfeedwithoutnewexit plus>=2pitches;one existingpreloadreverse/re-spin/reacquire perlane,thenstopifstillnoprogress. Inventory/exitsneverinvented. Practiceonly;physicalvalidationpending. |
| Shot undercount differs from true failed delivery |175profileP4actual4/auto3;N3actual3/auto2;200profileP4actual3/auto3 | Keepconfirmedtruthseparate. Blind+1 orinitialloadcompletion fails negativecontrol. CorrectN2singlelaunchinter-dipdistances343..916 overlapundercountedN3intervals417..524:onefixedbeltmultipliercannotresolveit. |
| Missing independent evidence for fused counter | Existing firing p_bed/n_bed fields are servo commands | New exit_evidence.csv readsactualselectedlane beddistances every120ms,alongsideRPM,targets,wheel/beltencoders,forwardmask,voltage,counters,readcostandloopstatistics. Observerdoesnotchangecounts. Downloadhelperupdated. Neednewloggedpartial/fullvolleystotestspatialpassagevsmergedimpacts. |
| Reverse travel could support legacyN dip | beltMovedEnough usedabs(delta) | Requirepositiveforwardtravel. ExistingPpathalreadyrequiredsignedtravel. No counterquantityrelaxation. |

## Regression verification
All11desktop suites passed: color, dip false-positive/rearm, speed limits/dwell, journal, intake/recovery/232arrivalcases, learning, feedback/CSV, encoderless timing, boundedfeedrecovery, occupiedbed, seeker. Source and APK build pass. Recorded replay programs and logs live in ShotRoute/TurretBench/Retune-2026-12-26. These tests prove control logic, not physical success of a counterfactual motor movement.

## Cleanup and promotion
Archived three temporary bench files outsidecheckout in TurretBench/Retune-2026-12-26/retired-source: PollenFeedbackPulse.java,TurretRetuneBench.java,ShootingBenchState.java. Their source is preserved. No user work/ folder changes. Retain requiredcalibrationhelpers,tests,acceptedmodel/logs. Match promotion waits for a complete4P+3N+mixed sequence on currentpracticebuild,includinga deliberatepartialvolley/heldballnegativecountercase. Encoderless andmovingfire remain unvalidated; do not remove drive/aiminterlocks to claim readiness.

## Next efficient physical run
From emptyrobotstation1(48,24,90),collect4P,verifycountandfinalplacement,thenfireatrestwithclearpath andgradeeveryballincludingFAILEDforretainedballs. Repeat3Nsamebuild. These two runs covernewstorageconfirmation/interruptionhandling,feedretry,aim/RPMrecovery,and actualpaired-bedexitobservations. Report any PAUSED/ABORTED storage state beforefiring. No newRPM/hood/gap tuningduringthispair. Need actualbeddata to validate a higher-count fused detector; currentlivecounter is still an estimate and automatic missed-launch recovery is not claimed solved universally.
