# System, data and debugging map

Source links target the pinned Android checkpoint. Query the original graph for symbol/call relationships; use the detailed graph for rationale, gates and evidence links.

| Responsibility | Source / evidence | Important boundary |
|---|---|---|
| Practice orchestration, grading, stations | [AdaptiveShotPracticeRed](https://github.com/FTCRoboRoar30449/BIOBUZZ_2026/blob/6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotPracticeRed.java) | Experimental model updates remain separate from match acceptance |
| Shared mechanism/shot state | MechController, ShootingHelper | Keep drive/aim/speed/feed/inventory ownership explicit |
| Intake transaction | IntakeController, AdaptiveIntakeColor, OccupiedBedArrival | Color confidence is not bed arrival; stored arrival is not launch |
| Turret feedback | TurretController | CW positive, encoder sign negative, actual mechanical clamp +/-105; loaded correction bounded |
| Encoderless candidate | EncoderlessTurretAim | Timing/model prediction cannot measure drift; TEST only |
| Feed recovery | FeedProgressGuard | One retry per lane; no fabricated shot from belt motion |
| Wheel regulation / dip observations | AdaptivePollenSpeed, AdaptivePollenDip and shot helpers | Voltage/feed/load affect dips; merged valleys cannot be split by assumption |
| Learning model | AdaptiveShotModel / saved model-start/end | revision9; confirmed outcomes only; uncertainty/timing truth separate |
| Logging | AdaptivePracticeLog, BuildAdaptivePractice.py | exit_evidence observer added, download inclusion verified in helper |
| Drive safety | DriveOpMode, DriveController, Pedro Constants | Stop drive on invalid pose; preserve bounded storage pause in practice only |
| Vision / seeker | VisionController, BallDetector, Limelight/C270 helpers | Full-field calibration and stale/loss acceptance pending |

## Coupled state sequence

```mermaid
flowchart LR
  Entrance[Entrance distance/color] --> Recognized[Recognized lane + fresh evidence]
  Recognized --> Bed[Corroborated bed arrival]
  Bed --> Storage[Disengage bed / reverse / index]
  Storage --> Inventory[Confirmed stored inventory]
  Pose[Pose + model + voltage] --> Prepare[Turret + hood + wheel spin in parallel]
  Inventory --> Prepare
  Prepare --> Gates[Fresh aim + stable speed + stationary valid pose]
  Gates --> Feed[Owned conveyor forward feed]
  Feed --> Observe[Dips + signed belt + actual bed observer]
  Observe --> Estimate[Estimated launch count]
  Feed --> Recovery[Bounded no-progress reload / reacquire]
  Recovery --> Gates
  Driver[Driver actual launches / scores / retained balls] --> Review[Review + confirmation]
  Estimate --> Review
  Review --> Learning[Eligible bounded model update + backup]
```

## Diagnostic decision order

For a gate jam, check entrance class/vote windows, current pass ID, capacity/route, gate command and storage ownership before adjusting color thresholds. For BED_UNCONFIRMED, compare both actual bed sensors against baseline/arrival/freshness, not just occupied presence. For feed blocked, determine whether aim, speed, pose, inventory, review state or conveyor ownership withheld feed. For a wheel that runs without belt, inspect the gating reason before increasing timeout/power. For undercounts, align independent observer and operator truth; don't force inventory empty. For model misses, first verify pose, station, retained-ball state and measured RPM/voltage before training.

## Controls at the current checkpoint

Driver1 drives; host must not drive. HoldG1RB for intake. At rest G1Up+P,Down+N,Right-P,Left-N correct manual inventory. G1A acknowledges verified inventory lock withRB released. G2A requests a stationary shot; eitherB cancels/brakes. During review chooseP withG2LB,N withG2RB;X HIT,Y BOUNCE,dpad long/short/left/right; left-stick FAILED(retained),right-stick UNKNOWN;LT undo,RT save after all entries. Right-stick during FIRING instead explicitly confirms feeding lane empty: phase matters. Confirm bindings against current source and [controller guide](../doc/controls/controls.md) before instructing drivers.

## Geometry and station labels

Robot-center baseline48,24,90 is not old intake-edge48,0. The14 saved route labels are(48,24),(60,24),(72,24),(84,24),(84,19),(72,19),(60,19),(48,19),(42,19),(42,29),(54,29),(66,29),(78,29),(84,29), allheading90. Labels index a logged pose; they do not imply the shooter only works at discrete points. Fit/interpolation validity still depends on physical coverage.

Dual candidate atstation9(42,19,90): sharedturret23.165deg, individualP21.90/N24.43deg and roughly3081/3267RPM fromrevision6 prediction. This is a historical model candidate, not a physical dual acceptance result. Current revision9 may predict differently.
