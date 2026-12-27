# Graph Report - BIOBUZZ_2026  (2026-12-26)

## Corpus Check
- 182 files · ~190,226 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 18 file(s) not represented in the graph (top: .xml 10, (none) 2, .jar 2)

## Summary
- 2868 nodes · 8057 edges · 168 communities (56 shown, 112 thin omitted)
- Extraction: 83% EXTRACTED · 17% INFERRED · 0% AMBIGUOUS · INFERRED: 1378 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `7258484a`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- list
- Auto_Base
- .main
- VisionController
- FtcRobotControllerActivity
- com.qualcomm.robotcore.eventloop.opmode.Disabled
- com.qualcomm.robotcore.eventloop.opmode.OpMode
- ConceptVisionColorLocator_Circle.java
- .composeTelemetry
- Step
- DashboardLimelight.java
- ShotPlanner
- PostShotReverse
- SampleRevBlinkinLedDriver
- RobotHardware
- com.qualcomm.robotcore.eventloop.opmode.TeleOp
- ThreeWheelTuner.java
- com.qualcomm.robotcore.eventloop.opmode.Disabled
- AdaptiveShotModel
- com.pedropathing.tuning.autotune.Procedure
- SensorColor.java
- MechController
- FtcRobotControllerServiceState
- PermissionValidatorWrapper.java
- Step
- AdaptivePracticeLog
- RobotSetup
- .requestRobotSetup
- ShooterRed
- RobotAutoDriveByGyro_Linear
- PinpointTuner.java
- distanceunit
- FeedProgressGuard
- .serviceContinuousFire
- ThreeWheelIMUTuner.java
- SensorBNO055IMU.java
- TwoWheelTuner.java
- SensorOctoQuadAdv.java
- ShotRouteOpMode
- .handleMechState
- PreloadTrial
- IntakeController
- com.pedropathing.math.Pose
- AdaptiveTurretAim
- Tests.java
- .runOpMode
- AdaptiveIntakeColor
- Result
- ShotRoute
- .pageKnobs
- Phase
- Auto_RedS2
- .requestRobotRestart
- AdaptiveShotPracticeRed
- BenchLog
- UtilityTestHardware
- .onCreate
- .initWifiMute
- .detectDip
- OctoQuadTuner.java
- .runOpMode
- .onOptionsItemSelected
- .logTrialEvent
- State
- Test
- .operate
- .update
- ShotLog
- com.pedropathing.drivetrain.DrivePowers
- TeleopBase
- .init_loop
- Auto_B2_S_F_S_P
- Alliance
- DriveOpMode
- BallDetector
- .onTouch
- Auto_BlueS2
- .runOpMode
- BLUE_A_Shoot_PreL_Park_field
- TeleopBase.java
- OperationStatus
- ShotPractice
- BLUE_S_Shoot_PreL_Park_field
- com.qualcomm.robotcore.hardware.HardwareMap
- DriveStandby
- ShotFrames
- Test
- .updateMechanisms
- Phase
- RobotAutoDriveToAprilTagTank
- State
- ConceptTelemetry
- StrafeTranslational
- TurretController
- ShotPhase

## God Nodes (most connected - your core abstractions)
1. `MechController` - 252 edges
2. `RobotSetup` - 142 edges
3. `TurretController` - 92 edges
4. `VisionController` - 88 edges
5. `ShotPlanner` - 79 edges
6. `Auto_Base` - 65 edges
7. `FtcRobotControllerActivity` - 61 edges
8. `IntakeController` - 59 edges
9. `ShotRouteOpMode` - 55 edges
10. `AdaptiveShotPracticeRed` - 46 edges

## Surprising Connections (you probably didn't know these)
- `AdaptiveShotPracticeRed` --references--> `AdaptivePracticeLog`  [EXTRACTED]
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotPracticeRed.java → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptivePracticeLog.java
- `Entry` --references--> `AdaptiveShotModel`  [EXTRACTED]
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptivePracticeLog.java → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotModel.java
- `AdaptiveShotPracticeRed` --references--> `Selector`  [EXTRACTED]
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotPracticeRed.java → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/RedStations.java
- `AdaptiveShotPracticeRed` --references--> `AdaptiveShotModel`  [EXTRACTED]
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotPracticeRed.java → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotModel.java
- `AdaptiveShotPracticeRed` --references--> `DriveController`  [EXTRACTED]
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/AdaptiveShotPracticeRed.java → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/DriveController.java

## Import Cycles
- None detected.

## Communities (168 total, 112 thin omitted)

### Community 1 - "list"
Cohesion: 0.10
Nodes (6): ConceptAprilTag, ConceptAprilTagEasy, ConceptAprilTagMultiPortal, ConceptAprilTagOptimizeExposure, ConceptAprilTagSwitchableCameras, RobotAutoDriveToAprilTagOmni

### Community 2 - "Auto_Base"
Cohesion: 0.10
Nodes (4): Auto_B1_S_G_P, Auto_Base, Auto_BlueS3, Auto_Red

### Community 3 - ".main"
Cohesion: 0.18
Nodes (4): ShotFeedback, Exit, Trace, CheckAdaptiveFeedback

### Community 6 - "com.qualcomm.robotcore.eventloop.opmode.Disabled"
Cohesion: 0.13
Nodes (6): ConceptExploringIMUOrientation, RobotTeleopMecanumFieldRelativeDrive, SensorAndyMarkIMUNonOrthogonal, SensorAndyMarkIMUOrthogonal, SensorIMUNonOrthogonal, SensorIMUOrthogonal

### Community 7 - "com.qualcomm.robotcore.eventloop.opmode.OpMode"
Cohesion: 0.07
Nodes (6): ConceptBlackboard, ConceptLEDStick, ConceptNullOp, ConceptRevLED, RobotTeleopTank_Iterative, SensorGoBildaPinpoint

### Community 8 - "ConceptVisionColorLocator_Circle.java"
Cohesion: 0.09
Nodes (5): ConceptVisionColorLocator_Circle, ConceptVisionColorLocator_Rectangle, ConceptVisionColorSensor, SensorOctoQuadLocalization, UtilityCameraFrameCapture

### Community 9 - ".composeTelemetry"
Cohesion: 0.11
Nodes (8): Func<String>, Func<String>, Func<String>, Func<String>, Func<String>, Func<String>, Func<String>, Runnable

### Community 11 - "DashboardLimelight.java"
Cohesion: 0.21
Nodes (3): DashboardLimelight, HiveSnapshot, LimelightStream

### Community 12 - "ShotPlanner"
Cohesion: 0.10
Nodes (12): ShooterBlue, Ball, NECTAR, POLLEN, FireMode, SEQUENTIAL, SIMULTANEOUS, FirePlan (+4 more)

### Community 14 - "SampleRevBlinkinLedDriver"
Cohesion: 0.23
Nodes (4): SampleRevBlinkinLedDriver, DisplayKind, AUTO, MANUAL

### Community 15 - "RobotHardware"
Cohesion: 0.11
Nodes (4): ConceptAprilTagLocalization, SensorDigitalTouch, SensorLimelight3A, RobotHardware

### Community 16 - "com.qualcomm.robotcore.eventloop.opmode.TeleOp"
Cohesion: 0.08
Nodes (10): ConceptGamepadEdgeDetection, ConceptMotorBulkRead, ConceptSoundsASJava, ConceptSoundsOnBotJava, SensorHuskyLens, SensorMROpticalDistance, SensorMRRangeSensor, Teleop_MechBlue (+2 more)

### Community 17 - "ThreeWheelTuner.java"
Cohesion: 0.14
Nodes (4): ThreeWheelOffsets, ThreeWheelResolution, ThreeWheelTuner, ThreeWheelTurn

### Community 18 - "com.qualcomm.robotcore.eventloop.opmode.Disabled"
Cohesion: 0.06
Nodes (15): BasicOmniOpMode_Linear, BasicOpMode_Iterative, BasicOpMode_Linear, ConceptGamepadRumble, ConceptGamepadTouchpad, ConceptRampMotorSpeed, ConceptRevSPARKMini, ConceptScanServo (+7 more)

### Community 19 - "AdaptiveShotModel"
Cohesion: 0.13
Nodes (6): AdaptiveShotModel, Correction, Node, PracticeCoverage, ShotRecoveryModel, AdaptiveShotModelTest

### Community 20 - "com.pedropathing.tuning.autotune.Procedure"
Cohesion: 0.15
Nodes (8): ForesightTuner, Direction, FORWARD, REVERSE, MecanumTuner, SpinMotor, PinpointTuner, Tuning

### Community 22 - "MechController"
Cohesion: 0.04
Nodes (16): ShotLoad, MechController, ConveyorType, NECTAR, NONE, POLLEN, MechState, IDLE (+8 more)

### Community 25 - "Step"
Cohesion: 0.06
Nodes (31): Step, BALLS, BEDS, CELLSHOT, COLOR, DEPLOY, DEVICES, DIGITAL (+23 more)

### Community 26 - "AdaptivePracticeLog"
Cohesion: 0.10
Nodes (7): AdaptiveModelStore, AdaptivePracticeLog, Csv, Entry, PracticePose, Tracker, AdaptivePracticeLogTest

### Community 29 - "ShooterRed"
Cohesion: 0.05
Nodes (29): ShooterRed, Ball, NECTAR, POLLEN, FireMode, SEQUENTIAL, SIMULTANEOUS, FirePlan (+21 more)

### Community 31 - "PinpointTuner.java"
Cohesion: 0.13
Nodes (8): PinpointCustomPodScalar, PinpointForwardDirection, PinpointOffsets, PinpointStrafeDirection, PodType, CUSTOM, FOUR_BAR, SWING_ARM

### Community 32 - "distanceunit"
Cohesion: 0.18
Nodes (3): SensorAndyMarkTOF, SensorREV2mDistance, SensorSparkFunOTOS

### Community 34 - "FeedProgressGuard"
Cohesion: 0.21
Nodes (6): FeedProgressGuard, Action, NONE, RELOAD, STOP, FeedProgressGuardTest

### Community 36 - ".serviceContinuousFire"
Cohesion: 0.09
Nodes (3): AdaptivePollenSpeed, HiveGuard, AdaptivePollenSpeedTest

### Community 37 - "ThreeWheelIMUTuner.java"
Cohesion: 0.16
Nodes (4): ThreeWheelIMUOffsets, ThreeWheelIMUResolution, ThreeWheelIMUTuner, ThreeWheelIMUTurn

### Community 46 - "SensorBNO055IMU.java"
Cohesion: 0.07
Nodes (10): SensorBNO055IMU, SensorBNO055IMUCalibration, Func<String>, Func<String>, Func<String>, Func<String>, Func<String>, Runnable (+2 more)

### Community 47 - "TwoWheelTuner.java"
Cohesion: 0.15
Nodes (7): TwoWheelForwardDirection, TwoWheelForwardResolution, TwoWheelOffsets, TwoWheelSetup, TwoWheelStrafeDirection, TwoWheelStrafeResolution, TwoWheelTuner

### Community 48 - "SensorOctoQuadAdv.java"
Cohesion: 0.14
Nodes (5): SensorOctoQuad, OctoSwerveDrive, OctoSwerveModule, SensorOctoQuadAdv, UtilityOctoQuadConfigMenu

### Community 49 - "ShotRouteOpMode"
Cohesion: 0.11
Nodes (4): ShotRouteDrive, Mecanum, ShotRouteOpMode, ShotRouteStationTwo

### Community 53 - "IntakeController"
Cohesion: 0.06
Nodes (5): IntakeController, OccupiedBedArrival, AdaptiveRecoveryTest, OccupiedBedArrivalTest, SeekRecoveryTest

### Community 54 - "com.pedropathing.math.Pose"
Cohesion: 0.08
Nodes (10): Auto_Blue, Auto_BlueS1, Auto_R1_S_G_P, Auto_R2_S_F_S_P, Auto_RedS1, Auto_RedS3, RED_A_Shoot_PreL_Park_field, RED_S_Shoot_PreL_Park_field (+2 more)

### Community 56 - "Tests.java"
Cohesion: 0.11
Nodes (9): Tests, TestsCurve, TestsDriving, TestsHold, TestsInterpolation, TestsLine, TestsLocalization, TestsOdometry (+1 more)

### Community 57 - ".runOpMode"
Cohesion: 0.06
Nodes (13): TelemetryMenu.OptionElement, TelemetryMenu.OptionElement, TelemetryMenu.StaticClickableOption, TelemetryMenu, BooleanOption, Element, EnumOption, IntegerOption (+5 more)

### Community 59 - "Result"
Cohesion: 0.14
Nodes (13): Result, ABORTED, FAILED, HIGH, HIT, LEFT, LOW, MISS (+5 more)

### Community 61 - "ShotRoute"
Cohesion: 0.09
Nodes (8): ShotRoute, Phase, CHUTE, FIRING, GRADE, READY, STOPPED, TRAVEL

### Community 62 - ".pageKnobs"
Cohesion: 0.29
Nodes (3): Getter, Knob, Setter

### Community 63 - "Phase"
Cohesion: 0.15
Nodes (13): Phase, COLOR, DELAY, GATE, INDEX, READY, REENGAGE, REJECT (+5 more)

### Community 65 - ".requestRobotRestart"
Cohesion: 0.14
Nodes (3): Runnable, RobotRestarter, Runnable

### Community 67 - "BenchLog"
Cohesion: 0.07
Nodes (4): UtilityTestGamepad, BenchLog, HiveTestLog, RunLog

### Community 69 - "UtilityTestHardware"
Cohesion: 0.12
Nodes (4): SensorMRColor, SensorTouch, UtilityTestHardware, Device

### Community 75 - "OctoQuadTuner.java"
Cohesion: 0.07
Nodes (14): OctoQuadCustomPodScalar, OctoQuadForwardDirection, OctoQuadHeadingScalar, OctoQuadOffsets, OctoQuadStrafeDirection, OctoQuadTuner, PodType, CUSTOM (+6 more)

### Community 80 - ".logTrialEvent"
Cohesion: 0.10
Nodes (11): BallToShoot, BOTH, NECTAR, NONE, POLLEN, NectarFeed, Action, DONE (+3 more)

### Community 81 - "State"
Cohesion: 0.40
Nodes (5): State, BRAKE, DONE, DRIVE, WAIT

### Community 89 - "Test"
Cohesion: 0.22
Nodes (9): Test, CURVED, DRIVING, HOLD, INTERPOLATION_CURVED, LINE, LOCALIZATION, ODOMETRY (+1 more)

### Community 92 - ".update"
Cohesion: 0.17
Nodes (7): HomeState, FAILED, HOMED, NEEDS_SEARCH, NOT_HOMED, SEARCHING, VERIFYING

### Community 101 - "Alliance"
Cohesion: 0.17
Nodes (5): OdometryPush, MatchState, Alliance, BLUE, RED

### Community 102 - "DriveOpMode"
Cohesion: 0.09
Nodes (4): Constants, HoldTuning, ActiveHold, DriveOpMode

### Community 103 - "BallDetector"
Cohesion: 0.07
Nodes (8): BallDetector, BallType, NECTAR_BLUE, NECTAR_RED, POLLEN, Detection, Comparator<Detection>, Reject

### Community 115 - "OperationStatus"
Cohesion: 0.14
Nodes (14): OperationStatus, CANCELLED, COMPLETED, FAILED, FLOWER_EMPTY, NO_SHOT, NOT_CONFIGURED, NOT_STARTED (+6 more)

### Community 116 - "ShotPractice"
Cohesion: 0.09
Nodes (5): DriveController, PracticeLog, PracticeVolley, Lane, ShotPractice

### Community 148 - "com.qualcomm.robotcore.hardware.HardwareMap"
Cohesion: 0.08
Nodes (13): ForwardBraking, ForwardDeceleration, ForwardTranslational, ForwardVelocity, HeadingBraking, State, BRAKE, DONE (+5 more)

### Community 153 - "Test"
Cohesion: 0.40
Nodes (5): Test, FORWARD, IDLE, LEFT, TURN

### Community 162 - "Phase"
Cohesion: 0.29
Nodes (7): Phase, BACKOFF, HOLD, HOME_BACKOFF, HOME_CENTER, OFF, SETTLE

### Community 165 - "State"
Cohesion: 0.40
Nodes (5): State, BRAKE, DONE, DRIVE, WAIT

### Community 169 - "TurretController"
Cohesion: 0.07
Nodes (4): EncoderlessTurretAim, PreparedTurretAim, TurretController, EncoderlessTurretAimTest

### Community 178 - "ShotPhase"
Cohesion: 0.33
Nodes (6): ShotPhase, AIM, FEEDING, IDLE, RECOVER, SPIN_UP

## Knowledge Gaps
- **171 isolated node(s):** `NONE`, `RELOAD`, `STOP`, `READY`, `COLOR` (+166 more)
  These have ≤1 connection - possible missing edges. (Counts symbols only; 605 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **112 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Work-memory lessons

**Preferred sources** — corroborated by past sessions; start here.
- `ShotRoute` (2× useful, score=1.999598523) _(code changed — re-verify)_
- `ShooterBlue` (2× useful, score=1.998632583)
- `ShooterRed` (2× useful, score=1.998632583) _(code changed — re-verify)_
- `ShotPlanner` (2× useful, score=1.998632583) _(code changed — re-verify)_

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `MechController` connect `MechController` to `Auto_Base`, `VisionController`, `RobotHardware`, `AdaptivePracticeLog`, `RobotSetup`, `ShooterRed`, `.sendField`, `FeedProgressGuard`, `.serviceFlowerShot`, `.serviceContinuousFire`, `.drawCellShot`, `ShotRouteOpMode`, `.handleMechState`, `.dashboardOnly`, `IntakeController`, `AdaptiveShotPracticeRed`, `BenchLog`, `.detectDip`, `.logTrialEvent`, `.operate`, `ShotLog`, `TeleopBase`, `.servoIdx`, `.init_loop`, `.runOpMode`, `OperationStatus`, `ShotPractice`, `DriveStandby`, `RobotSetup.java`, `.updateMechanisms`, `.setState`, `TurretController`, `ShotPhase`?**
  _High betweenness centrality (0.269) - this node is a cross-community bridge._
- **What connects `NONE`, `RELOAD`, `STOP` to the rest of the system?**
  _171 weakly-connected nodes found - possible missing edges._
- **Should `FtcRobotControllerActivity.java` be split into smaller, more focused modules?**
  _Cohesion score 0.03333333333333333 - nodes in this community are weakly interconnected._
- **Why does `RobotSetup` connect `RobotSetup` to `VisionController`, `com.qualcomm.robotcore.eventloop.opmode.TeleOp`, `com.qualcomm.robotcore.eventloop.opmode.Disabled`, `MechController`, `Step`, `.serviceFlowerShot`, `.drawCellShot`, `IntakeController`, `.drawServoLimits`, `.pageKnobs`, `.update`, `.servoIdx`, `.runOpMode`, `BallDetector`, `RobotSetup.java`?**
  _High betweenness centrality (0.106) - this node is a cross-community bridge._
- **Should `list` be split into smaller, more focused modules?**
  _Cohesion score 0.09506531204644413 - nodes in this community are weakly interconnected._
- **Why does `AdaptiveShotPracticeRed` connect `AdaptiveShotPracticeRed` to `.main`, `VisionController`, `com.qualcomm.robotcore.eventloop.opmode.TeleOp`, `ThreeWheelTuner.java`, `AdaptiveShotModel`, `MechController`, `AdaptivePracticeLog`, `ShooterRed`, `BenchLog`, `.init_loop`, `DriveOpMode`, `ShotPractice`, `RobotSetup.java`, `TurretController`?**
  _High betweenness centrality (0.087) - this node is a cross-community bridge._
- **Should `Auto_Base` be split into smaller, more focused modules?**
  _Cohesion score 0.09523809523809523 - nodes in this community are weakly interconnected._