# Shooter calibration handoff

Prepared 25 December 2026. Repository FTCRoboRoar30449/BIOBUZZ_2026, branch refactor/robot-structure. Base release version-5 is fixed at 5ef8c9fe4ae08d6b66c1a876e3bb1a59b7a059b2. This handoff accompanies the subsequent Pollen intake correction.

## Current status

Use calibration > Adaptive Shot Practice RED for continued learning. The latest installed APK was verified on 23 December with SHA256 1D9A522D92F4FD1D4A12FA694204412EC45C9EDEC5ED71A164ECAD36E3BBE59D. The Hub remained stopped. This handoff does not establish the current robot connection or install a new APK.

The latest patch fixes a false second entrance detection during Pollen storage indexing. Build and sensor replay passed before installation. A physical single-ball retest remains pending. Loaded shooter recovery, scoring and automatic launch counts still require operator confirmation. No drive operation is authorized for autonomous bench testing.

## Latest failure and correction

Session 1798075295235 counted P1 N0 correctly. During indexing a single left entrance sample fell to 42.79 mm and cleared 74 ms later. No second color or bed crossing followed. The queued detection restarted transport and moved the conveyor another 297 ticks including coast. BED_UNCONFIRMED locked RB and shooting. All nine G2 A requests registered and were rejected by the inventory verification gate. There were no confirmed launches, grades or learning updates.

IntakeController now dismisses this narrow case only in practice Pollen indexing. The initial left reading must be at least 40 mm and below the trigger, the right entrance clear, and no earlier crossing pending. The next poll must clear within 150 ms and stay clear for 150 ms before storage finishes. Color, bed activity, invalid bed readings, deeper crossings or sustained blockage preserve the pending detection. INDEX_ENTRANCE_CLEARED records the dismissal. The inventory gate remains active.

The saved 169-sample replay returned READY with one stored Pollen and no repeated transport. AdaptiveRecoveryTest checks the observed case, seven cases that must preserve detection, and a subsequent real ball. AdaptiveShotPracticeRed also explains how to acknowledge a verified inventory lock.

## Operator procedure

1. With STOP pressed, check the beds and clear any misplaced ball. Do not work inside a powered mechanism.
2. Place robot center at Pedro (48, 24), heading 90 degrees, facing +Y, for station 1. Select the physical station in INIT with G1 D-pad left/right. Verify Pinpoint READY and displayed pose. Station selection sets odometry and does not move the robot.
3. Inventory starts at zero on restart. If a ball is already seated, correct its count at rest. G1 D-pad up adds Pollen, right subtracts Pollen, down adds Nectar, left subtracts Nectar. Maximum four total, three Nectar.
4. For empty storage, hold G1 RB and feed one at a time. Wait through storage and verify each count before adding another. Release RB at FULL or lock. Automatic practice Pollen storage defaults to 200 ticks. INIT LB toggles 200 and 250 for that session.
5. If prompted to verify inventory, release RB, check actual counts and placement, then tap and release G1 A at rest. An acknowledgement alone cannot establish that a misplaced ball is stored correctly.
6. With the chassis stationary, storage complete, RB released and shooting area clear, tap G2 A. Either B brakes and cancels. Driving during a shot ends the volley.
7. Review results separately by lane. G2 LB selects Pollen and RB selects Nectar. Tap X for each hit, Y for bounce, D-pad up/down/left/right for long/short/left/right, left stick click for stayed in bed and right stick click for unknown launched result. Release each control between entries. LT undoes the last entry. RT confirms and saves. Wait for saved # before STOP.

G1 sticks drive and turn, LT past halfway limits drive to 35 percent. G1 X/Y manually index Pollen/Nectar at rest. G2 Y during firing ends feed for review. G2 hold the lane bumper and tap up/down to correct inventory or expected review count. Full control cards and special cases remain in the parent driver guide.

## Retained tuning and boundaries

Turret commands are limited to +/-105 degrees. Earlier human direction descriptions conflicted, so preserve the measured encoder and approach compensation in code. Verify the stationary direction check before changing sign conventions. Turret calibration measured 41/41 moves within two degrees. Previous reversal tests were limited to +/-92 degrees, and compensation is not extrapolated beyond that interval. Loaded aiming still needs verification.

V5 practice Pollen storage uses 200 ticks, position P16 at 50 percent power with a check after 400 ms and restores prior tuning. The COMBINED profile starts only at 12.60 through 12.90 V. Pollen PIDF is 3.2 / .125 / 0 / 13.35 and Nectar is 3.2 / .135 / 0 / 13.95 in that profile. Retain the code's fallback and other profiles. Empty combined testing reached both wheel speeds 3598 ms after second-wheel start, and six indexes measured 198 through 204 ticks. These measurements do not validate loaded launch spacing or scoring.

Station 1 historically used about 3035 RPM and 70 degree Pollen hood. Later confirmed outcomes varied with voltage and recovery. Use the model and current logs as authoritative context rather than resetting all stations to that historical example. Mixed loads attempt shared feed when compatible and otherwise fall back to sequential. Driver grading remains authoritative because dip detection missed launches in fast four-ball tests.

## Logs and continued learning

Use the parent doc/controls/Get-AdaptivePractice.ps1 helper to pull the latest session, -Session Session-1798075295235 for the failure, or -All to archive everything. It copies logs without changing live settings. Preserve raw CSVs and the session field review. Pull after an initial one-ball retest, any malfunction, a battery change, or a short group of graded volleys before tuning. Record actual pose, battery change, lane, launched count, score and miss direction. Keep each lane's results separate. Do not train from unconfirmed results or equate a wheel dip with a goal.

The next useful test is one Pollen at station 1. Verify storage gives P1 N0 and READY, then shoot and grade the actual result. After that passes, test two through four Pollen and mixed loads. Check repeated transport, belt travel, commanded versus measured turret angle, voltage minimum, wheel target and actual speed, feed gating, estimated versus observed launches and saved results. Keep the robot stationary while shooting during this phase.

## Files and supporting records

Changed source files are robot/IntakeController.java and robot/AdaptiveShotPracticeRed.java under TeamCode/src/main/java/org/firstinspires/ftc/teamcode. Regression coverage is TeamCode/src/test/java/org/firstinspires/ftc/teamcode/robot/AdaptiveRecoveryTest.java.

Project references are intentionally outside this checkout. Parent .codex/project-vision.md and .codex/hardware-map.md contain decisions and installation records. Parent Robot Hardware/ShotRoute/AdaptivePractice.md describes collection. AdaptivePractice/Session-1798075295235/field-review.md contains the failure analysis. TurretBench/V5.md and NectarBench/README.md contain bench results. Parent doc/controls/controls.md and Controllers-AdaptiveShotPractice.png document both drivers.

Graphify output belongs in the parent graphify-out folder. From this checkout run & ..\.codex\graphify.ps1 update . and use the same wrapper for queries. Preserve the parent references when handing off the workspace. This repository handoff is self-contained operationally, but those raw recordings and diagrams are not included in the Git push.

## Release verification

The previous installation passed the Android debug build and targeted replay checks. Before this handoff push, rerun the Android debug build and whitespace checks. Keep the version-5 tag fixed. The new branch commit contains this handoff and the three source/test changes. The unrelated work/shooter-surface.html remains local and is excluded from this release.

Verification on 25 December completed successfully with :TeamCode:assembleDebug --offline and git diff --check. Existing Java/Gradle deprecation warnings remain. No new physical retest was run for this push.

`nAdaptive RED paired-bed recovery was added for Pollen and Nectar after this handoff. Each requires entrance color, both intake distances clear, fresh transitions on both matching bed sensors and 150 ms of stable paired blockage. See parent AdaptivePractice.md for evidence and limitations. Android debug build and intake regressions passed. Nectar tests use a synthetic lane mapping of the recorded Pollen failure. Physical retesting and robot installation of this change remain pending.

### Dip diagnostics and operator lane confirmation | 25 Dec 2026
Adaptive Shot Practice RED preserves a Pollen speed reference and pending dip across feed pauses no longer than 250 ms. Existing replay and false-exit tests pass, including a new pause/resume case. Recent Pollen CSV replays remain 3/3, 0/0 and 1/1 baseline/updated estimates in sessions 1798243447504 attempts 1/2 and 1798244309564 attempt 2. These replays do not recover the operator-reported missed launches. Do not claim complete automatic counting. Nectar detection thresholds are retained to preserve the successful N2 result. POLLEN_DIP_CHECK and NECTAR_DIP_CHECK record candidate and confirmation evidence, wheel/reference speed, encoder drops, belt travel and acceptance guards.
While firing a single active lane, G2 right stick click explicitly confirms that the currently feeding lane is physically empty. Only use after observing every ball leave that lane. The control requires a live feed anchor and stationary chassis. It sets that lane inventory to zero without inventing automatic dip exits. A sequential volley may then advance using normal aim/speed checks. It grants up to 12 more seconds for completion, capped at 24 seconds from volley start. MANUAL_LANE_EMPTY records accepted or rejected confirmation. During review the same button still means launched with unknown score. Grade all actual results, including missed estimates, then RT save. Manual override with an estimate mismatch excludes timing-based model evidence through the existing reliability checks. Physical validation remains pending.
