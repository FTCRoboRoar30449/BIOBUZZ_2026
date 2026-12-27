# Shot Route intake comparison

## What was observed

The operator saw the Pollen ball reach storage. Inventory stayed at zero and there was no shot. The retained [match log](Match-0-Shot_Route.txt) starts after the event and shows an idle robot with no confirmed balls. No Route CSV existed. The exact sensor transition and A press are not recoverable from this run.

## Verified settings

The original APK pulled before the camera work matches the Dec 21 21:32 deployment with SHA256 95459A6EE6B48F79370E41A7B9A3F2E4915DB5192CBFE68BF045DF107B777342. The deployed replacement is 10E2405EEFEEC974D43B8EB1CE014A76E5EF10E38C2A4D77AA36ACAD1B0FA0E7.

The original and pre-fix IntakeController.update, vote, bedEdges and MechController.serviceIntake had matching DEX instructions. The right arming, trigger, clearing and color read thresholds had changed. Shot Route restores both sides to arm at 50 mm, trigger below 50 mm, clear at 55 mm. An initially blocked side remains unarmed. The later split right threshold remains available to other modes. Color classifier limits and bed distances match the original.

Automatic Pollen gate 0.3100 and REST 0.5267, Nectar timer 1000 ms. Roller and belt 1.0. Rejection 0.60 for 700 ms. Vote 100 ms. Bed arm above 45 mm and detect below 40 mm. Delay 50 ms. Reverse belt 1.0, wheels 0.20, 400 ms. Pollen bed 0.7800 engaged, 0.5400 released. Nectar 0.2900 and 0.4830. Index 250 encoder ticks except at capacity. The pre-shot load remains a separate cycle.

## Side-by-side test

[Replay harness](IntakeReplay.java) ran against the intake class extracted from each APK using simulated values only. Each of 18 cases combines one of two sides, three color IDs and initial distances 28, 50 or 60 mm. Each contains 59 steps, spaced 25 ms apart. The two raw files [original](Replay-Old.csv) and [replacement](Replay-New.csv) matched byte for byte. Column order is side (0 left, 1 right), color, initial distance, time, phase, left armed, right armed, active, Pollen count, Nectar count, roller, belt, wheels, beds engaged, gate open. No actual sensor, mechanism or loaded shot was exercised by this test.

On the next run inspect FIRST/ShotRoute/RR-*-ShotRoute_*.log for button events and the color, transport, delay, reversal and index phases. Stop if the physical inventory disagrees. No manual count or firing bypass was added.
