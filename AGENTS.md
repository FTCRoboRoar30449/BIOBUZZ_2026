# BIOBUZZ_2026

The team confirmed that the current V2 [Constants.java](BIOBUZZ_2026/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java) is accurate. Use it as the drivetrain and Pinpoint reference, including both pod offset multipliers.

Read [.codex/project-vision.md](.codex/project-vision.md) before planning or changing robot behavior on `V2`. It records the rebuild goal, milestone order, and decisions still open.

For physical context start with [the robot walkthrough](.codex/robot.md), [the hardware and wiring map](.codex/hardware-map.md), [the field and camera drawings](.codex/field-and-vision.md) and [the team's hardware handover](<Robot Hardware/HARDWARE_HANDOVER.md>). The team confirmed the supplied CAD for the installed layout and V1 for wiring. Treat software choices as open until discussed one subsystem at a time.

Keep all project references here, one level above the Android checkout. Update the relevant files in `.codex/`, `doc/controls/` and `Robot Hardware/` as decisions, controls or hardware change. Preserve original CAD and handover files as sources.

From `BIOBUZZ_2026/`, run Graphify through `& ..\.codex\graphify.ps1`. The wrapper sets an absolute output path for this project. After code changes run `& ..\.codex\graphify.ps1 update .`, check the updated graph with a symbol lookup such as `& ..\.codex\graphify.ps1 def DriveController`, and verify that the checkout contains no `graphify-out` directory or link. The graph, HTML and report belong in the parent `graphify-out/` directory.

Every time a capability is added, check the [F310 driver guide](doc/controls/controls.md) against the active gamepad bindings. Update the affected controller SVG and regenerate its PNG in the same change. Keep each control's tap, hold or analog behavior and any alliance differences visible. Add a separate diagram when Gamepad 2 gets its first binding.

When the user says Version 4 or V4, use the fixed Git tag version-4 at 99bf29a89a615402b3c90b6bab35a0a29b9291cf, even if the branch advances. See .codex/project-vision.md for the deployed APK.
