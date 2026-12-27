# BIOBUZZ competition handoff - 27 December 2026

This branch is a **portable parent workspace**, not the Android code branch. It publishes the plan, Graphify code graph, a deeper evidence-linked knowledge graph, hardware/controls references, and raw test records for the next agent.

**Code checkpoint:** [`6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca`](https://github.com/FTCRoboRoar30449/BIOBUZZ_2026/commit/6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca) on `refactor/robot-structure`. Competition: **4 January 2027**, full-field access available. Current mode: **Adaptive Shot Practice RED**. Match TeleopMech RED promotion is deliberately deferred until practice validation passes.

Start with [START-HERE](handoff/START-HERE.md), [current status](handoff/CURRENT-STATUS.md), [milestone plan](handoff/PLAN.md), [system map](handoff/SYSTEM-MAP.md), and [evidence ledger](handoff/EVIDENCE.csv). Use [NEXT-AGENT](handoff/NEXT-AGENT.md) as the continuation prompt. [Canonical roadmap](.codex/competition-readiness.md) and [audit](Robot%20Hardware/CompetitionReadiness/SYSTEM-AUDIT-2026-12-26.md) retain the original detailed history.

## Recreate the workspace

```powershell
git clone --branch handoff/2026-12-27 --single-branch https://github.com/FTCRoboRoar30449/BIOBUZZ_2026.git BIOBUZZ-workspace
Set-Location BIOBUZZ-workspace
git clone --branch refactor/robot-structure https://github.com/FTCRoboRoar30449/BIOBUZZ_2026.git BIOBUZZ_2026
git -C BIOBUZZ_2026 checkout 6baeeea2bb89e68e82df6fcf38a2f6dfa05cd4ca
```

Read parent `AGENTS.md` before code work. Parent references and `graphify-out/` must stay outside the child Android checkout. The pinned checkout starts detached; create a working branch before code changes. Do not initialize a new learning model over the robot's persisted revision 9 without backing it up.

## Knowledge graphs

- [Original Graphify report](graphify-out/GRAPH_REPORT.md), [code graph JSON](graphify-out/graph.json), [interactive code graph](graphify-out/graph.html).
- [Detailed knowledge graph guide](knowledge/README.md), [offline interactive viewer](knowledge/index.html), [merged JSON](knowledge/deep-graph.json), [GraphML](knowledge/deep-graph.graphml), [semantic-only graph](knowledge/semantic-graph.json).
- Download or clone this branch and open the HTML locally; GitHub's file preview does not execute interactive HTML. The detailed viewer embeds its data and needs no external library/network.
- The original graph's `built_at_commit` is older than the code checkpoint. The 27 December wrapper refresh reported **no differences in 200 scanned files**. Original metadata is preserved rather than rewritten; [refresh log](handoff-graphify-update.log), [source checksum manifest](evidence/code-source-manifest.json), and [snapshot](evidence/snapshot.json) document this limitation.

## Evidence and limitations

[Raw text/log archive](evidence/robot-hardware-text-logs.zip) contains Adaptive session CSV/JSON (including model-start/end), historical calibration records, build logs and analysis programs. [Archive manifest](evidence/archive-manifest.json) lists paths/checksums. Extract it at this workspace root to restore original `Robot Hardware/...` paths. Controller diagrams are directly browsable under [doc/controls](doc/controls).

APKs, CAD STEP sources and high-volume image captures are inventoried with hashes in [omitted binary sources](evidence/omitted-binary-sources.json); they are **not included**. Source-built APKs can be rebuilt. Ask the team for original CAD/image evidence if a task depends on it. No image interpretation is claimed from filenames. Private Graphify caches, interpreter/root pointers, machine credentials, build directories and the untracked user `work/` folder are excluded.

**Do not call the robot competition ready.** Eleven desktop suites and the Android build passed at the checkpoint; the newest integrated fixes and actual-bed exit observer still need physical validation. The live automatic launch count remains an estimate. A dip is not a scored ball, and belt travel is not proof of launch. Final APK install succeeded, but final APK pullback verification was unavailable after disconnection.

Historical documents contain superseded settings and older no-Git restrictions. Current values and authorization are in [CURRENT-STATUS](handoff/CURRENT-STATUS.md) and [snapshot](evidence/snapshot.json). Read chronological notes as history; do not treat every old experiment as an active default.
