# Load and shot-count coverage

P = Pollen; N = alliance Nectar. There are13 valid nonempty count combinations and29 loading orders for up to4 total balls with at most3 Nectar. These are planned trials, not completed tests. Current code capacities must also be checked against event rules before competition.

## Execute quickly without confounding the measurements

1. Use the known stationary reference pose first: robot center48,24, heading90. Keep target, hood/RPM model and firmware fixed within a comparison batch. No new host drive commands are authorized.
2. Start from a known empty inventory for a new load-order trial. If reusing leftovers, explicitly record their order/placement as UNKNOWN rather than claiming the planned sequence was reproduced.
3. Hold the implemented intake control and offer balls in the listed order, waiting for each storage completion. Verify physical placement and displayed counts. A storage fault stops that trial; do not continue to fill or shoot from an unverified load.
4. Once storage and flight path are verified, release intake and initiate one stationary volley with the implemented control. Observe actual launches separately by lane and score, including a ball that launched but missed.
5. Preserve every failed attempt and record the exact remaining physical load before clearing. Grade every initially loaded ball, including Nectar that stayed in storage. In current review: G2 LB/RB selects lane, left-stick click means stayed in bed; RT saves only after all entries are filled. Confirm the saved indicator; a button press alone is not proof of save.
6. If every ball has visibly left the currently firing lane but an estimated count remains, the implemented G2 right-stick live-firing empty-lane acknowledgement can supply manual truth. Record that intervention separately; never label it an automatic count success. The button means UNKNOWN outcome in review, so do not confuse phases.
7. Pull after each fault/battery change or a3-5volley batch. Compare matched repeats and include a reference repeat after a battery change. Only after load/order effects are understood, repeat selected cases at other voltage/pose conditions.

## Phased coverage

- CORE: singles, full Pollen, full Nectar and the three full mixed count configurations. These reveal first-ball, close-spacing and lane-transition failures quickly.
- OTHER_COUNTS: complete all13 count configurations before spending time on every order variant.
- ORDER_VARIANTS: complete the remaining permutations, prioritizing alternation and recently failing gate/bed transitions. Include reversed and grouped orders for the same final counts.
- Repeat high-risk failures immediately after a relevant fix, then rerun a known good contrast. Do not rebuild just to change a test order.

## Dip + conveyor fusion evidence requirements

- Separate each lane and feed pattern (P only, N only, dual). Queued opposite inventory and loading order are context, not reasons to disable correction or count evidence.
- Capture belt position at post-load engagement, first actual feed, every impact candidate/confirmation, pause/resume, lane transition and final stop. Count forward travel in the active lane; label reverse, coasting and manual indexing explicitly.
- Calibrate first-ball approach travel separately from later spacing using observed one-ball trials and well-separated verified impacts. Initial travel is not a universal fixed pitch.
- Measure both sharp dips and broader speed-loss episodes against a stable prefeed reference, actual velocity request and voltage. The two motor-derived speed signals share one encoder and are not independent sensors.
- A merged impact may contain multiple balls, but ticks alone do not prove it. Candidate splitting must beat the existing detector on held-out confirmed volleys and reject empty feeding, a single launch from a larger load, stalled/slipping feed, reverse motion, electrical dips and duplicate/stale samples.
- Keep confirmed estimates, uncertain candidates, expected loaded count and manual observed count separate. Do not fill an undercount by returning the initial inventory or assume a successful conveyor command launched a ball.
- Report per-lane event precision/recall when individual exit timing is known and per-volley count error otherwise. Mark timing UNKNOWN when grading provides only totals. Preserve review grades as truth; automatic dips cannot establish goals.
- Run a candidate in replay/shadow first. Before using uncertain merged-impact counts to clear inventory and switch lanes, validate negative controls and real partial-volley cases. Keep the existing explicit manual empty-lane recovery available.

| Test | Tier | Order | Final |
| --- | --- | --- | --- |
| L01 | CORE | P | P1/N0 |
| L02 | CORE | N | P0/N1 |
| L03 | CORE | PPPP | P4/N0 |
| L04 | CORE | NNN | P0/N3 |
| L05 | CORE | PPPN | P3/N1 |
| L06 | CORE | PNPN | P2/N2 |
| L07 | CORE | NNNP | P1/N3 |
| L08 | OTHER_COUNTS | PP | P2/N0 |
| L09 | OTHER_COUNTS | NN | P0/N2 |
| L10 | OTHER_COUNTS | PPP | P3/N0 |
| L11 | OTHER_COUNTS | PPN | P2/N1 |
| L12 | OTHER_COUNTS | PNN | P1/N2 |
| L13 | OTHER_COUNTS | PN | P1/N1 |
| L14 | ORDER_VARIANTS | NPNP | P2/N2 |
| L15 | ORDER_VARIANTS | NPN | P1/N2 |
| L16 | ORDER_VARIANTS | PNP | P2/N1 |
| L17 | ORDER_VARIANTS | NNPN | P1/N3 |
| L18 | ORDER_VARIANTS | NPNN | P1/N3 |
| L19 | ORDER_VARIANTS | NPPN | P2/N2 |
| L20 | ORDER_VARIANTS | PNNP | P2/N2 |
| L21 | ORDER_VARIANTS | PNPP | P3/N1 |
| L22 | ORDER_VARIANTS | PPNP | P3/N1 |
| L23 | ORDER_VARIANTS | NP | P1/N1 |
| L24 | ORDER_VARIANTS | NNP | P1/N2 |
| L25 | ORDER_VARIANTS | NPP | P2/N1 |
| L26 | ORDER_VARIANTS | NNPP | P2/N2 |
| L27 | ORDER_VARIANTS | NPPP | P3/N1 |
| L28 | ORDER_VARIANTS | PNNN | P1/N3 |
| L29 | ORDER_VARIANTS | PPNN | P2/N2 |

Results worksheet: [load-permutations.csv](load-permutations.csv). Existing historical baseline audit: [shot-count-audit.csv](shot-count-audit.csv). No logger/counting code or new binding is enabled by this plan.


## True simultaneous-shot extension

[load-and-feed-modes.csv](load-and-feed-modes.csv) contains29 sequential-reference orders plus22 mixed-order simultaneous candidates:51 total coverage entries. This is a coverage pool, not51 mandatory retests after every patch. Run the smallest relevant contrasts first. Initial dual priorities:1P1N,2P2N,3P1N,1P3N. Then cover1P2N/2P1N and order variants.

The actual model6 frozen-planner scan predicts station9,robot center(42,19),heading90:shared23.165deg,P21.900/N24.430,approx3081/3267RPM. See shared-aim-candidates.csv. These are planned angles, not physical proof of scoring or clearances; do not move the robot automatically from this file. Verify actual model revision/voltage/runtime plan and field clearance. Station1 currently plans mixed shots sequentially. Both motors spinning is not simultaneous firing: require observed overlap and logged feed_mask3/both selected beds, then independent per-lane outcomes.

For dual count validation, account for common voltage dips affecting both wheels and shared belt travel. Each lane needs its own impact evidence; do not turn one lane's shot into two counts because both wheels slowed. Test asymmetric loads to verify the empty lane disengages while the other completes.
