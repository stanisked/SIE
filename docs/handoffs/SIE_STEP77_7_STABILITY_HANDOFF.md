# Step 77.7 Integrated Motion and Navigation Stability

Four-mission evidence comes from cWagux, xkavDq, BPuxDN and dTHePf.
The local audit is `../step77-motion-audit-20261204/AUDIT.md` relative to the
checkout. Baseline HEAD `eb501f38f53b50a127c70a59d218fe1d4ea2cab5`.
Preserve all original failures and physical evidence.

## A — Remembered effort after overspeed COAST

Commit `625304d5d2e6cfc758329cea6d399bdb2dfee102`. The current recovery
keeps the previous effort in a separate field across COAST. A fresh speed
window can reuse a bounded fraction of the saved effort only when the
existing quantized speed and remaining signed-proof check indicates a
deficit. A sufficient rate holds rolling effort. Overspeed still wins
before the reuse rule is evaluated. The saved value can never raise
the ceiling or extend the recovery or no-progress deadlines. New recovery
clears the value. No traction calibration, watchdog, STOP, BRAKE or latch
change was made.

BPuxDN fixed-input regression remains 120 ms to PWM 235 for the prior
load-recovery candidate. That final recovery had no COAST interval for
the added policy. In dTHePf the right side recorded 225 before COAST,
then 170 on re-entry. At 896.630 s the deficit window measured 0.00990 m/s
with one tick of proof remaining and about 50 ms left in the 450 ms
budget. The compiled reuse decision permits **214** before the existing
5-PWM ramp step, compared with the recorded prior **175** at the first
post-deficit tick. The deterministic native selector rejects reuse with
overspeed, no deficit or sufficient motion to finish proof. The
full-controller synthetic cases exercise forward and both pivot
directions, a speed surge followed by COAST, genuinely returning motion
and persistent stall. This is a fixed-feedback comparison, not a prediction
that earlier physical effort would supply the missing tick.

## B — Autonomous terminal yaw follows the route

Commit `6735b227f351abd6f7187f34ef738925acab0426`. The mission chooses
a viewpoint and requests a plan as before. Once Nav2 returns that plan,
the autonomous provider selects terminal orientation from its final
approach over the existing RPP approach-distance configuration
(0.15 m in the evidence). It preserves the planned positions and logs
the orientation actually sent to FollowPath. Manual orientations stay
under operator control. No endpoint, collision check, reversal STOP,
goal tolerances, speed clamp or Nav2 configuration changed.

Across the four recorded trials, all 27 nonempty paths had a usable
approach. Median old endpoint-yaw mismatch versus the final approach
was 121.7°, 7.5°, 8.8° and 9.4° respectively. Maxima were 135.0°,
23.5°, 43.0° and 24.0°. The candidate removes this nominal mismatch
by construction. The host mock mission executes the real supervisor
and stamped command/UART path. Physical reduction in final pivots
and reversals remains to be tested.

The transport admits up to 300 ticks/s per wheel, jointly scaling
targets to preserve differential-drive geometry. That command limit
is not a measured achievable wheel-speed envelope. The operator
established the active PWM floor and ceiling at 170 and 235.
The four trials do not establish sustainable speeds throughout that
range under varying load. The 100-ms speed window resolves roughly
10 ticks/s per count. At 31 ticks/s, ideal motion gives 13.95 ticks
in 450 ms against 15 required for recovery. This incompatibility
must be considered when evaluating trajectories at the low end.
Do not impose a wheel-speed minimum or increase tolerance
to hide this mismatch. The current fifth-trial candidate limits itself
to selecting a more consistent heading.

## C — Scan-size, TF timing and collision evidence

Commit `f6d2b5bd6e204818ad35c802ac72d2ee48ce3a2f`.
In dTHePf the LD19 SDK 3.0.3 driver published raw LaserScan in
`ld19_sensor` at about 10 Hz. Its first startup header had 502 beams.
In 588 collected scans the counts were 500:7, 501:65, 502:251,
503:230, 504:34 and 507:1. The sole matched mapper pose was for a
501-beam scan. The four explicit Karto rejects were 504, 503,
502 and 502 versus an expected 501. Raw angular increments and
ranges were absent in that run, so the exact driver geometry drift
and the identity of those four rejected scans cannot be recovered.
Changing the transform or padding/truncating beams is unwarranted.
[Karto 2.8.5 validation](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/src/Karto.cpp)

The configured TF queue held one scan. All 16 logged queue-full events
matched observed scan stamps within the logged millisecond precision.
Eviction was 96.7–99.8 ms after observer receipt, near the next
scan. For 15 of 16 the observer later verified input TF after
100.4–151.9 ms, later than eviction. One timed out. This supports
an arrival-versus-transform wait at the one-entry filter. It does
not measure the internal filter scheduling or exact delivery time
in the mapper process. Header stamps are conversion-time host stamps,
not a hardware acquisition clock. Queue overflow and geometry rejects
are separate from SLAM's motion prefilter. With only one associated
pose and unchanged 11 published occupancy maps, the exact rejection
stage for every remaining scan is unknown.
[SLAM Toolbox 2.8.5 scan and queue implementation](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp)

Costmap consumed the same raw scan for marking and finite clearing.
The fourth mission's six RPP collision refusals remain actual
internal collision decisions with insufficient evidence to locate
their sampled cost or physical source. The observer now attaches
angular and timing metadata to the scan journal. On NO_VALID_CONTROL
it offers the latest raw scan, TF availability record, local costmap,
controller-published arc and source stamps to the existing bounded
nonblocking journal. The native arc is optional and may predate the
refusal. The current-pose collision branch can return before publishing
an arc. The record labels its samples as observer context and preserves
UNKNOWN, nonfinite ranges and original times. It applies no changes
to sensor data, costmaps, queue size or navigation protection.
[Nav2 Jazzy collision checker and arc publisher](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp)

## Validation and rollback

Local verification passed 23 native controller/UART cases including
BPuxDN and dTHePf replays. The relevant host suite passed 188 cases,
including mission and odometry replays. The focused run passed 38 cases
including both real DDS fixtures on local ROS 2 Lyrical. The package uses the same UART
owner, command freshness, STOP and physical safeguards.

The current working source and rollback images remain preserved.
The installed load-recovery baseline is source `d13e2b4`, application
SHA-256 `6593b478eac4b6e38d533a26365a939ed7260cbdf417ad037e95b09aa4645c17`.
Step 77.6.5 source `80a4a343` and application SHA-256
`610292d05fd13efb8a7a9de2522bbbc7bf781ed2c529ffc1abb11b9fb5021d80`
remain independently available as in the firmware deployment runbook.
The A candidate is native-software verified and has no built or
approved application image in this turn. No upload or physical
movement was performed.

After review, candidate image preparation and separate operator
authorization, the next physical verification remains the fifth
supervised apartment mission:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Record movement and map growth, remaining reversal/COAST events and
any terminal CTRACE. Keep the independent traction cutoff available.
Electrical measurements can supplement the run if available.
There are no carpet, turn, distance or mission-time exclusions.
ARCH-014 remediation remains PARTIAL and compliance OPEN.

## Graphify provenance

Rebuilt code-only without clustering from the exact integration archive
`f6d2b5bd6e204818ad35c802ac72d2ee48ce3a2f`. The graph has 9,496 nodes and
25,524 edges, SHA-256 `401590cbe62f332a7ef376438c969860414ac4f8233ec851f248fdfc8018bdc2`.
Files changed since the baseline matched Git byte for byte. Local
export `../graphify-step77-stability-f6d2b5bd6e20`. Extraction reported
21 partially parsed files and 62 files without symbols.
