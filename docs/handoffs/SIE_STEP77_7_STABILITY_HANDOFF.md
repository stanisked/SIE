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

## Step 77.7.1 — SLAM observation reliability and firmware preparation

Source `a294645d9be232ae217010aa7b0b3d814ebe0130` updates the
`explore-apartment` mapper input. LD19 SDK 3.0.3 sets beam count from
the number of points in that revolution and divides 2π by count minus one.
SLAM Toolbox 2.8.5 caches laser geometry by frame on first use and
Karto validates subsequent lengths against it.
[LD19 SDK ROS conversion](https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2/blob/v3.0.3/src/demo.cpp),
[SLAM Toolbox mapper input](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp),
[Karto range and raster handling](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/include/karto_sdk/Karto.h).

The driver stays on `/sie/lidar/scan_raw`, which also remains the
costmap input. The integrated node publishes a SLAM-only observation on
`/sie/lidar/scan_slam`. It projects each valid input bin by its declared
angle to the nearest bin of a fixed 501-sample grid (0 to 2π inclusive).
The added angular quantization is at most 0.36° and applies only to
the already quantized driver output. It does not recover pre-binning
device angles. If two returns map to the same bin, the nearer measured
return and its associated intensity are retained. Empty and invalid
bins remain NaN. Karto skips these for occupancy ray tracing. The
original header, frame, range limits and scan period are carried
through. The derived scan has no per-ray timing estimate.
Raw observations retain their original conversion-time stamp
provenance. Costs, collision checks and motion authority are unaffected.

The exploration mapper queue now holds three scans. The 200 ms TF wait
is retained. At the observed ~97–100 ms scan period, two further scans
can arrive during that wait. In dTHePf, 15 of 16 queue-full cases later
had input TF in 100.4–151.9 ms. The queue replay model retains a scan
across those waits and excludes scans without TF or with TF after the
existing wait. This does not predict the executor timing or mapper poses
on Pi. The six native RPP collision refusals remain open evidence.

Verification passed 145 targeted tests, including the BPuxDN and dTHePf
traction replays, the six recorded scan sizes with synthetic ranges,
including obstacle collision in a bin, and delayed/missing TF.
Lyrical LaserScan serialization passed for all six sizes. A raster test
compiled against Karto 2.8.5 preserved UNKNOWN along a NaN direction and
observed FREE along a measured ray. Pi Jazzy runtime verification
remains OPEN. `piecake.local` resolved and SSH refused noninteractive
authentication. The dTHePf mission and CTRACE manifests passed 36/36
and 3/3 respectively. No new sensor capture was needed for the
source-derived input geometry. The original dTHePf ranges remain
unavailable for a measured-range replay.

The Step 77.7 A image was built from exact Git source
`625304d5d2e6cfc758329cea6d399bdb2dfee102`, Arduino CLI 1.6.0,
ESP32 Core 3.3.12, FQBN `esp32:esp32:esp32`, with
`SIE_STEP76_4_POWERED=1` and `SIE_STEP77_6_TRACTION_TRACE=1`.
The application SHA-256 is
`1e6087e5b9444c9388422761e82195ba1393d1fc7f7629a8eb16d486b20b84d8`.
Image provenance, compiler log, disassembly, protocol string check and
uploader are in the laptop deployment package
`$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/velocity_smooth_step77_7_625304d`.
The package manifest SHA-256 is
`8b951cc7190b995a03e8bbad0006db4552fdffb1e417e062b9b3b2ae50c32a54`.
Image inspection verified the same firmware identity and CVEL, CSTATUS,
CARM, encoder and CTRACE operations. The linked 112-byte profile matched
both rollback binaries. The existing UART and physical guards are retained.
Software checks establish compatibility at source and binary level.

Operator upload, only after separate authorization and with traction
power physically disconnected:

```bash
pkg="$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/velocity_smooth_step77_7_625304d"
(cd "$pkg" && sha256sum -c --strict SHA256SUMS.txt) &&
  bash "$pkg/upload.sh" step77-7-recovery "$pkg/application.bin"
```

Rollback images verified against both existing upload manifests (8/8 each).
Use the same traction power disconnection and uploader for either image.

```bash
bash "$pkg/upload.sh" load-recovery-rollback "$HOME/.local/state/sie/evidence/step77_6_load-recovery_upload.3wnWv5/application.bin"
bash "$pkg/upload.sh" speed-hysteresis "$HOME/.local/state/sie/evidence/step77_6_speed-hysteresis_upload.GOW0Mp/application.bin"
```

For the fifth supervised exploration, after separate physical authorization:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

No image was uploaded and no physical motion was initiated.
Graphify was rebuilt from the exact executable archive `a294645d9be2`.
The 9,518-node, 25,571-edge snapshot has SHA-256
`5276c494a6b8caf84eeebed5da151c90c903e28bbfdb6319bc4b233f5a8d1f1b`.
Local export `../graphify-step77-observations-a294645d9be2`.

## 4JVQp6 — LD19 range bound startup correction

Preserved FAIL at `$HOME/SIEE_evidence/sie_exploration.4JVQp6`.
All 28 files passed strict manifest verification. Manifest SHA-256
`b18defdbeb014c9071be0a0ff87aed10630b96cb3b465621e80dec8e32b8b39c`.
This run never reached START, claimed continuous traction or sent motion.
Both serial devices were released and the mapper finalized and exited 0.

The installed LD19 driver declared 25.0 m maximum on all 155 scans.
The previous adapter assumed 12.0 m from the upstream example and
rejected all 155 as `UNSUPPORTED_LD19_SCAN_GEOMETRY`. The angles satisfied
the full-circle check (maximum span residual 3.43e-7 rad), with beam counts
500:5, 501:19, 502:72, 503:55, 504:3 and 506:1. The raw input had
scan-time TF for 154 scans, with one unresolved. The active mapper
published zero maps and recorded no queue drops or Karto size errors.
No derived message reached its filter. The preflight graph shows the
derived BEST_EFFORT/VOLATILE publisher before mapper configuration.
The native mapper subscribes using sensor-data QoS. The run did not
capture live endpoint matching after activation.

Executable `8c3707934c9fe225c765115150d2183efc7818b2` validates finite,
ordered range bounds and carries the original values through. It
keeps the fixed angular layout and NaN semantics. Both autonomous
exploration and the existing motor-off integration now exercise
the same input adapter and TF queue. The startup report records
derived topic publisher and subscriber metadata alongside counts.
Map readiness remains mandatory. Nav2 collision and ESP32 behavior
are unchanged.

Host regressions passed 114/114. An offline replay of all 155 recorded
headers using synthetic missing ranges passed ROS wire conversion.
The evidence contains no original range arrays for those 155 headers.
Pi Jazzy verification remains OPEN because the host refused
noninteractive authentication. With traction physically disconnected, run:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-unified-motor-off
```

The launcher stages the bundle and prints the command for the Pi shell.
The Pi command uses the existing MOTOR-OFF confirmation and disarmed
UART operation allowlist. Verify the printed evidence directory using
`sha256sum -c --strict SHA256SUMS.txt`. Review the derived publisher and
mapper subscriber, normalized scan counts, actual map messages, mapper
log, absence of motion commands and device release before resuming the
fifth supervised mission.
