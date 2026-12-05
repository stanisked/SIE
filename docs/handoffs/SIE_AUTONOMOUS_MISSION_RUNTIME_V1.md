# SIE Autonomous Mission Runtime v1

## Step 80 spatial experience checkpoint · 2026-12-05

Seventh mission `r4F1gY` remains `PASS / OPERATOR_CANCELLED`, `EXPLORATION_INCOMPLETE`. Step 80 adds an opt-in maneuver experience and departure strategy candidate. The existing NavFn + RPP runtime profile remains the default. State Lattice + reverse-capable RPP is an isolated verification profile. Pi Jazzy plugin results and physical acceptance remain open. ARCH-014 and all existing physical protections apply. [Evidence and Jazzy procedure](SIE_STEP80_SPATIAL_EXPERIENCE.md)

**CURRENT CHECKPOINT — 2026-12-04, Step 78.** FACT: Phase A physically accepted for supervised manual DIRECT PWM recovery: seven motion blocks, seven confirmed stopped states and new command epochs, no ESP32 reboot, final STOPPED and UART released. This is not collision-avoidance acceptance. Phase B executable `a7896c3e527bb2756027fc2a031bdc4d47068e12` is published and software verified (212 host tests, 3 real DDS/mock-UART tests on Lyrical); Pi Jazzy and sixth supervised autonomous exploration remain OPEN. Reuse installed Phase A image SHA-256 `e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`. Next: the Jazzy mock-UART fixture via `piecake.local`, then separately authorized `explore-apartment` with `motion_recovery_capability=true`. No new calibration, traction parameters or firmware change. [Autonomous recovery handoff](SIE_STEP78_AUTONOMOUS_MOTION_RECOVERY.md) · [Manual acceptance and evidence](SIE_STEP78_MANUAL_MOTION_RECOVERY.md).


**Historical Step 77.7.1 preparation (superseded by current checkpoint).** Autonomous exploration uses a geometry-consistent SLAM-only scan and a three-entry TF queue. The Step 77.7 A application image is built and its rollback verified. The first Pi startup failed on the driver range-limit assumption; the correction passed motor-off on Pi, and the fifth powered mission ended with LEFT BREAKAWAY_NOT_FOUND. Step 78 addresses recovery rather than repeating that trial. [Evidence, deployment and rollback](SIE_STEP77_7_STABILITY_HANDOFF.md#step-7771--slam-observation-reliability-and-firmware-preparation)


**DECISION — OWNER_APPROVED, 2026-12-04.** Deliver an integrated mobile
MVP that explores accessible apartment space under one operator session
authorization and saves a unified spatial map. Precision Approach,
manual navigation and diagnostic modes remain engineering tools. They
are not prerequisites for developing the autonomous mission.

Executable commit `290f30c242d80d266e1485ee209a226a105ed378`.
Previous executable baseline `58b9a39eef053fc90fd525a885ef0d8e24181c61`.

## Runtime and completion

The existing live launcher starts LD19, UnifiedUart wheel odometry,
SLAM Toolbox and Nav2. World State Manager owns the current observed
mission map and the fresh stamped localization used for decisions. This
scope does not change canonical spatial fact admission. Task Evaluator
finds free cells adjacent to unknown space in the component connected to
the robot. Decision Engine selects candidates in that component and the
R38 provider submits them to the existing session supervisor. Nav2
decides actual route feasibility and retains collision protection. No
additional UART owner or actuator bridge is introduced.

Failed plans and recoverable execution outcomes leave other candidates
eligible. Exhausted failed candidates can be reevaluated after a new map
observation. Changing map content triggers a new frontier evaluation.
Transient localization loss waits for fresh localization. Active
feedback loss retains priority STOP, terminal action confirmation and
quiet encoder settle before another goal. Old paths and velocity commands
are never replayed.

Completion requires no frontiers in the connected observed free
component and no open map boundary on that component. When a goal has
been issued, completion also needs a newer map observation. Planner
rejections alone leave the mission waiting. Remaining unknown cells
outside the connected region are reported with the map. This does not
prove those areas are physically inaccessible. If all observable
frontiers remain unresolved, the mission reports incomplete progress.
New viewpoint policies may be needed if early physical evidence shows
that the present frontier goals are unsuitable near doors or walls.

The runtime exports the latest original occupancy grid as
`unified_occupancy_grid.json` after STOP and device cleanup, including
partial maps on cancellation when available. `qualification.json`
distinguishes mission outcome and map export from execution and
cleanup. Evidence is stored in the printed private Pi directory.

## Focused Jazzy verification

With traction power physically disconnected and domain 198 unused on
the Pi, run from the updated laptop checkout:

```bash
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198
```

This stages an isolated source archive with a verified digest. The Pi
runs real DDS TF and synthetic action fixtures plus the mission and
execution regressions using mock UART. It accesses no sensors, serial
ports or actuators. On the laptop, the multi-room scenario exercises
production R38, the session supervisor, stamped velocity handling and
UnifiedUart with simulated maps, localization, Nav2 actions and device
feedback. It covers sequential goals, initial localization absence,
plan rejection, FollowPath abort, successful recovery, completion and
export. Separate cases cover cancellation and refusals that must not
imply mission completion. NswWDh was replayed from its verified original
UART frames in the full local regression suite.

## First supervised apartment trial

Obtain separate authorization for a powered trial. Arrange an
independent traction cutoff within reach and inspect accessible rooms
and doorways for hazards, especially objects below the LD19 scan plane.
Use the current firmware, traction settings, calibration and Nav2
configuration. Select the mission by invoking:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

The same interactive session initializes the stack and offers START
for the single powered-session authorization. Thereafter the operator
observes the mission and uses STOP or CANCEL if needed. No per-goal
coordinates or approvals are required. If a hardware fault prevents
safe continuation, use the independent cutoff. At the end, verify the
recorded STOP and cleanup, read the reported mission status and review
the exported map against the accessible rooms. Preserve the printed
evidence directory and its checksum manifest.

No Pi deployment or powered trial has been executed for this revision.
Physical stopping, below-plane observability and apartment coverage
remain unqualified. ARCH-014 remediation is PARTIAL and compliance OPEN.

## Local verification and Graphify

On ROS 2 Lyrical, 182 regression and mission cases passed, including
the verified NswWDh replay. A separate staged-source run passed all 33
Jazzy-targeted cases locally, including two real DDS fixtures. It overlaps
the regression suite. Shell syntax and Git whitespace checks passed.

Graphify was extracted from an archive of the exact executable commit
above. The code-only graph has 9,451 nodes and 25,407 edges.
SHA-256 `2cbdfae7cc54e3e5b889644814304bfab4543ac9d1c220ad290bd7199615d340`.
All 11 changed files matched Git byte for byte. The extractor reported
21 partially parsed files and 62 files without symbols. The local export
is `../graphify-mission-v1-290f30c242d8` relative to the repository.

## First physical trial and viewpoint correction

Operator-reported Pi Jazzy preflight passed 33/33 tests in 12.91 s with
4/4 checksums. Physical evidence `sie_exploration.cWagux` verified locally
36/36. Manifest SHA-256
`0d3512f87f890c7fc457d6eaa2e9be9ec7358032bab12ab14e77e784a10578b9`.
Preserve the original PASS for clean session execution and
OPERATOR_CANCELLED as the mission outcome. No apartment coverage was
qualified.

### Correlated timeline

Times are seconds since the first plan request. Pose and path coordinates
are in map metres. Headings are radians.

| t | Initial XY / yaw | Goal XY / yaw | Path poses | Result | Post-STOP XY / yaw | CVEL ACKs / reversal STOPs |
|---:|---|---|---:|---|---|---|
| 0.000 | 0.000, 0.000 / 0.000 | 0.167, 0.050 / +1.571 | 0 | NavFn 208 | No motion action | 0 / 0 |
| 0.008 | 0.000, 0.000 / 0.000 | 0.117, 0.100 / 0.000 | 5 | Succeeded | 0.112, 0.081 / +0.063 | 62 / 3 |
| 8.716 | 0.112, 0.081 / +0.063 | 0.167, 0.150 / −1.571 | 3 | Progress failure 105 | 0.178, 0.184 / −1.684 | 137 / 5 |
| 23.422 | 0.178, 0.184 / −1.684 | 0.267, 0.200 / −1.571 | 3 | Succeeded | 0.269, 0.186 / −1.491 | 112 / 1 |
| 32.833 | 0.269, 0.186 / −1.491 | 0.317, 0.200 / −1.571 | 2 | Progress failure 105 | 0.339, 0.168 / −1.424 | 151 / 5 |

Every returned path ended at its requested XY and yaw. Goal distances
were 0.050–0.175 m. Initial bearings to the final two goals were
+10.4° and +15.8°, while the requested terminal yaw was −90°. The
failed goals ended with Goal Checker XY errors of 35.5 and 33.0 mm.
The successful Goal Checker decisions recorded 19.0 and 12.8 mm. These
are localization-derived measurements.

All 669 Nav2 publications matched callbacks by source stamp and all 462
CVEL ACKs matched source publications. Across active goal windows median
publication spacing was about 66.7 ms and ACK spacing 67.5–71.9 ms.
Some between-ACK intervals approached one second during direction
transitions. Median publication-to-callback and publication-to-ACK
latencies were 0.971 and 18.697 ms. UART reported no transaction errors.
All four windows contained positive and negative Nav2 angular commands.
The device logged 14 direction-transition STOPs and 13 reversal rearms.
Nonzero encoder delta signs changed on both wheels, with right/left
switch counts by goal of 1/3, 3/3, 1/1 and 4/4. The post-goal cumulative
R/L totals were 156/137, 33/524, 167/601 and 283/697. Controller audits
showed signed PWM spanning −226 to +235 right and −235 to +230 left.
The audits are intermittent, so individual perceived jerks cannot be
assigned to specific PWM transitions.

The short paths and frontier-normal terminal headings gave Nav2
alternating steering and rotation demands. UnifiedUart's essential
STOP/settle/rearm response segmented those demands. The logs support
this interaction as the cause of the recurring interrupted turns.
UART transport failures and jumping map localization have no recorded
support. The 17,404 logged map-to-odom transforms were all identity.
Odometry reported 2.606 m of accumulated absolute wheel-derived travel
and 17.328 rad of accumulated absolute heading change, but maximum
net displacement from startup was only 0.393 m.

### Waiting and map progress

The final stamped map pose was (0.338680, 0.168405, −1.423745).
It remained unchanged in the trace through the approximately 279 s
wait. The final exported grid projects that pose to cell [25,54], value
−1. Its occupancy payload and origin exactly match the initial grid.
The old evaluator discarded any start whose occupancy was not zero,
which reproduces the persistent wait with the recorded pose and grid.
There are 2,748 valid encoder estimates after the last post-STOP pose
and no interval or sample refusals in the whole run. The old combined
status did not record its first trigger or the exact intermediate grid
at that instant.

The 101 × 202 grid at 0.05 m retained 1,419 free, 85 occupied and 18,898
unknown cells. The 69 map messages and 3,440 scan-time map-chain
lookups establish publication and transform availability. The log
records one verified mapper pose and 52 queue-full messages. The
first and exported maps show zero net cell change. Intermediate
occupancy payloads and per-goal frontier revisions were not saved.

Configured SLAM Toolbox had a 0.50 m travel threshold and precise
heading checking disabled. In the 2.8.5 source that branch uses
`dist² < 0.8 × minimum_travel_distance²`, equivalent to about
0.447 m here. The measured maximum net displacement of 0.393 m is
below that prefilter cutoff despite substantial accumulated turning.
This explains why continuing to turn in place would not grow this
map under the recorded motion. It cannot identify the outcome for
every individual scan. [SLAM Toolbox 2.8.5 scan prefilter](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp)

### Correction and verification

Executable `3f6f3e3e0bb174f85c3e706973ed7f2db4ede375` ranks
observed-free viewpoints using frontier-group information, grid
clearance, standoff and turn cost. Existing mapper travel distance
and Nav2 lookahead are soft scoring references. Short and turning
routes remain eligible. The goal yaw follows the bearing to the
viewpoint, replacing the arbitrary neighboring UNKNOWN cell normal.
Nav2 remains responsible for actual planning and collision checks.
No pose, cell, map or collision rule is overridden.

When fresh localization falls in a nonfree map cell, the mission
offers observed-free candidates to Nav2 without inferring connectivity
or completion. Missing/stale encoder feedback and missing stamped
map transforms are reported separately. New goal records include
map revision digest, pose stamp, start cell occupancy, selected
viewpoint and its frontier. The recorded-grid replay proposes a
0.527 m initial goal and a 0.623 m candidate from the final UNKNOWN
start. These are selection results, not planned or driven routes.
Recoverable failures still require fresh feedback and the prior
STOP/action ownership contract. There is no attempt or mission limit.

The local suite passed 184 cases, including exact cWagux map replay,
NswWDh UART replay and simulated multi-room execution. Firmware,
controller, mapper and traction parameters are unchanged. The next
supervised trial uses the same exploration launcher and must establish
sustained motion and actual map growth before physical MVP acceptance.

The focused local ROS 2 Lyrical run passed 35 cases in 13.54 s, including
the replay and two real DDS fixtures. It overlaps the main suite.
Graphify from the exact executable archive contains 9,465 nodes and
25,435 edges, SHA-256 `7a1b1964564bc04312f5f53c578979e89be93d64c6333f4c5c3a743ec2a053a4`.
All six executable/test changes match Git byte for byte. The local
export is `../graphify-exploration-viewpoints-3f6f3e3e0bb1` relative to the repo.
Extraction reported 21 partially parsed files and 62 files without symbols.

## Second physical trial and fault shutdown

Original evidence `sie_exploration.xkavDq` verified 36/36. Manifest SHA-256
`9ca3d301bfa346c8497acc8814fc1f4c2e6bd7fd7d8f1191f1e0e3d853970c5e`.
Preserve the original terminal FAIL, sample 4787, and all prior runs.

| Measure | cWagux | xkavDq |
|---|---:|---:|
| Requested goal distance | 0.050–0.175 m | 0.347–0.610 m |
| Net odometric XY at last valid sample | 0.378 m | 0.405 m |
| Maximum odometric distance from start | 0.393 m | 0.506 m |
| Accumulated absolute wheel-derived travel | 2.606 m | 2.251 m |
| Accumulated absolute wheel-derived heading | 17.328 rad | 7.934 rad |
| Successful FollowPath / aborted / interrupted | 2 / 2 / 0 | 2 / 3 / 1 |
| Planner failures | 1 | 0 |
| Reversal STOP / reversal rearm | 14 / 13 | 18 / 15 |
| Observed map publications / verified mapper poses | 69 / 1 | 26 / 2 |
| Observed free area change | 0 m² | +6.24 m² |

The second run grew the grid from 97 × 202 to 109 × 203 cells at 0.05 m
resolution. Free cells increased 1,453 → 3,948, occupied 82 → 272, and unknown
18,059 → 17,907. Free area increased 3.63 → 9.87 m². The connected free
component represented in the goal records increased 1,146 → 3,517 cells
(about +5.93 m²). The grid origin shifted 0.541 m along X and the footprint
of the grid expanded, so raw count differences do not identify per-cell
transitions. The revised map was first used for goal 3. The last three
goals used the same map digest and the same start cell. Mapping growth
was observed locally. Apartment or room coverage is still unqualified.

Times below are relative to the first plan request. All six plans
succeeded. The fifth abort was native RPP collision detection. The
second and fourth aborts were progress failures.

| Goal | t (s) | Target XY (m) | Range (m) | Path poses | CVEL ACKs / reversal STOPs | Outcome |
|---:|---:|---|---:|---:|---|---|
| 1 | 0.000 | 0.256, −0.412 | 0.485 | 20 | 65 / 4 | Success |
| 2 | 8.844 | −0.044, −0.012 | 0.511 | 21 | 135 / 7 | Progress failure 105 |
| 3 | 25.075 | −0.285, 0.238 | 0.347 | 14 | 46 / 3 | Success |
| 4 | 31.009 | −0.035, 0.788 | 0.610 | 26 | 16 / 4 | Progress failure 105 |
| 5 | 35.435 | 0.015, 0.738 | 0.571 | 23 | 4 / 0 | Collision 106 |
| 6 | 36.523 | 0.015, 0.638 | 0.492 | 20 | 7 / 0 | Controller fault |

Longer viewpoints produced genuine map growth and less cumulative
rotation. Reversal interruptions increased. Goal 2 sought a direction
about 170° from the robot heading after goal 1. Goals 4–6 differed by
only 7–16 cm while probing much the same approach on the unchanged map.
All 273 CVEL ACKs match source publications. Their median
publication-to-ACK latency was 18.58 ms. Goals 5 and 6 only admitted
zero-linear, negative-angular targets. The sixth goal did not drive a
straight segment before faulting.

### Controller fault versus host error

After goal 5 settled at epoch 78, CARM opened epoch 79. At sample 4782
the totals were R=1119, L=2883. The sixth goal delivered seven targets,
from R/L −31/+31 to −59/+58 ticks/s. At the final active CSTATUS
(device 3,909,098 ms), right applied PWM was −235 and measured speed
−99.995 ticks/s. Left applied PWM was +235 with measured speed zero.
The target had not expired (device deadline 3,909,294 ms).
At sample 4787 (device 3,909,171.880 ms), R=1094 and L=2885 and the
controller reported FAULT with the fault bit set. No overflow or
steered safety latch was reported. This is a genuine device latch
during a commanded turn with inadequate measured left-wheel
breakaway. A physical obstruction, drivetrain/load asymmetry or an
encoder measurement issue is not isolated by the available data.

The firmware requires 15 signed ticks of startup proof and has a
450 ms breakaway deadline. Left accumulated only +2 ticks in the
recorded command interval. The operator then read `CSTATUS_V1` from
the still-latched controller. Response code 200, boot
`16E7E972659F2182`, epoch 80, reason `BREAKAWAY_NOT_FOUND`, wheel
`LEFT`, fault time 3,909,149 ms. The timestamp is between the last
active status and sample 4787. The snapshot reports left STARTING,
PWM +235 and 460 ms without startup proof. Right was RUNNING at
PWM −235. Both applied modes were BRAKE in the readback. This is
controller-reported output state. The original journal has no
post-fault CSTATUS. The supplementary readback is operator-provided,
saved on Pi at
`/home/elwis/.local/state/sie/evidence/xkavDq_fault_readonly.vuD9v9`.
Unattended Pi SSH was refused, so the pasted readback was matched to
the verified original journal by boot, epoch and device time.

There was a separate execution-policy defect. If the worker STOP RPC
raised, the goal attempt did not explicitly clear the previous STOP
proof. The final report therefore reused the preceding settled epoch
78 even though this goal armed epoch 79. The report's cleanup
acknowledgement cannot establish a fresh host STOP for goal 6.
Firmware FAULT commands BRAKE, while process exit and device release
were independently recorded. Physical stopping was not independently
verified by these journals.

### Correction and next trial

Executable `451fb3ab0c50a8951cc34c99ea053bb16033abb4` invalidates the old
STOP proof before requesting a fresh STOP. If the worker refuses the
normal RPC, the existing owner runs priority STOP-only emergency cleanup
before action cleanup. The report records the distinct emergency STOP
acknowledgement and terminal CSTATUS fault state. The firmware preserves
the latch reason when STOP arrives in FAULT. The fault still terminates
the mission and no code clears a latch or rearms from a fault.

Mission ranking softly de-prioritizes viewpoints near a failed goal or
the last successful leg's start on unchanged map content. Such
candidates remain eligible as alternatives. Replay from the sixth
start replaced a candidate 0.100 m from a prior failed goal with one
0.304 m away. This establishes ranking behavior only. Planning and
physical suitability of the revised route remain open. No navigation
parameter, traction profile, calibration or firmware changed.

If the original latch remains, preserve it and obtain read-only
CSTATUS with the existing exclusive UART lease and traction power
disconnected before any operator recovery. In the staged mission
deployment directory on the Pi:

```bash
PYTHONPATH="$PWD:$PWD/ros2/sie_ros2${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 - <<'PY'
import json
from tools.diagnostics.step76.motor_off_v16 import PORT, STATE_DIR, Session, uart
with uart.open_uart(PORT, STATE_DIR) as fd:
    code, status = Session(fd, None, record_attempt=lambda _: None).request(
        "read_only_fault_review", "CSTATUS_V1")
    print(json.dumps({"reply_code": code, "status": status}, indent=2))
PY
```

Only attribute a still-latched result to this trial if boot and
fault timing agree. After investigating the fault and separately
authorizing a supervised powered session, use the existing
`explore-apartment` launcher from the laptop. Preserve the independent
traction cutoff and record map growth, reversal cycles and any terminal
controller state. No physical repetition was initiated for this change.

Local Lyrical verification passed 186 cases, including both recorded
mission replays and the failed-worker STOP regression. A separate
focused run passed 37 cases including real DDS fixtures. It overlaps
the main suite.

Graphify was extracted from an archive of the exact executable commit.
It contains 9,473 nodes and 25,451 edges, SHA-256
`de82667708b7fd4940da950151fb03ec76fa78a5d7eea8614ef42ba34a3f445b`.
All six modified source and test files match Git byte for byte.
Local export is `../graphify-exploration-fault-451fb3ab0c50`. The extractor
reported 21 partially parsed files and 62 files without symbols.

## BPuxDN load recovery candidate

The third physical trial completed five routes before left-wheel
`WHEEL_PROGRESS_MISSING` on carpet. Matching CTRACE establishes a
340 ms plateau before reaching maximum PWM in the last control tick.
This supports correcting effort escalation. It does not establish
surface friction as the cause. The candidate retains all safety
deadlines and is verified in software. Physical follow-up remains
supervised autonomous apartment exploration, including normal
household surfaces and in-place turns.
[Evidence, replay and rollback](../diagnostics/esp32_traction_trace_deployment_step77_6.md#velocity-smooth-load-recovery-candidate)

## Fifth exploration preparation

Step 77.7 follows the four-mission end-to-end audit. Separately reviewable
changes preserve the COAST recovery budget, align autonomous terminal yaw
with the actual planner approach, and record optional collision context.
[Step 77.7 verification and rollout](SIE_STEP77_7_STABILITY_HANDOFF.md)
