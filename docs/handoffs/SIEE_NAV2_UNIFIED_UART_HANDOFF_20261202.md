# SIEE — Nav2 + UnifiedUart + Velocity Smooth handoff

**ARCH-014 remediation checkpoint.** The supervised navigation candidate separates optional evidence from goal admission and command execution. STOP, single UART ownership, native obstacle checking and the approved Precision Approach configuration remain. Local software checks passed. Full remediation and live Jazzy verification remain open. [Per-item review, scope and deployment](../diagnostics/arch014_remediation_e204cd5.md)
Date: 2026-12-02

## Owner-approved development order
**DECISION — OWNER_APPROVED.** First achieve confident autonomous movement, LiDAR/SLAM mapping, localization, route planning and replanning, and autonomous exploration of all accessible rooms in the apartment. Save one unified map when reachable unexplored goals are exhausted; report inaccessible/unknown areas. No artificial room, distance or mission-duration caps. Frontier selection is a candidate, not a frozen contract.
After confident autonomous movement, return AR0234 for object detection and OV9281 for distance measurement, reusing validated calibration and three-sensor spatial/temporal association. Camera object perception is deferred, not removed from the architecture; below-LD19-plane obstacle protection remains open. Do not waive applicable safety.
The owner requests Nav2 integration in a new ChatGPT chat and allows Codex for transition/documentation and commits. Do not infer motion or flash authorization. Work one checkable step at a time.

## Authoritative baseline
- Repository: stanisked/SIE.
- Branch: codex/siee-three-sensor-spatial-association-v1-20261126.
- Step 77.2 software-verified host source: `95a5ce14d39cb785b8a69930bdb75031e90d456a`, based on `9e73b8d6f197cd8d55b66b09fbcb956f54b8b3a3`.
- Velocity Smooth firmware source remains `445c994854cc44f06ec1ca7056e12a3408d489d5`.
- Firmware: v4_2_uart_shadow_v16_4_velocity_smooth.
- Application SHA-256: 55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57.
- Tested host archive SHA-256: 0bbee7e0eb46ef572dc789e37a6a97264fb660edb6864277a6d45c406ebc6053.
- Exact tested powered source, binary and host archive backup: /home/kestabor/SIEE_backups/velocity_smooth_baseline_20261202.Xnqv82.
- Published source defaults to inhibited continuous drive; installed application is the separately tested powered build. Host compatibility/provenance publication changes passed regression, not another powered trial.
- Laptop local HEAD at the Velocity Smooth handoff was `445c994854cc44f06ec1ca7056e12a3408d489d5`. The untracked firmware `build/` was preserved during Step 77.2. Verify branch and local/remote HEAD before further work. Keep PR #13 separate.
- Pi piecake, SSH elwis@100.70.100.29, ROS 2 Jazzy. Laptop ROS 2 Lyrical / Python 3.14.4. Last diagnostic domain 199/LOCALHOST; verify actual runtime settings rather than freezing diagnostic settings as mission policy.

[Full Velocity Smooth baseline, evidence and recovery](SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md).

## Facts and limits
**FACT (operator terminal and observation).** Final supervised session CAPTURE_COMPLETE, no refusals, 3976 odometry publications, final epoch 180, final STOPPED, no UART owners after close. Pronounced jerks disappeared; confident in-place turns. Owner accepted VELOCITY_SMOOTH_WORKING_BASELINE. Tests: 12 native controller, 9 historical illustrative plant, 65 host regression; 86 total. Plant tests are not calibrated physical Velocity Smooth validation.
Evidence: /home/elwis/.local/state/sie/evidence/step76_velocity_smooth.b_c53zt5; manifest SHA-256 e8705937a86e08c303c0ecbe09299c42d94ec570ceec8a7e51504885955a0547; boot 536A2869485497E1. Original source_commit=null, physical_stop_verified=false and traction_power_disconnected_operator_attestation=false remain unchanged. No independent physical-stop proof or new hardware trial claimed.
Reuse scoped milestones: 75.5c Mount v2 manual motor-off mapping, 75.6c planning, 75.6d shutdown correction (original physical FAIL preserved), 75.6e Controller Server recorder-only, Step 76 motor-off mock, 76.2 motor-off firmware, 76.3 unified UART/odometry. Recorder-only is not live Nav2 actuation. Preserve all earlier FAIL evidence.
**OPEN:** live Nav2 actuation, independent stopping/braking evidence, legacy v13 bounded braking fault (assess relevance from evidence), below-LD19-plane obstacles (nominal plane 465 mm), scan-time TF availability, autonomous exploration. General navigation_admitted=false; powered_motion_authorized=false. Maintain applicable existing authorization and physical safety; no powered motion merely to recover context.

## Step 77.2 review inputs and original task
Read current PROJECT_CONTEXT.md, AI_CONTEXT.md, AGENTS.md, README.md, docs/architecture/SIE_RULES.md and applicable ES/Data Contracts, WORKING_BASELINE.md, this handoff, Velocity Smooth handoff, SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md and SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md. Review ../diagnostics/nav2_controller_step75_6e.md, continuous_motion_step76.md, unified_uart_step76_3.md, physical_continuous_motion_step76_4.md.
Inspect tools/diagnostics/step76/{execution,unified_uart,qualify_unified,motor_off_v16,keyboard_drive}.py and launch-unified-from-laptop.sh; ros2/sie_ros2/sie_ros2/wheel_odometry_uart.py; existing Nav2/SLAM/TF/config/recorder modules and tests. Discover exact topic names and message types from actual code and target graph; do not assume /cmd_vel type. Historical Graphify AST last verified 2026-11-16/db8097ea4239dcf45ef7598c831a45648d2498fd; stale for current code. Use as index and verify source; refresh if available/useful. No refresh claimed here.

First checkable deliverable: read-only audit of current Nav2 command topic/type, timebases, and executor/odometry/TF ownership; then minimal compatible integration with regression evidence. Reuse UnifiedUart (offer, step, request_stop, rearm, initialize), its single UART owner, live encoder odometry, common wheel scaling, freshness/lease, reversal stop/rearm, zero, STOP precedence, command silence and watchdog. No direct PWM/keyboard route for Nav2. Preserve frame IDs, geometry, calibration and source provenance. Check map -> odom -> base_link -> sensor frame ownership; prevent duplicate UART or odom publishers.
**Proposed integration, not frozen contract:** Nav2 velocity output -> existing authorized execution boundary -> UnifiedUart -> CVEL_V1 -> Velocity Smooth. Encoder feedback -> same UART owner -> odometry/TF -> SLAM/localization and Nav2. Nav2 is replaceable; World State Manager sole writer; Decision Engine operates on World State. No parallel execution authority.
If needed, motor-off/simulated wiring regression on target Pi Jazzy before authorized supervised motion; no gratuitous repeat of closed transport or traction tests. Physical cutoff and applicable stopping/obstacle safeguards required for powered trial. Preserve ARCH-014 NO RESTRICTIONS, Challenge Before Acceptance, Task-Sufficient Accuracy, Hardware Independence, Evidence Graph, Data Contracts and versioned calibration.

## Step 77.2 — Nav2 + UnifiedUart software integration

**FACT — interfaces.** Step 77.1 dependency and runtime readiness PASS is
operator-reported. The Jazzy Controller Server 1.3.14 supplies body-frame
velocity and sets the source stamp on normal and zero commands. In the
existing Controller Server YAML, `enable_stamped_cmd_vel: true` selects
`geometry_msgs/msg/TwistStamped`. The bridge binds the Controller Server's
`cmd_vel` output through normal ROS remapping. The Step 75.6e recorder
uses its separate diagnostic remap.
[Nav2 1.3.14 source](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_controller/src/controller_server.cpp#L597-L667)
· [Recorder configuration](../../tools/diagnostics/step75_6e/controller.yaml)

**DECISION — integration wiring.** Construct
[`Nav2UnifiedUart`](../../tools/diagnostics/step76/nav2.py) on the caller's
ROS node using the existing exclusively leased `Session`, wheel geometry,
covariance, acquisition settings and `ReceiptClock`. Acquire the existing
UART and odometry authority leases before creating the binding. Use
`binding.owner` as the sole `UnifiedUart`; the caller owns initialization,
claim, explicit arming under separately granted execution authority, the
ROS spin / `owner.step()` loop on its owner thread, and STOP/cleanup
before releasing the leases. The binding creates no serial session,
second loop, auto-arm, goal sender or DirectPWM command path. The default
source is `/controller_server`; pass its fully qualified name for a
namespaced graph. Use the same ROS clock as the Controller Server. The
adapter keeps the command header stamp and captures ROS and monotonic
receipt times separately. Existing freshness, scaling, reversal,
priority STOP and watchdog behavior apply.
The adapter discards a still-fresh ROS packet issued before explicit
arming if it is delivered after the arm. It uses the original stamp
and preserves the executor's existing stale/future refusal and planned
reversal behavior. STOP clears pending velocity, then takes the next
UART slot after an already selected or in-flight frame.

| Output | Sole intended authority |
| --- | --- |
| `/odom` and dynamic `odom → base_link` | UnifiedUart's encoder estimate, with the same stamp in both messages |
| Dynamic `map → odom` and `/map` | SLAM Toolbox |
| Static `base_link → ld19_sensor` | Existing Mount v2 static broadcaster |

Use the existing SLAM configuration and static mount without running the
historical wheel adapter or its TF relay alongside UnifiedUart. The
binding checks competing `/odom` and velocity publishers on their own
topics. It permits shared `/tf` and uses the caller's domain and discovery
settings. The historical qualification's empty-graph, domain 199,
LOCALHOST and recorder-only checks still apply to those separate
diagnostic scenarios. The binding correlates velocity publisher GID when
available. On Jazzy `rclpy` may omit it, so the velocity-source check
there uses discovered topic type and endpoint owner.

**FACT — verification scope.** The offline regression exercises real ROS
message classes with the existing mock UART framing and timing. A
separate local Lyrical smoke test used real ROS callbacks and synthetic
mapper/mount transforms to verify the complete TF chain, one odometry
publisher and a received velocity reaching mock `CVEL_V1`. No Pi trial
or hardware execution took place.

- The owner accepted the initial 13 adapter and 65 execution cases. The
  final review added a pre-arm queue regression case. Final focused
  result: 14/14 adapter and 65/65 execution cases passed.
- Original broader run: 205 passed, 1 opt-in FollowPath case skipped,
  4 failed. All four failed cases reproduced with the same causes in a
  separate archive of starting HEAD `9e73b8d6f197cd8d55b66b09fbcb956f54b8b3a3`
  using local Lyrical, Python 3.14 and the same sandbox. The two PTY
  variants reported `UART_OWNERSHIP_CHECK_FAILED` because `fuser` could
  not open a sandboxed network socket. The two native UART dispatcher
  variants failed C++ compilation because their fixture omits
  `handleContinuousPwm`. The broad suite was not repeated and the four
  historical FAILs remain recorded.

**HYPOTHESIS.** This wiring should compose with the target Jazzy services
using the same frame and topic assignments. The local synthetic test
does not establish target discovery, scan-time TF coverage, lifecycle
timing or physical stopping.

**OPEN.** Target graph and per-edge publisher attribution remain to be
verified on Pi with the existing native TF audit. The bridge's
`/odom` check is distinct from a message-level audit of `/tf`. Live
FollowPath actuation, independent stopping, below-plane obstacles and
autonomous exploration are open. `navigation_admitted=false` and
`powered_motion_authorized=false`. No new mission limits or changes to
firmware, Velocity Smooth parameters, calibration, canonical Data
Contracts, Evidence Graph or World State ownership are introduced.

## Step 77.3 — Pi Jazzy motor-off integration

**DECISION — first live scenario.** The laptop launcher only stages a
SHA-256-verified archive from the checked-out Git commit. It prints a Pi
command to run in the operator's existing ROS shell, retaining that
shell's discovery settings. The Pi command prompts for `MOTOR-OFF`
before launching the sensors or opening UART. Type it only after
physically disconnecting traction motor power. Use the existing
installed LD19 overlay and Jazzy packages. The command builds the
existing native TF auditor in the private staging directory.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-unified-motor-off
```

The Step 77.3 [entry point](../../tools/diagnostics/step77_3_nav2.py)
uses the existing UART and odometry authority leases, codec, Step 77.2
binding and owner thread. UART permits only STATUS, CSTATUS, encoder
reads and the existing cleanup STOP. The run stays disarmed and submits
zero action goals. It verifies the real remapped
`/sie/diagnostics/step77_3/cmd_vel` TwistStamped routes and journals
received commands if any occur, including the Controller Server's zero
on deactivation. It uses qualified Mount v2 geometry and raw LD19
scans. The Self-Body Filter v2 policy describes the removed old column
and is inapplicable to this mount. The historical filter and experiments
remain in place.

**FACT — pass evidence produced by the launcher.** The run checks the
leased UART owner, encoder-driven odometry, raw LD19 endpoint and frame,
SLAM map and mapper pose, both embedded costmaps, and the active Planner
and Controller lifecycle states. It queries both TF chains using each
original scan stamp and records missed lookups and their errors. The
native receipt audit attributes `map → odom`, `odom → base_link` and
`base_link → ld19_sensor` to separate publishers and rejects competing
parents or publisher GIDs for those children. Other nodes and unrelated
TF edges may remain in the graph. Completion is based on obtaining the
required diagnostic evidence. The readiness timeouts bound the test
waits. They do not set a duration, distance or room limit for a mission.

The launcher prints the private evidence directory under
`~/.local/state/sie/evidence/step77_3_nav2.*`. It includes source and
bundle digests, graph inventories, snapshots of both costmaps, scan
timing, UART and TF receipt journals, and the lifecycle and shutdown
results in `qualification.json`. After the run, use
`sha256sum -c --strict SHA256SUMS.txt` from that directory. A process
requiring escalation, incomplete receipt attribution or retained device
ownership fails the integration trial.

**FACT — local verification.** The focused run passed 129 cases,
including 14 Step 77.3 cases. Both existing native DDS attribution
cases also passed when run separately with the local TF auditor and
loopback access. The opt-in full Nav2 FollowPath case was outside this
motor-off readiness check.

**HYPOTHESIS.** Pi Jazzy will provide the scoped graph with the current
installed packages; local tests pair the existing command and UART
paths with synthetic graph and encoder evidence.

**DECISION — OWNER_ACCEPTED, 2026-12-03.** Step 77.3 closed as
`LIVE_INTEGRATION_PASS` for the motor-off, disarmed Pi Jazzy run at
`f8edc3931b0bad2da7901b7d7d2b6c80a0bfa742`. Primary evidence is
`/home/elwis/.local/state/sie/evidence/step77_3_nav2.w2xDjd`.

**FACT — evidence provenance.** The local copy of `qualification.json`
and `tf_receipt_coverage.json` independently matched the corresponding
entries in the original 37-entry manifest. The other 35 files were not
in the local copy. Full integrity was confirmed by the operator. SHA-256:

| File | SHA-256 |
| --- | --- |
| `SHA256SUMS.txt` | `599cd228ed104b83de40aa35a42c3bcd3565fddf0037a27e344faefe39971bff` |
| `qualification.json` | `b0d02cbf5ffec843f37906e6054aa86c1f2176f3a19c74bf8114a0b272cff162` |
| `tf_receipt_coverage.json` | `511cfc50768f74aa67705e3e0df032099719237a5dbf77b6f6a751e68669a56e` |

**FACT — run.** Boot `A53EF8D039126BD0`, ROS domain 0, Fast DDS and
SLAM Toolbox 2.8.5. One UART owner, 93 encoder reads, 92 valid odometry
estimates. No claim, arm or action goal. One zero TwistStamped.
Input TF available for 95/95 scans. Full map TF available for 85/95,
with all ten misses preceding the first attributed map TF
(85/85 after initialization). Native receipt drain parsed 558
receipts, with no missing or unattributed observer stamp on any of
the three edges. The unique native stamps were 1 mount, 92 odom and
80 map. Each edge had one verified publisher GID. The map was
94 × 125 cells at nominal 0.05 m resolution. The map and both costmaps
were observed. SLAM, Planner and Controller Server reached ACTIVE,
each reached FINALIZED, all child exits were clean, both ports were
released and there were no refusals.

The mapper log contains **three queue-full events**. Exactly **one**
scan stamp matched an observed mapper pose. Scan-time TF availability
does not establish which individual scans SLAM processed, and the log
event count does not establish an exact scan-loss count.
Physical LD19 acquisition time remains UNKNOWN.

**OPEN.** Physical motion, cancellation under load and independent
physical stopping were outside Step 77.3. General navigation admission
and powered-motion authorization remain false.

## Step 77.5 — session-authorized navigation

Use the existing staged launcher on the laptop.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-supervised-motion
```

Run the printed command in the Pi ROS shell for an operator-authorized
session. Inspect the test area for obstacles below the LD19 scan plane
and keep the independent traction cutoff within reach. Enter `START`
once. Use the live map to select a `GOAL x y yaw` in metres and radians.
Each goal requests a fresh Nav2 plan, and a successful result is passed
to FollowPath. A planning refusal or a terminal controller failure
returns to goal selection in the same graph, after verified STOP and
settling if the controller was engaged. No goal count, route length or
mission deadline is imposed. There is no automatic same-goal retry or
apartment exploration goal producer in this launcher.

Use `CANCEL`, `STOP` or Ctrl+C to end the session. Use the independent
cutoff immediately when physical stopping is uncertain. UART, TF, scan
and feedback failures remain execution faults. Native Nav2 collision
checking and UNKNOWN policies stay configured. Plan and controller
outcomes are journaled to `navigation_goals.jsonl`. Historical failures
below remain on record. Software verification alone does not qualify
physical motion or stopping.

## Step 77.4 — supervised live Nav2 motion

**DECISION — scope.** Reuse the Step 77.3 integrated stack. The laptop
command only stages the committed archive and prints the command for
the current Pi ROS shell. No change to firmware, Velocity Smooth,
calibration, wheel geometry, ROS discovery, or general motion and
navigation admission.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-supervised-motion
```

1. Keep traction power disconnected during preparation. Use a supervised
   test area with unobstructed space around the selected route. Inspect the
   floor and the entire cart envelope for obstacles below the LD19 plane,
   including cables, thresholds and low furniture. Keep the independent
   physical traction cutoff in reach throughout the trial.
2. Run the printed Pi command. The stack starts disarmed. Use the live
   map in RViz or inspect `goal_review.svg` and the printed map origin
   and scale. Enter `GOAL x y yaw` in metres and radians in `map`.
   The live Nav2 Planner computes the path. Review `reviewed_path.svg`
   and confirm the full route and turning area are physically clear.
   Nav2 plans and checks the commanded motion. The supervisor checks
   endpoint evidence and returns to goal selection on a refusal while
   the cart stays disarmed.
3. Use `DRIVE` only after reviewing the route, clearing the test area,
   and confirming the independent cutoff is available. The supervisor
   revalidates the live map, controller inputs and route. The existing
   owner claims continuous mode if needed. FollowPath may start
   publishing while the cart is disarmed. A valid current Nav2 command
   and quiet feedback permit explicit arm. Only subsequent fresh
   post-arm commands can reach `CVEL_V1`.
4. Stay within immediate reach of the cutoff. For a cancellation,
   type `CANCEL` followed by Enter or press Ctrl+C. Priority STOP
   runs before waiting for the FollowPath cancel response. Use the
   physical cutoff immediately if safe stopping is uncertain. On
   success the same STOP path runs after the action result. The host
   checks the controller state and quiet encoder feedback. Type
   `STOPPED` only after independently observing physical rest and
   disconnecting traction power. That entry is an operator attestation.

The supervisor keeps the original measured input freshness checks and
checks the live local costmap, scan-time TF and localization during the
goal. The existing controller supplies obstacle checking. The selected
goal, cancellation or loss of required evidence ends motion. There is
no added mission distance, segment or elapsed-time limit. Startup,
planning, service and stopping observation timeouts remain scoped to
their operations. Raw LD19 remains active for Mount v2.

**FACT — outputs.** The private `step77_4_nav2.*` evidence directory
includes the map, reviewed path, action outcomes, original stamps,
UART/encoder journals, scan and native TF coverage, verified STOP
status and the operator's physical rest/cutoff attestation. Validate
the saved run with `sha256sum -c --strict SHA256SUMS.txt`.

**FACT — first live attempt, FAIL.** Executable
`5158f4e24f75cd84da46302be0f51d8a69b90468`, evidence
`step77_4_nav2.mjTMt3`, manifest SHA-256
`4d65ee496ad30d845a0d0385b7e4a39a307e08f0c05e1ab49b43d057bf122632`.
All 38 listed files verified on the laptop. For `GOAL 0.5 0.0 0.0`
the diagnostic returned `START_OR_GOAL_FOOTPRINT_NOT_OBSERVED_FREE`
before ComputePathToPose. No claim, arm, FollowPath or drive request
was sent. Original evidence and verdict are preserved.

**FACT — saved-grid reconstruction.** The saved first occupancy grid
and saved global costmap agree cell for cell. On this grid, at the
START pose shown in the saved review and at the requested GOAL,
the qualified physical rectangle overlaps these cells:

| Footprint | FREE cells | UNKNOWN cells `[x,y]` | Occupied cells |
|---|---:|---|---:|
| START, saved map | 48 | `[3,47]` | 0 |
| GOAL, saved map | 47 | `[13,47]`, `[14,47]` | 0 |
| START, saved local costmap in `odom` | 55 | `[33,35]` | 0 |

UNKNOWN is `-1` in the occupancy grid and `255` in the saved
costmaps. The old condition short-circuits on START in the saved
replay, and GOAL independently fails. The decision-time map, matched
costmap and map-frame pose were not saved, so the exact side that
triggered the real refusal is unverified. The saved local costmap
independently shows unknown space under the rear footprint.

**HISTORICAL DECISION — first admission correction, superseded by Step 77.4b.** In Step 77.4 only,
the tangent-aware sweep permits departure with a contiguous overlap
of already-covered UNKNOWN cells at the initial pose. A departed cell
cannot be re-entered, and the final footprint must be observed free.
The map values stay intact. The swept check uses the grid's cell
resolution and does not resolve clearance within an UNKNOWN cell.
The default strict sweep used by other diagnostics and the configured
Nav2 collision checking remain in force. Each goal attempt records
the decision map, global costmap, source stamps and non-free endpoint
cells. The pre-arm recheck also saves its input snapshots. If the goal
or route becomes invalid before motion authorization is applied, the
selection loop can request a different goal.

### Step 77.4b — navigation admission ownership

**FACT.** All 42 files in `step77_4_nav2.Jumigq` verified. NavFn solved
`GOAL 0.6 0.0 0.0` with 22 poses and a 0.632875 m path. The current
pose was (0, 0, 0). The first NavFn sample was (-0.022405, 0.024058),
followed by samples heading east. The supervisor constructed an
in-place 132.962-degree rotation toward that first sample. The second
subinterval hit UNKNOWN [3,46] at a midpoint yaw of 3.439 degrees
with a 6.184 mm sweep bound. The cell centre in map was
(-0.247405, -0.200942) m. The operator then cancelled. FollowPath
had not been submitted.

**DECISION.** Pass the original Nav2 path to the controller after
review. Remove the synthetic tangent sweep and its cell exceptions
from live admission. RPP uses a transformed lookahead point and
checks the projected velocity against the rolling local costmap.
Retain input/authority checks and the check that the reviewed start
has not shifted. Retain the occupied/out-of-map START and full
observed GOAL footprint checks for this supervised trial. NavFn plans
a point path and clears its start cell. RPP checks a local projection,
can accept UNKNOWN with tracking enabled, and does not guarantee
observability of the final resting footprint. START UNKNOWN is recorded
as UNKNOWN. Historical offline planning still uses its strict sweep.
A valid plan remains planning evidence, with live tracking and physical
stopping unverified.

**HYPOTHESIS.** The accepted Step 77.3 graph should support the real
Planner-to-Controller action chain. The local action and UART mocks
exercise the same software interface and do not establish floor
tracking or stopping performance.

**OPEN.** The corrected retry, observed path tracking and stopping
under load are pending. The corrected launcher was not run on the Pi.

## Original transition prompt
Title: SIEE | Autonomous Spatial Exploration | Nav2 + UnifiedUart | 02.12.2026.
Prompt: Restore SIEE from GitHub using this handoff, verify current branch HEAD and last executable source. Recover Velocity Smooth baseline, navigation-first/cameras-second decision, open safety issues. Begin with the read-only interface/ownership audit above. Do not redo traction tuning, reflash, reset calibration, repeat closed experiments or start powered motion for context recovery. Work one verifiable step at a time; distinguish FACT / DECISION / HYPOTHESIS / OPEN.

The original transition was documentation-only. Step 77.2 adds the host adapter and its tests. There was no Pi deployment, firmware rebuild, flash, motor test, Graphify refresh or Drive synchronization in Step 77.2.

### Step 77.5 — motion input recovery

**FACT.** Evidence `step77_4_nav2.uhNfpa` retains its FAIL. All 38 listed
files verified. The pre-plan guard checked an aggregate of graph status,
observer local costmap freshness, recent scan with scan-time TF and
localization at the newest encoder stamp. It immediately repeated that
check after the readiness wait. No per-input refusal snapshot was saved.
The journal shows 772 scans across 77.8 seconds and 770 encoder reads
with a maximum ROS receipt interval of 133.009 ms. The final scan
initially exceeded the last available odometry TF by 27 ms. This alone
cannot identify which predicate failed at the guard.

**DECISION.** Use one captured fresh localization for each planning
request. Leave scan and costmap readiness during control to Nav2.
The input loop continues to pump ROS and the existing UART owner.
A temporary localization gap returns to the goal prompt. A recoverable
execution timeout or stale-command/feedback STOP terminates the current
action before another goal may run. The next goal requires new input and
fresh commands. Faulted UART, ownership or unconfirmed STOP/action
termination remain failures. No changes to firmware or native collision
checking.

### Step 77.5 — native LD19 observation freshness

The supervised session sets `obstacle_layer.ld19.expected_update_rate`
to 0.35 seconds in the effective costmap parameters. Motor-off and
offline configurations retain their original settings. In the 772-scan
journal from `step77_4_nav2.uhNfpa`, scan receipt intervals were 100.05 ms
median, 109.99 ms P95 and 221.09 ms maximum. Successful input TF was
observed 59.13 ms median, 101.41 ms P95 and 112.59 ms maximum after receipt.
The largest reconstructed gap between successful observer lookups was
220.87 ms. These are observer timings. Nav2 acceptance timestamps were
unavailable. The 350 ms setting covers the recorded worst receipt gap
plus worst observed lookup delay, with approximately 16 ms margin, and
stays within the former host scan freshness window.

Nav2 resets the observation clock on activation/reset, so a current
buffer during that grace period cannot attest to a first observation.
Before goals, the existing startup readiness check requires a known
cell in the newly started local costmap. Its only layer is LD19,
UNKNOWN tracking is enabled and footprint clearing is disabled.
This attests to an applied observation once. Continuous freshness is
then enforced by Nav2.

After the last successful observation, the 350 ms timer expires.
The 5 Hz costmap and 15 Hz controller add up to roughly one cycle each
before new velocity production pauses, nominally about 0.62 s total.
If the costmap stays stale for the configured additional 0.30 s,
Jazzy FollowPath returns CONTROLLER_TIMED_OUT and publishes zero.
UnifiedUart's independent device command lease (up to 250 ms, subject
to the source deadline) may stop execution first. The session records
the actual action result and STOP reason separately. An action timeout
identifies costmap readiness loss, without proving a specific driver or
TF failure. A new goal can run after STOP/settle and termination of the
old action, with fresh controller commands. These are code-derived
timings under normal scheduling, not measured physical stopping times.

### Step 77.5 — asynchronous command flow

The supervised launcher runs ROS callbacks on the main executor
thread and all serial transactions on one UnifiedUart worker. ROS
callbacks place the latest valid target in the existing locked
single-slot mailbox. They never perform an exchange. Host-side
lifecycle requests run on the same worker while ROS continues spinning.
An in-flight UART exchange completes before the next operation.
Pending STOP has priority over targets, due encoder polls keep their
slots, and a due status audit is serviced when it fits the existing
device deadline budget. Re-arm rejects pre-arm packets and clears
pending targets. Firmware, lease, clock bracket and watchdog are
unchanged.

`navigation_command_trace.jsonl` records native Controller Server
publication, callback, mailbox replacement, UART dispatch and ACK.
Use the command source stamp across events and the boot, epoch and
command sequence for the wire exchange. The native hook is scoped to
the existing velocity publisher and uses a nonblocking datagram.
The host trace buffer is bounded and drained on another thread.
Report counters include host drops and sequence gaps in the native
publisher stream. Native gaps count observed gaps, so a dropped
final datagram can be invisible. If native tracing is unavailable,
received messages still carry source/DDS metadata and the report
identifies the missing publication-side evidence. Trace failure
does not authorize, stop or alter movement.

The software tests simulate UART delay and verify that ROS-side
command callbacks can replace pending targets and post STOP during
an exchange. The historical `COMMAND_LEASE_STALE` evidence remains
unresolved as to whether publication, middleware or callback delay
caused the missing update. This change has no new Pi motion result.

### Step 77.5 — deadline-aware UART scheduling

The `zfwtpi` trace showed uninterrupted Nav2 publication and callback
delivery. The old scheduler admitted an Encoder → CSTATUS → Encoder
sequence while fresh commands waited. The final audit began with
106 ms left on the conservative device clock and was followed by a
poll. The two measured transactions alone consumed 106.875 ms.
The first STOP was legitimate. The second was a supervisor race
between disarm and publication of the confirmed stop reason.

Scheduling now reserves 80 ms for status, 45 ms for encoder feedback
and 20 ms for a target, based on the measured maxima of 69.834,
42.127 and 12.972 ms. It reserves all three before starting a
periodic audit, checking the existing source and device deadlines,
the projected feedback deadline and the audit deadline. When the
sequence does not fit, a pending fresh command can renew the lease
before audit. A due encoder poll can yield to that refresh only if
the feedback deadline still accommodates both. These estimates
allocate slots and are not changes to wire timeouts or the lease.

The owner publishes STOPPING with the selected reason under the
same lock that disarms and clears the mailbox. The supervisor uses
the existing worker to wait for confirmation instead of issuing
another STOP. Operator STOP can still cancel a planned rearm.
The trace, device clock model and firmware are preserved.
The cause of individual physical jerks remains open.

### Step 77.5 — native pose progress and RPP settings

**FACT.** Pi evidence `step77_4_nav2.xIofBj` at executable
`93855d6e74c1e43876b120047038cabeffadd012` verified 40/40 manifest
entries. The forward goal succeeded. The return to `(0, 0, π)` failed
with Nav2 error 105 after 4.001 s. The controller used
`SimpleProgressChecker`, which only measured XY displacement.
Encoder-derived yaw changed approximately 95 degrees to the right,
with a maximum XY displacement from the start of 14.6 mm. The session
remained available and its PASS after CANCEL preserves the failed
goal result.

**DECISION.** Use Jazzy `nav2_controller::PoseProgressChecker` only
in supervised navigation. The same action checker ID now accepts
either >0.05 m translation or >0.50 rad rotation while preserving
the 4 s allowance. The 0.50 rad threshold is the native Jazzy default
and is supported by three baseline resets during the recorded turn,
at 0.990, 2.288 and 3.888 s. A timestamped replay of the native
predicate on 38 recorded encoder poses reproduces the old timeout at
4.001 s and produces no timeout with angular progress. A stationary
segment from the same run still timed out on the first sampled pose
beyond 4 s (4.048 s). This replay evaluates progress only. It leaves
completion of the remaining turn and return leg unverified.

**FACT — current RPP and goal checker.**

| Parameter | Value | Evidence and proposal |
|---|---:|---|
| `desired_linear_vel` | 0.25 m/s | Preserve. This matches the prior Velocity Smooth forward command and the beginning of the recorded approach. |
| `min_approach_linear_velocity` | 0.07 m/s | Preserve pending evidence. On approach the cart nearly stopped, then accelerated again under a low nonzero target. The minimum stable loaded speed remains unknown. |
| `approach_velocity_scaling_dist` | 0.35 m | Candidate for review: 0.25 m with the existing minimum and tolerances. With straight-path scaling and no other constraint the 0.07 m/s floor would begin at 0.070 m from the goal instead of 0.098 m. The floor would lie inside the existing XY tolerance. Later slowing may change overshoot, so this is not deployed. |
| `rotate_to_heading_angular_vel` | 0.4 rad/s | Hold for the checker change. Actual commands were −0.213 to −0.633 rad/s during the recorded right turn. The prior keyboard pivot command of about 1.724 rad/s is not interchangeable with RPP's pose-dependent approach. |
| `max_angular_accel` | 3.2 rad/s² | Jazzy 1.3.14 source default, absent from the YAML. At 15 Hz the per-cycle allowance is about 0.213 rad/s around measured velocity, so the rotation setting is not an absolute command cap. Hold while assessing taper and terminal rotation together. |
| `xy_goal_tolerance` | 0.08 m | Preserve. The successful goal settled about 0.059 m from the requested position. |
| `yaw_goal_tolerance` | 0.15 rad | Preserve. The progress failure occurred on the initial rotation toward the return path, before terminal heading evaluation could finish the goal. |

**OPEN.** Evidence does not establish a stable speed floor or explain
each physical jerk. The suggested approach-distance value is a
candidate to review against stopping error, not a qualified setting.
This commit changes no RPP, goal tolerance, firmware, geometry,
calibration or UART execution parameters. No tests were run on the Pi.

### Step 77.5 — spatial localization evidence

The supervised launcher adds numeric `map → odom` and
`odom → base_link` records to `navigation_command_trace.jsonl` using
the existing TF observer. The TF header stamp and host receipt time
are kept separately. Authority remains auditable through the existing
native GID journal.

Nav2 Jazzy does not publish both input poses to the goal decision.
The existing optional native trace library now observes the call to
the installed SimpleGoalChecker, forwards both arguments unchanged,
and records the returned verdict, both numeric poses, XY distance and
wrapped absolute yaw error. The frame is taken from the effective
controller costmap configuration. The Jazzy checker takes headerless
poses, so the trace carries the call's monotonic time and explicitly
labels pose header stamps as unavailable. Qualification reports
record the goal-check sequence and gaps separately from command
publication coverage. Zero goal-check records means decision inputs
were unobserved, even if the existing command publication hook worked.

`follow_path_trace_start` links the per-goal trace window to the
requested map goal and Path stamp. `post_stop_pose` records map and
odom estimates after confirmed STOP and encoder settle, including
operator cancellation of an active goal when settle is confirmed.
The lookup first uses the last encoder stamp. Any latest-TF fallback
or missing frame is labelled with its provenance. These pose
observations never gate motion or change a Nav2 action result.
