# Step 81 maneuver-aware navigation

Date 2026-12-05. Baseline `bf3bf6a92f4c9cf20525e6407a827ce7907c6316`.
Executable `9779002c8e49529e9f6f6263e86a32dd54704ef4`.

## Step 80 evidence closure

Preserve Ke9vNP, 138/138 verified entries, 86 PASS and 5 SKIP. Its 63/63
spatial proofs agreed at source timestamps with zero INVALID_FIXTURE
cases. Preserve each action outcome separately from maneuver acceptance
and preserve all four State 303 plans. Manifest SHA-256
`1ecfabb40f17cffca26ca149086fb7a42ad23b00ac036df90c7d7b699366b0d2`.
The seventh autonomous mission remains PASS / OPERATOR_CANCELLED,
EXPLORATION_INCOMPLETE. [Complete comparative audit](SIE_STEP80_4_KE9VNP_AUDIT.md)

NavFn + RPP stays the working baseline. Choose State Lattice + RPP as the
primary development candidate based on forward, curved and continuous
reverse execution. MPPI demonstrated stand-alone rotation in the fixture.
Its rotation was around 90 degrees with the configured tolerance. That
evidence does not qualify the smaller State 303 heading correction near
observed obstacles.

## Why the cusp was skipped

The control path includes the starting XY point a second time after the
cusp. Nav2 1.3.14 RPP chooses a closest XY pose over the search window.
The equal-distance comparison keeps the later point. Path pruning runs
before cusp detection, so the lookahead cannot recover the pruned
forward portion. This mechanism on the recorded path agrees with the
nine accepted reverse-only CVEL packets for RPP in Ke9vNP. The internal
nearest-point decision was not journaled.
[Path handler](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_regulated_pure_pursuit_controller/src/path_handler.cpp) ·
[Tie handling](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_util/include/nav2_util/geometry_utils.hpp) ·
[RPP cusp processing](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)

## Candidate

The optional `SIE_MANEUVER_EXECUTION=1` exploration profile enables State
Lattice and Spatial Experience. The default launcher behavior remains
NavFn + RPP. The maneuver parser preserves original poses and shares the
exact cusp pose as the endpoint and start of adjacent actions. Continuous
paths remain a single action. Translation-only paths are supported.
Heading-only primitives, including near-coincident planner coordinates,
are explicitly unsupported.

The existing supervisor executes each portion and applies STOP, verifies
action termination, settles and samples fresh localization. The next
portion requires spatial completion within the configured goal tolerances,
actual progress toward the endpoint and fresh local obstacle evidence
after STOP. The departure is checked in both grids. Each new action uses
the existing execution owner and a fresh epoch. STOP, watchdog, critical
fault latching and Step 78 recovery remain in the existing paths.
This change does not add a periodic STOP or a fixed segment distance.

World State keeps route incompatibility and blocked departure as maneuver
outcomes. Task Evaluator uses local swept support and the corresponding
global cells when matching failed departures. The mission defers the
same selected goal under unchanged relevant support. The local runtime
regression enters observation-wait after an unsupported route, stays there
after an unrelated global update and reconsiders on relevant local change.
It does not establish a successful autonomous exit from the apartment.

## State 303 and verification

The exact Ke9vNP State Lattice route passed a full swept-footprint check
against both retained maps. It starts with a heading-only change of
about 5.93 degrees, reverses about 72 mm and transitions to forward travel.
The opt-in RPP executor reports MANEUVER_ROTATION_PRIMITIVE_UNSUPPORTED.
The initial required heading is preserved. No rotation controller has
yet qualified that correction.

Local host results: 124/124 relevant tests passed and the final focused
run passed 16/16. A scripted DDS action server verified two separate
actions over the real supervisor and mock UART: positive targets
[202, 201] in epoch 3, confirmed STOP and spatial completion, then negative
targets [-202, -201] in epoch 5 and confirmed final STOP. This is host
execution evidence. Pi rejected unattended SSH, so native segmented RPP
remains open.

From the laptop checkout, with domain 198 free:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step81
```

The operator command stages the checksum-verified State 303 route and
runs the existing Jazzy mock-UART probe. It includes the full route in
a rigidly placed synthetic room and a separate conditional check of the
unchanged translation sequence from the pose *after* the heading
correction. The conditional case cannot qualify the full route. Test the
required wheel sign sequence, promised cusp endpoint, STOP and epoch for
the native RPP actions. Source evidence, firmware, traction, calibration,
geometry and hardware are unchanged. No physical trial was initiated.

## Eighth mission

Retain NavFn + RPP as the working baseline. No execution candidate has
qualified the State 303 exit. Promotion requires the native segmented
execution check and a compatible small heading correction or a different
collision-checked exit supported by current observations. If the scene
offers neither, the mission should wait for relevant evidence rather than
repeat the rejected departure. Separate physical authorization still
applies.

## Graphify

Local AST snapshot at executable `9779002c8e49529e9f6f6263e86a32dd54704ef4`.
9,814 nodes and 26,701 edges. SHA-256 `b83dde7dc0891d3c5892a4ecd0de5958ec3321bcedd3c2c4577a2140980a2f2b`.
Checkout-relative graph path
`../graphify-step81-9779002c8e49/source/graphify-out/graph.json`.
Extraction reported 21 files with partial syntax extraction. The route
and execution ownership integration was also checked in source.

## Step 81 native acceptance

Pi evidence `sie-jazzy-goal-recovery.izOvm8` was produced at
`497629e25b8cf6121ef089e087f338b791b383e5` on Jazzy with Nav2 1.3.14.
All 37 entries verified. Manifest SHA-256
`294f5a4ba8931e279ab4b10da944b58c243eb65873423110bdae1852f80dccd3`.
The run recorded 91 PASS, 4 SKIP, both Nav2 servers exiting on SIGINT
with code 0 and an empty final DDS graph.

Native RPP drove forward in mock epoch 7 and reversed in epoch 9 after
STOP at epoch 8. The stopped cusp was 14.33 mm beyond the target with
stationary encoder feedback. Conditional State 303 reversed 59.99 mm
along the original 72.37 mm segment, stopped 12.39 mm from the cusp,
rearmed and moved forward 123.13 mm. It stopped 7.33 mm from the final
goal. This case started after the heading correction by fixture placement.
The full route preserved and reported the unsupported 5.93° rotation.
The State 303 route extract from Ke9vNP was re-created and matched the
accepted evidence byte for byte.

## Step 81.1 explicit rotation

A rotation is an explicit path part. Translation portions share their
original transition poses. Enabling `SIE_ROTATION_PRIMITIVES=1` with
`SIE_MANEUVER_EXECUTION=1` adds Behavior Server with only native Spin.
Normal NavFn + RPP startup is unchanged. The supervisor selects one
stamped velocity source and rejects prior commands by source and stamp.
Spin and FollowPath share claim, arm, STOP, action termination, settle
and recovery through the existing UnifiedUart owner. There is no separate
actuator path or new World State writer.

The supervisor derives the signed angle from the current verified pose
and planned orientation. At State 303 the target is about 0.103506 rad.
The RPP goal yaw tolerance is 0.15 rad, so passing its goal check could
skip the rotation. The calibrated encoders resolve about 0.00684 rad
per paired opposite tick. The Spin completion proof checks direction and
agreement between map yaw and signed wheel displacement, then bounds
residual heading error by one tick per wheel. It records lateral and
longitudinal motion through the stamped poses and wheel displacements.
Translation drift must remain within the existing 20 mm XY tolerance.
The stopped pose must still support the departure in the available maps.

Nav2 1.3.14 Spin checks absolute angular progress and may skip its first
collision prediction loop when the accumulated angle is zero. The
rotation path therefore requires a full footprint sweep before sending
the action and after STOP. During Spin, the supervisor also checks the
remaining sweep against fresh obstacle observations and issues priority
STOP on loss of required support. Native Spin collision checking stays
enabled. No map cells are altered.
[Nav2 1.3.14 Spin source](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_behaviors/plugins/spin.cpp)

### Jazzy verification

From the laptop checkout on the published branch, with domain 198 free
on the Pi and the original Ke9vNP package in its usual evidence location:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step81-spin
```

The launcher checks the staged archive, State 303 extract, primitive and
Nav2 package versions. It runs only the accepted cusp and the original
State 303 route from the uncorrected heading. Native planners and actions
receive mock UART feedback. No physical serial device is opened. The
probe records applied parameters, Spin and controller velocities, wheel
signs and epochs, stamped poses, STOP and graph teardown. It fails unless
both routes complete spatially and the final DDS graph is empty.
`comparison.json` distinguishes the original map sweep from execution
in the synthetic room. Use the printed evidence directory and its
`SHA256SUMS.txt` to verify the result.

Unattended Pi SSH was refused, so the new native Spin outcome is OPEN.
The local real DDS tests used scripted action servers with mock UART.
These tests establish execution ownership, stopping on lost spatial
support and signed rotation proof. They do not measure native Spin
overshoot or physical traction for the 5.93° turn. The installed
firmware, traction settings, calibration and hardware were preserved.

### Software baseline and Graphify

Executable commit `e4edc182874d2b8a3767ab70ebc261e734a9b59c`.
Local Lyrical regression suite: 120 PASS, 4 SKIP in 22.13 s. The skips
were opt-in historical mission and odometry replays. The new DDS
regressions confirmed that competing FollowPath velocity is ignored while
Spin owns the input, signed completion is checked after STOP and lost
spatial support cancels Spin with STOP. Python compilation, launcher
syntax and Git diff checks also passed.

Graphify was extracted from a clean Git archive of the executable commit.
The AST snapshot has 9,862 nodes and 25,882 edges. SHA-256
`84fbab41d60c5b8540aa1fe919cf92a8afd3ea93c5ef8155f0e3dbe57c613207`.
Local path `../graphify-step81-spin-e4edc182874d/source/graphify-out/graph.json`.
Extraction reported 21 files with partial syntax extraction. The existing
supervisor, UnifiedUart owner and mission paths were checked directly.

## Step 81.1a temporal consistency in the Jazzy fixture

Preserve `sie-jazzy-goal-recovery.f4z8eD` as the Step 81.1 native
result. All 44 manifest entries verified. Manifest SHA-256
`1997f091e637d9af9fc313fe5d5a7443ffa8eddc6d97d881e293a50cc0d0b0ac`.
The deployed source was `28560df9b9c1f8de54a52f9c868831ce80e3f910`.
101 tests passed and 4 were skipped. The cusp was accepted. State 303
failed with `MANEUVER_LOCALIZATION_UNAVAILABLE` and probe exit 3.
All three servers stopped cleanly and the final DDS graph was empty.

The mock accepted two Spin CVEL commands in epoch 7 and STOP in epoch 8.
Encoder sample 164 was valid and showed 1.568 degrees of positive progress.
The supervisor requested STOP 12.32 ms after receipt of that sample.
The settled heading was +2.548 degrees for a +5.930-degree request.
Spin was cancelled and the reverse and forward segments were never submitted.

The legacy callback was replayed with the two recorded encoder timestamps
`1796475297520476202` and `1796475297630275273`. Both deterministic
interleavings reproduced the same refusal. One exposed the new encoder
stamp before TF was available and the other exposed a resolvable TF at the
new stamp while `map_sample` still referred to the preceding stamp. The
original journal does not distinguish which subcondition fired.

The fixture now certifies map and odom poses against TF at one encoder
timestamp. Active Spin may use the last certified pair while the next
pair is assembled, within the original 350 ms lifetime. It keeps the
original timestamps and discards the pair on invalid or expired feedback,
changed fixture placement, a discontinuity or loss of authority. After
authority loss a new pair is required. The fixture still checks current
obstacle evidence and sweeps the remaining turn in both grids. Its
footprint envelope accounts for the supported mock wheel-rate ceiling
from the encoder request start and encoder quantization. It can stop on
new obstacles while the next snapshot is incomplete.

`rpp/spatial_snapshot.jsonl` records state changes and whether each check
allowed execution. It distinguishes missing TF, timestamp mismatch,
expiration, invalid feedback and blocked space. An allowed mismatch
records the older coherent stamp and the calculated motion margin.
The envelope is based on the mock plant and is not a physical braking
distance. Production uses an exact encoder-time map pose plus an odom
lookup at the same stamp. It does not depend on the fixture's
`map_sample` and retains its existing fail-closed behavior. A similar
TF delivery window is possible in production, but this run contains no
production evidence for changing it.

From the laptop checkout on the published branch, with a free ROS domain
198 on the Pi:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step81-spin
```

This reuses the custody-checked original State 303 extract and the accepted
cusp. It uses mock UART without physical serial devices. Pi rejected
unattended SSH, so acceptance of the corrected native Spin run remains
OPEN. No motion profile, tolerance, firmware, traction or calibration
was changed.

Executable commit `b39fdc1cafc0847c028cbf504fd73043b4396b16`.
The Graphify AST snapshot was generated from its clean Git archive.
It contains 9,892 nodes and 25,931 edges, SHA-256
`b3e3905e650843901c294fae65654a010662177c8fd0b349e1cf70d02b4f66c0`.
Local graph `../graphify-step81-temporal-b39fdc1cafc0/source/graphify-out/graph.json`.

Final isolated Lyrical regression run: 130 PASS, 4 SKIP in 22.83 s.
The four skips are the optional historical mission and odometry replays.
The DDS test withheld the next map snapshot after a real mock CVEL ACK
and verified both continued Spin with clear current evidence and STOP on
a newly occupied cell. Two earlier runs concurrent with graph extraction
failed the scripted cusp endpoint check. One stopped 23.73 mm from the
cusp target against the unchanged 20 mm tolerance. Five isolated runs
of that case on the baseline and the final isolated candidate suite
passed. The evidence does not establish a new regression in the native
cusp. The scripted controller and its acceptance criteria were preserved.

## Step 81.2 spatially validated continuation

Preserve `sie-jazzy-goal-recovery.7u6g33` at
`a33052b3a6a293d75d36ffb9fb3d5728eb3c8b31`. All 45 manifest entries
verified. Manifest SHA-256
`179f27900c9d3202fffc08338a40f01e92d4874cbf2c8815034ff1ed7447e804`.
The original Jazzy result was 111 PASS, 4 SKIP, with accepted native
cusp. Spin returned SUCCEEDED. The requested +5.930° reached +8.233°
after STOP, an overshoot of +2.302° with 0.046 mm translation drift.
The full route was refused before either translational segment. All
servers exited cleanly and the final reported DDS graph was OCCUPIED.
The recorded error and verdicts are preserved.

Encoder resolution bounds agreement between the measured TF angle and
wheel-derived angle. Intermediate rotation retains signed progress,
signed wheel motion, angle disagreement, translation drift and the
heading error in its proof. Terminal orientation still uses the
requested task pose and the configured XY and yaw tolerances.

After a confirmed STOP and fresh stationary feedback, the supervisor
checks the next original maneuver from the actual stamped stopped pose.
It checks that the original entry lies in the correct forward or
reverse half-plane and uses the existing fresh two-grid swept-footprint
departure check. It submits the unchanged SE(2) segment to native RPP.
The first fresh native command must agree with the intended direction
before rearm. Inconsistent nonzero commands in that continuation select
priority STOP through UnifiedUart. Zero and native curvature remain
supported. Geometry and signed progress are evidence of different
properties. The existing action result and stopped spatial completion
are both required before the next segment. An unsupported departure
returns the stopped pose and route outcome to the existing mission
replanning and relevant-evidence policy.

The previously recorded State 303 stopped pose has collision-free
offline departure support in the retained maps. Native RPP execution
from a stopped overshoot and the subsequent forward segment still
require the targeted run. No physical traction validation is inferred.

### Operator verification

From the laptop checkout on the published branch, with a free ROS
domain 198 on the Pi:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step81-spin
```

The same targeted fixture stages the original State 303 route and
executes it from the uncorrected heading. It also checks the accepted
cusp. It uses only mock UART. `step81-probe-exit.txt` reports maneuver
acceptance, and `rpp/shutdown.json` reports lifecycle and process
termination. Only after the probe process exits does a new DDS
observer produce `graph_after_probe_exit.json`. The unmodified observer
reports all foreign nodes and publishers. `step81-teardown-exit.txt`
records the independent teardown verdict. Both verdicts and the
underlying files are included in the manifest.

The Pi was unreachable from this session. Native State 303 acceptance
and preparation of the physical eighth mission remain OPEN.
Spin velocity, RPP configuration, firmware, traction and calibration
were preserved.

### Executable provenance

Executable commit `2e2a3bc15b93194a1a429dfd9eee0aa2a507722b`. Graphify
was extracted from its clean Git archive. The AST snapshot has 9,907
nodes and 25,981 edges. SHA-256
`2988d0bc7287ba97e17f2339bf630e5d9d8e90ccd99cf66afbc8fc99bf2dadd3`.
Local graph `../graphify-step81-continuation-2e2a3bc15b93/source/graphify-out/graph.json`.
Extraction reported 21 files with partial syntax extraction. The changed
action handling, UART ownership and teardown were checked in source.

Final local ROS 2 Lyrical verification passed 136 tests with 4 optional
historical replays skipped. Two independent teardown tests also passed.
The original State 303 geometry ran through the real supervisor and
UnifiedUart with scripted DDS action servers and mock UART. It preserved
and recorded the overshoot, followed the original reverse and forward
segments in independent epochs, and verified the executed sweep. Separate
cases refused occupied or unknown departure support and a reversal of
the original travel direction. The graph test detected a live node with
the probe name and returned EMPTY after that process exited. A sandboxed
attempt yielded an invalid cross-process discovery result because UDP
sockets were denied. The final run allowed localhost DDS. These results
do not qualify native Jazzy RPP execution.

## Step 81.2 native acceptance and eighth mission

**ACCEPTED_NATIVE_MOCK_UART** on Jazzy arm64 in domain 198 with Nav2
1.3.14 and `rmw_fastrtps_cpp`. Pi evidence
`sie-jazzy-goal-recovery.9IL0Hv` names staged Git source
`a0ac2443ea5255ec76737973ea04a4d18914a500` and maneuver implementation
`2e2a3bc15b93194a1a429dfd9eee0aa2a507722b`. All 53 manifest entries
verified. Manifest SHA-256
`40b934ab75ff17ba02628fcfc4c37c1284769cc485334488ce7e114657b46cad`.
117 regression tests passed and 4 were skipped. Both independent
teardown tests passed. Native probe and independent teardown exited 0.
Planner, Controller and Behavior Server finalized and exited on SIGINT
with code 0. The independent graph observed after probe exit was EMPTY.

| Original State 303 segment | Settled result | Accepted CVEL | Armed → STOP epoch |
| --- | --- | ---: | --- |
| Spin | +7.449° from the uncorrected heading. Request +5.930°, overshoot +1.518°, drift 0.046 mm, wheels +19/−19 ticks. | 5 | 7 → 8 |
| Reverse | 58.97 mm net motion on the original 72.37 mm leg. Cusp position error 13.39 mm. | 9 | 9 → 10 |
| Forward | 122.66 mm net motion. Final position error 6.74 mm and heading error −1.076°. | 13 | 11 → 12 |

All three actions terminated successfully. Each boundary had STOPPED,
valid stationary encoder feedback and zero applied PWM. The first
reverse command had `linear.x=-0.120555 m/s` and was selected from
the measured stopped pose. All accepted wheel targets had the intended
signs. Stamped poses agree with the synthetic encoder journal, and
independent TF agreed at the scenario start and end. The synthetic
executed sweep was clear for all segments. Offline placement of the
executed trajectory on the retained State 303 global and local grids
also gave clear sweeps. Physical execution and new room coverage remain
unverified.

The original cusp remained accepted. Its order was FORWARD in epoch 3,
STOP in 4, REVERSE in 5 and STOP in 6. Intermediate and final XY errors
were 17.30 mm and 17.18 mm. Swept checks were clear. Preserve the earlier
7u6g33 refusal and its occupied DDS report as historical evidence.

### Eighth mission deployment

Packaging commit `6b78a97b850e53f9578cbf08150ed4b736e8a25f` adds
`step81_spin.py` to the existing exploration archive. The native
verification archive already included it. A local staging run with
stubbed SSH and SCP reproduced the missing file before the correction.
After the correction it verified the staged checksum, archive imports
and both profile flag sets. Production config generation used the
checksum-matched 1.3.14 differential primitives. RPP and Spin settings
matched the verified native run. The production rolling costmap retains
raw LD19 and its 0.35 s observation period. The default profile still
generates NavFn + RPP. No accepted native tests were rerun.

Use the existing ESP32 Step 79.1 application and traction settings.
The approved image SHA-256 is
`37183f7d1f7d3704b91317b3cb3d319c170d54260a3eeab4263cf4c9d1fff38a`.
The previous physical mission reported `motion_recovery_capability=true`.
The production launcher retains automatic read-only STATUS/boot identity,
controller disarm and zero-output checks, encoder feedback and one UART
owner. FollowPath and Spin use distinct ROS inputs selected by the
supervisor on that owner. No firmware upload is part of this mission.
The image checksum identifies the approved application file. STATUS
validates protocol and build identity rather than reading a flash digest.

**Preflight while traction power is disconnected**

1. Confirm the installed firmware is the recorded Step 79.1 application.
   Stop competing motion runners. Keep the independent traction cutoff in
   reach. Inspect the accessible rooms, thresholds and doorways for hazards,
   including obstacles below the LD19 scan plane. Use the existing
   configured ROS discovery environment.
2. On Pi, source the normal ROS Jazzy and LD19 overlays. Check the
   installed packages and the primitive file below. Check that the serial
   getty is inactive and neither port has an owner. The production
   launcher also acquires and verifies its existing device lease.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/siee_lidar_ws/install/local_setup.bash"
dpkg-query -W ros-jazzy-nav2-{msgs,planner,controller,costmap-2d,smac-planner,navfn-planner,regulated-pure-pursuit-controller,behaviors} ros-jazzy-slam-toolbox
ros2 pkg prefix ldlidar_stl_ros2
primitive="$(ros2 pkg prefix --share nav2_smac_planner)/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" | sha256sum --strict -c
systemctl is-active serial-getty@ttyAMA0.service
fuser -v -- /dev/ttyAMA0 /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
```

The expected profiles use Nav2 1.3.14 and the existing SLAM Toolbox
2.8.5 stack. For the last two checks expect an inactive service and
no device-owner PIDs. Confirm the current Pi packages during this
preflight. Unattended SSH was refused from Codex. The accepted Jazzy
fixture and local archive checks establish the software provenance.

**Launch from the laptop checkout on the published branch**

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local \
SIE_MANEUVER_EXECUTION=1 SIE_ROTATION_PRIMITIVES=1 SIE_SPATIAL_EXPERIENCE=1 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Wait for the existing START prompt. Only after separate operator
authorization and with the cutoff in reach, enable traction power and
enter START once. SIE selects the goals and recovery maneuvers. Observe
the mission and use STOP or CANCEL if needed. Use the independent
cutoff immediately if unsafe motion occurs. Waiting for relevant
observations is a live mission state. The objective remains exploration
of all accessible rooms and export of one unified occupancy grid.

After termination, disconnect traction and preserve the printed
`sie_exploration.*` directory. Run `sha256sum --strict -c SHA256SUMS.txt`
inside it. Review `qualification.json` for the mission outcome, STOP and
device release. Review `unified_occupancy_grid.json` against actual
coverage. A clean launcher result on CANCEL does not complete exploration.

**Rollback.** Confirm STOP and UART release, then launch under separate
session authorization with the baseline profile:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local \
SIE_MANEUVER_EXECUTION=0 SIE_ROTATION_PRIMITIVES=0 SIE_SPATIAL_EXPERIENCE=0 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

This restores NavFn + RPP and the baseline mission selection path.
Firmware, calibration, geometry and physical protections stay in place.
No physical motion or Pi deployment was initiated during preparation.

### Verification provenance

The preserved local Step 79.1 image package verified 3/3 manifest
entries. The currently installed Pi image was not read back during this
task. The package checksum and the previous mission recovery report
are available for the operator preflight.

The Graphify snapshot used a clean Git archive of packaging commit
`6b78a97b850e53f9578cbf08150ed4b736e8a25f`. It contains 9,915 nodes
and 25,989 edges. Graph SHA-256
`97633b5d9dc01074dc6834956e8de54402b2e88c51e134606945bbcebc8d7b21`.
Local graph `../graphify-step81-mission-6b78a97b850e/source/graphify-out/graph.json`.

## Step 82 consistent spatial departure

**FACT.** The eighth mission package `sie_exploration.uUWRW5` passed
41/41 checksums. Its manifest SHA-256 is
`fe281b50f4c41d44be3480f6fa1aa4f7f092946857911f408008c57a0047391c`.
Baseline `7d99c9a5260b6848ea80edbfe5ea6a5965399823`. Boot
`2AF2C60B88871D6D`. The original result remains
`PASS / OPERATOR_CANCELLED`, with exploration incomplete. The last
confirmed STOP was epoch 320 at map pose
`[0.2458595769597131, -0.013292808472925568, 0.13996141966155837]`.
Initial and final grids each recorded 1,720 free cells. Seven
`MANEUVER_DEPARTURE_BLOCKED` outcomes preceded six strategy
deferrals with the old `APPROACH_REPEATS_NO_VALID_CONTROL` label.

**Replay.** The retained full global grid and original native plans
5–10 and 12–17 reproduce `interval: 0, cell: [70,74], occupancy: -1`
in every strict sweep. The eighth-mission journal records a contemporaneous
local no-hit for the retained departure refusal, but the only full
local costmap archive is from startup. Conditional on independently
supported local clearance, 12/12 original departures pass the existing
0.30 m swept lookahead and 4/12 complete routes pass the global sweep
(goals 5, 6, 7, 10). The regression uses an explicitly synthetic
local grid for that conditional comparison. The retained physical
maps and paths were left intact. These counts establish recorded
geometry and software behavior. Physical execution of those routes
remains open.

**DECISION.** Strategic probes and native-route departure checks share
`ExplorationMission.evaluate_departure()` and `spatial_departure()`.
The opt-in lattice profile grants a global UNKNOWN exception only with
fresh, quiet encoder feedback in a stopped execution state, same-stamp
map and odom poses, a current odom costmap and a fresh raw LD19 scan
with input TF. The costmap must track UNKNOWN and use LD19 marking
and clearing with footprint clearing disabled. The checked local sweep
must remain clear. A recent scan and a current observation-backed grid
provide independent support. They do not prove every cell was
re-observed in the newest scan.

The initial eligible cells intersect the footprint even after erosion by
the encoder-resolution margin, 3.107 mm for the current calibration.
Sweeps use the corresponding expanded envelope. This margin accounts for
one tick per wheel projected into translation and yaw at the footprint
edge. It is not a measurement of absolute SLAM error. The continuous
sweep retires eligible cells on exit and refuses new UNKNOWN, re-entry,
occupied or out-of-bounds cells. During active Spin only the previously
eligible cells can carry forward, with the original map/odom reference
and current local obstacle checks. Occupancy values are unchanged.
Native RPP and Spin collision checking, execution ownership and all
physical protections continue to apply.

Initial-footprint support refusals are journaled separately from genuine
native `NO_VALID_CONTROL`. A pre-action support refusal does not establish
a failed maneuver preference. The goal journal retains the global and
local hits, map/odom pose, observation stamps and eligible initial cells.

**OPEN.** There were 76 transitions into
`WAITING_FOR_MAP_POSE_AT_ENCODER_STAMP`. Matching TF receipts show
encoder-to-map-horizon gaps as large as approximately 2.36 s in the
eighth mission. Freshness limits and the production encoder-time
lookup were preserved. This change addresses the independent geometric
deadlock. Neither the dormant TF gaps nor apartment-wide physical
exploration are closed. ARCH-014 remediation remains PARTIAL and
compliance OPEN.

### Verification

Host ROS 2 Lyrical focused regressions with localhost DDS and mock UART
passed 173 tests, with 4 environment-dependent skips. The eighth-mission
replay and a real DDS FollowPath exchange using a scripted action server
passed. The latter exercised the production departure callback through
the existing supervisor, accepted reverse CVEL targets and confirmed
terminal STOP. This is separate from the native Jazzy plugin check.
The Pi declined unattended SSH, so no Pi execution result is recorded
for Step 82.

Run the one-case native Jazzy check from the published laptop checkout.
Use an unused Pi domain for this isolated fixture. It uses native
RPP and a simulated LD19 feeding the native local costmap, and mock
UART throughout. The fixture retains the old strict initial hit and
requires actual action completion, nonzero mock ACKs, STOP and a clear
executed sweep. It takes an independent DDS inventory after process
exit and writes its checksummed evidence path.

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step82
```

### Graphify provenance

Graphify was rebuilt from a clean Git archive of executable
`392b335420d9636fc1c4c134fb398bced7300e69` using
`graphify update <archive> --no-cluster`. It extracted 9,944 nodes and
27,098 edges. Graph SHA-256
`37914c2100d70fcda2463602a097547f8d933b043cb43aaa76fc65fb97856e99`.
The local artifact is
`../graphify-step82-392b335420d9/source/graphify-out/graph.json`
relative to the repo root. Directed queries confirmed both call paths to
`spatial_departure()` through `evaluate_departure()`. The extractor
reported 21 partially parsed files outside this change. The geometry
and execution claims were checked against source and the regressions.

### Ninth supervised exploration

Use the existing profile and [hardware preflight](#step-812-native-acceptance-and-eighth-mission).
Keep the independent traction cutoff within reach and inspect the
starting area for obstacles below the LD19 plane. The command stages
the reviewed Git checkout. Only the operator can enable traction
and authorize the session with one `START`. SIE chooses goals and
executes maneuvers thereafter.

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local \
SIE_MANEUVER_EXECUTION=1 SIE_ROTATION_PRIMITIVES=1 SIE_SPATIAL_EXPERIENCE=1 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Keep `STOP` and `CANCEL` available, and cut traction independently
if motion becomes unsafe. Preserve the printed checksummed experiment
package and the unified occupancy map. Evaluate actual departures and
coverage separately from launcher shutdown status. The NavFn + RPP
rollback command is in the previous procedure. This preparation
does not require flashing, parameter changes, or physical movement.
