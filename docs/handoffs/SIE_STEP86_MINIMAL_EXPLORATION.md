# Step 86 · Minimal autonomous exploration

Baseline `b42b0340892d80cdc0007c1f90da1ae8b69478f3`.
Executable `55cbd6b64835feba9f02be4e2bf588ac720aa9b9`.
The source review used the retained Step 85 audit at
`../step85-physical-regression-audit/REPORT.md` relative to the checkout.
Missions 7–10 remain historical. Mission 10 ended with
`PASS / OPERATOR_CANCELLED`, exploration incomplete. Its 83.3 mm net
displacement and zero map growth remain the physical comparison.

## Default runtime

- SIE selects distinct reachable observed-free frontier viewpoints
  through the existing Task Evaluator and Decision Engine. The process
  spawned in Step 84 evaluates immutable snapshots. ROS observation,
  coherent map/odom at an encoder timestamp, and the UART owner can
  continue while selection runs. The current cell, map state, recovery
  state and execution authority are reconciled before giving Nav2 a goal.
- NavFn may evaluate the goal without a speculative departure
  being supported. After planning, retain the native path as one
  FollowPath action. Prior measured failures are checked against the
  actual path's near departure before any repeated FollowPath.
  Before arm, the production supervisor samples current pose and local
  observations and checks the native near-path footprint, including
  initial heading change. Unknown or occupied new space and missing
  support retain their distinct refusals. Native RPP collision
  detection, the obstacle layer's scan freshness, STOP and watchdog
  remain in use. The initial UNKNOWN exception still requires actual
  continuous exit with independent LD19 support.
- Planning refusals retain a goal-neighborhood signature in the
  existing maneuver evidence. A distant map update does not clear
  that refusal. Actual failed departures use fixed odom support and
  the relevant global footprint region. A material local change
  can restore eligibility, as can movement to new observed space.
  Exhaustion reports the reason, including all frontier candidates
  exhausted, unavailable localization, map boundary, or disconnected
  observed space. Exhaustion alone does not report mission completion.
- World State Manager owns the accumulated evidence. One UnifiedUart
  owner manages encoder acquisition, command epochs and Step 78 recovery.
  Existing firmware protections, STOP, action termination and recovery
  authorization remain in force. No old command or action resumes.
- State Lattice, native Spin and mandatory maneuver boundaries stay
  available under the prior flags. The advanced speculative strategy
  is optional. Its absence does not remove factual Spatial Experience.
  No native runtime settings, firmware, calibration, traction, motor
  geometry or canonical Data Contract schemas changed.

[Offline effective planner and controller configuration](../diagnostics/step86_effective_configuration.json).
This was generated from the production builders at the recorded 5 cm
map resolution. Key settings are NavFn with `allow_unknown=false`,
native RPP with collision detection and heading rotation, no RPP
reverse path mode, 20 mm XY / 0.15 rad yaw tolerance and the 0.15 m
approach scaling distance. Actual Pi parameter readback is a separate
native fixture output.

## Verification and evidence

**Host passed.** The focused suite passed 54 tests on ROS 2 Lyrical,
including local DDS/STOP, Step 78 recovery and archived mission replay.
The new checks independently verify the Mission 7 (37 entries) and
Mission 10 (41 entries) manifests before replay. A locally intercepted
production launch generated a 63-file committed archive at the executable
revision. SHA-256 `d343f5b016a58282fa2a7ee542132ba6160b9e04a4a8bc13129322495f609615`.
Imports and shell syntax passed from the extracted archive.

| Evidence | Actual verification scope |
|---|---|
| Mission 10, reproduced 206 | The existing supervisor submitted the next planner request (0.535438, −0.185917, −0.395698) from the recorded stopped pose (0.083226, 0.002986, 0.087694). The replay used the saved refusal via a mocked action result, an unrelated map change and no local costmap. No FollowPath or arm was sent by this replay. |
| Archived issued path and safety | The original short successful Mission 10 path passed initial support on the retained maps. In a separate negative replay a newly unsupported local UNKNOWN cell blocked it. The action supervisor mock verified STOP and action termination before the rejected path could send CARM or CVEL. |
| Mission 7 terminal 184 refusals | Pairing logged plans and observer costmaps by path stamp, the first departure supplied refusal history and the remaining 183 matched equivalent failed support. These are replay decisions about the archived requests. They are not a prediction of physical progress or of the exact count of new planner requests. |
| Nonblocking and motion recovery | Existing isolated DDS stress and STOP regression passed, together with mock recovery and cancellation coverage. |

**OPEN.** Mission 10 archived no native plan to the newly selected
point. The host replay establishes delivery to the planner interface,
not that the physical room contains a supported route to that point.
The native fixture uses an explicitly synthetic occupied NavFn goal,
then requests a distinct frontier plan and checks actual RPP departure,
mock CVEL, settled pose, STOP and independent graph teardown. The Pi
rejected unattended SSH authentication. This new native fixture and
physical Mission 11 have not run. Sustained movement and new free area
in the unified map are still the primary physical acceptance criteria.

## Shortest native verification

From the reviewed laptop checkout, run the isolated synthetic probe.
It uses mock UART and no physical devices. Keep traction power disconnected.
Existing Mission 7 and Mission 10 evidence on the Pi is used when present.
Archived replay results remain separate from the synthetic native outcome.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step86
```

Check the printed evidence manifest, native 206 and distinct NavFn plan,
verified RPP execution and STOP, and independent EMPTY graph.

## Mission 11 · operator only

After reviewing the mock result, verify existing Pi sensor devices and
serial ownership while traction is disconnected. Use the existing
[hardware preflight](SIE_STEP81_MANEUVER_EXECUTION.md#step-812-native-acceptance-and-eighth-mission)
for firmware identity, LD19 and cutoff. The default profile does not
require Smac or Behavior Server. Check the starting area for obstacles
below the LD19 plane. Keep the independent traction cutoff accessible.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
SIE_MANEUVER_EXECUTION=0 SIE_ROTATION_PRIMITIVES=0 SIE_SPATIAL_EXPERIENCE=0 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

At the existing prompt, only the supervisor of the physical experiment
can energize traction and authorize motion with one START. Autonomous
goal selection and recovery then operate for all accessible rooms and
one unified occupancy map. Use the independent cutoff immediately if
unsafe motion occurs. STOP and CANCEL remain available. On exit disconnect
traction. Preserve the printed evidence directory and validate
`sha256sum --strict -c SHA256SUMS.txt`. Compare trajectory, distinct
successful departures and changes in mapped free area against Step 85.
No arbitrary mission limits are added.

## Graphify provenance

Rebuilt with `graphify update --no-cluster` from a clean Git archive of
`55cbd6b64835feba9f02be4e2bf588ac720aa9b9`.
The graph contains 10,110 nodes and 27,733 edges.
SHA-256 `b8219cd48181d50b88932ee80c8ecde2921fb276cd20e53188a5b500d7883188`.
Local graph relative to the checkout:
`../graphify-step86-55cbd6b64835/source/graphify-out/graph.json`. The extractor reported 21 historical partial parses.
Frontier selection, goal submission and native departure authorization
were traced in the graph and checked in source.
