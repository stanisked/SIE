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

## Step 86.1 frontier retry hotfix

Executable `93d1bbc6a62d1b31c293b75dfe497fbd9015a30b`.
On the next fresh local costmap after a failed departure, a populated
`frontier_retries` entry reaches the sampling call. The old code reads
the nonexistent `DepartureContext.resolution` attribute. The corrected
call uses the contract's `resolution_m`. No schema, policy, Nav2
parameter, firmware, geometry or calibration changed. Direct constructor
and consumer review found no other incorrect reference.

### Preserved Mission 11 evidence

The original `$HOME/SIEE_evidence/sie_exploration.h84Ov8` remains **FAIL**.
All **37/37** entries verified. Manifest SHA-256
`aa0d2b9b080671e3ab4206cc008eabe5bd916e3815fb14d61b21476bee5ee599`.
The original committed deployment reports
`af6eeaf5da4ab8b9c23e649ad9632d5331fe6cbc`, executable
`55cbd6b64835feba9f02be4e2bf588ac720aa9b9`. Rebuilding its launcher
archive with local SCP/SSH interception reproduced SHA-256
`27aec97ba8c6b1986d1f7e76e4f3c86b0e33876961106d638d7c62aebada925b`.
Jazzy ran the `NATIVE_FRONTIER` profile, boot `0628D1FFEE512B24`.

Maximum odometric displacement was **3.138 m**, with absolute right
and left wheel travel of **4.552 m and 4.710 m** respectively. Wheel
travel sums the absolute increments of cumulative tick samples with
the installed geometry. From the first to last map, free cells grew
from **1428 to 7060** at 5 cm resolution, or **14.08 m²** additional free
raster area. Observed cells (free and occupied) grew from 1512 to 7703.
Seven mapper pose stamps were confirmed in 16 map publications. Map
origin and dimensions changed. These measurements establish exploration
progress within the session. They do not measure apartment-wide
coverage or externally surveyed robot travel.

| Route | Native outcome and execution evidence |
| --- | --- |
| 1 | FollowPath succeeded, 81 accepted nonzero CVEL, STOP epoch 16, stopped XY error 15.03 mm. |
| 2 | FollowPath succeeded, 98 accepted nonzero CVEL, STOP epoch 24, stopped XY error 17.07 mm. |
| 3 | Motion blocked after 119 accepted nonzero CVEL. Controller reported `BREAKAWAY_NOT_FOUND / BOTH`, zero filtered speeds, opposite drive PWM −235/+235 and 460 ms without progress on each wheel. Epoch 37 CVEL was rejected as `CONTINUOUS_NOT_ARMED` after the transition to epoch 38. The supervisor canceled the action and verified STOPPED at epoch 38. The cause of the physical blockage is unresolved. |
| Recovery 1 | New plan and traction epoch 39. FollowPath aborted with 105 `FAILED_TO_MAKE_PROGRESS` after 86 accepted commands and substantial movement. STOP epoch 50. |
| Recovery 2 | New plan and traction epoch 51. FollowPath aborted with 106 `NO_VALID_CONTROL` after 19 accepted commands. RPP logged collision ahead. STOP epoch 52. |
| Recovery 3 | New plan. RPP logged collision ahead immediately, returning 106 before arm or CVEL. The existing STOP epoch 52 remained confirmed. Fresh local costmap processing then reached the defective lookup. |

All six native plans succeeded. The two RPP collision refusals establish
the controller decision, not a physical obstacle or an individual
occupancy cell as root cause. Terminal STOP was acknowledged at epoch 52,
with valid encoders, stationary feedback, zero applied PWM and no
latched critical fault. Both UART devices had no owners after shutdown.
Planner, Controller, SLAM, TF broadcaster and LD19 exited with code 0 on
SIGINT. The system did not claim independent physical stopping
verification. The exception ended the mission, and the hotfix does not
change any of its historical outcomes.

### Verification and next supervised mission

Both populated-retry fixture cases reproduced the production
`AttributeError` on baseline. Both passed after the change. A fresh
costmap with only an unrelated changed cell retains the suppression.
A fresh costmap with changed support in the recorded departure region
makes the candidate eligible for fresh planning. The focused run
reported **34 passed**, covering frontier and archived mission replay,
spatial experience and the mock-UART supervisor, including STOP. No
hardware run was initiated.

Use the same traction-disconnected preflight above on the published
Step 86.1 branch. From the laptop run:

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
SIE_MANEUVER_EXECUTION=0 SIE_ROTATION_PRIMITIVES=0 SIE_SPATIAL_EXPERIENCE=0 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Keep the independent traction cutoff accessible. The operator alone can
enable traction and enter one START. Observe how the mission handles the
next recoverable block and whether coverage continues into all safely
accessible rooms. Preserve the checksummed evidence and the unified map.
