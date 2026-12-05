# Step 78 Phase B — Operational autonomous motion recovery

**Sixth autonomous mission.** Step 78 Phase B completed one physical recovery cycle. The mission remains FAIL due to the later RIGHT direction fault. Step 79 adds direction evidence and alternative approach selection. [Review and verification](SIE_STEP79_ADAPTIVE_NAVIGATION.md)


**Software verified, Pi Jazzy and physical qualification open.**
Executable `a7896c3e527bb2756027fc2a031bdc4d47068e12`.
The Phase A supervised DIRECT PWM acceptance remains recorded in the
[manual recovery handoff](SIE_STEP78_MANUAL_MOTION_RECOVERY.md).

## Runtime behavior

- Only `explore-apartment` opts into the accepted ESP32 progress-recovery
  capability. The original CSTATUS flag and CARM argument retain their wire
  names, `manual_recovery_v1` and `MANUAL_RECOVERY`. Navigation continues
  to use CVEL, with the original UnifiedUart owner, lease and ESP32
  firmware. A controller without that capability retains its previous
  fault behavior and the report records the capability as unavailable.
- The firmware applies BRAKE, invalidates the execution epoch and records
  the blocked wheel and measurements. UnifiedUart reconciles that event,
  drops pending velocity and invalidates cached feedback and reversal state.
  A stale command stamped before the recovery arm cannot reach ESP32.
- The supervisor finishes the prior FollowPath, requesting cancellation if
  needed. The existing cleanup budget remains a communication/ownership
  budget. An acknowledged cancel alone is insufficient. Unconfirmed action
  termination leaves the session fenced. A recoverable block by itself
  does not fence the session.
- STOPPED, zero output, COAST, fresh stationary feedback and controller
  readiness are verified before the mission records a stopped block in
  World State Manager. The event retains the boot, epochs, blocked wheel,
  device time and failed path. The post-settle ROS time is a lower bound for
  the next pose observation, not an invented localization stamp. The next
  plan uses a fresh map pose, and localization is rechecked before arm.
- Task Evaluator and Decision Engine consider observed-free alternatives.
  Returning to a previous observed position is an option if it remains
  connected in the current grid. Nav2 supplies a new path and generates
  steering, including curved tracking where supported. This is a return
  goal, not a forced reverse or an open-loop arc. No path is sent directly
  to the actuators. The planner still disables UNKNOWN traversal and RPP
  retains its collision check. On the same map content the blocked goal
  cell is excluded. On changed content it can be reconsidered, but the
  previous failed route, compared by grid cells, is still rejected.
- If localization, an observed-free alternative or a valid native plan
  is unavailable, the mission remains stopped and can receive new
  observations or operator STOP. An unchanged map timestamp alone does
  not permit repetition. Verified critical faults, invalid feedback,
  unconfirmed stopping and authority loss remain terminal. No mission
  duration, distance, room or retry-count limit was added.

## Evidence and executable verification

Host suite 212/212. Operational mock cases cover a recoverable block,
repeat then alternative success, pending cancellation, stale velocity,
unavailable localization, planner refusal, a critical fault while in
recovery and operator STOP. Retreat evaluation rejects UNKNOWN and
disconnected positions. Existing manual, odometry, execution and Nav2
regressions passed. Local ROS 2 Lyrical real DDS suite 3/3 with a newly
built C++ receiver. It includes a real FollowPath cancellation and
terminal state followed by a new action and CARM over mock UART.
These fixtures do not establish native Nav2 route quality or physical
traction performance. Pi refused noninteractive SSH authentication, so
the Jazzy rerun remains open.

## Operator commands

Run the software-only DDS and mock-UART regression on Pi from the laptop.
Use a free ROS domain for the fixture, for example 198:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local \
  bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198
```

This fixture uses no serial or actuator devices. Review its evidence
manifest. For the sixth supervised autonomous mission, use the physically
accepted Step 78 application image with SHA-256
`e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`.
Reuse it if installed. With the operator present, independent traction
cutoff accessible and separate authorization for motion:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local \
  bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Check `motion_recovery_capability=true` before the existing START session
authorization. During natural operation retain any block, prior action
termination, confirmed settle, new planned route and epoch, encoder
progress and resulting map growth. Avoid staging collisions. STOP and
CANCEL retain their existing use. No firmware upload or powered trials
were performed during preparation.

## Graphify provenance

Rebuilt code-only from the exact executable archive. Local export
`../graphify-step78-operational-a7896c3e527b`, 9,586 nodes and 25,797
edges. SHA-256 `699dfcd3b58893fe318bc353cacfa928edc88ed90a75a0a3d94b63627fbb038a`.
The extractor reported 21 partially parsed files and 62 files without symbols.
