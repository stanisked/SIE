# Goal recovery on Jazzy and Precision Approach readiness

## Combined Raspberry Pi motor-off verification

Physically disconnect traction power. Use the reviewed GitHub branch checkout on
the laptop and an unused ROS domain on the Pi. The example uses domain 198.
Pi prerequisites are ROS 2 Jazzy, the installed Nav2 messages, CMake, a C++
compiler and system Python pytest. The laptop command stages the exact
committed source to a new Pi directory and verifies the archive before running.

```bash
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198
```

The runner prints its private evidence directory and verifies its SHA-256
manifest after success. Preserve partial logs after a failure. The runner
accesses no sensors, serial devices or actuator interfaces. Its domain setting
is scoped to the fixture.

- Actual DDS and the native rclcpp pipe supply the TF GID. The fixture
  deliberately withholds the discovery snapshot for the first receipt, then
  reconciles it from the real graph without republication. It destroys and
  recreates the publisher to check legitimate restart. Natural DDS discovery
  order and all timing races remain outside that result.
- Synthetic action servers exchange real ROS action messages with
  ComputePathToPose and FollowPath clients. The cases include a planning
  abort, a plan beyond ten seconds, rejected and aborted FollowPath goals,
  cancellation after delayed acceptance and consecutive successes.
- Existing mock transport exercises UnifiedUart STOP priority, settle,
  interrupted handshakes, stale command protection and isolated final-pose
  evidence. The test uses no motor controller and cannot establish physical
  braking or trajectory accuracy.

## Subsequent supervised Precision Approach

Run only after separate authorization for powered testing. Use the existing
calibrated cart and unchanged 20 mm XY setting. Use the existing independent
traction cutoff and a supervised area verified clear, including below the
LD19 scan plane. Launch from the laptop:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-traction-trace
```

1. Establish an independent floor reference with a tape, fixed marks and
   the same axle-midpoint projection at each observation. Establish heading
   with a marked chassis axis against a floor reference line. Record alignment
   and reading uncertainty. Tie the floor reference to the current map by
   documenting the stationary initial pose, heading and corresponding floor
   marks; retain that registration while evaluating the session.
2. Select a reachable straight goal with a physical floor reference. Use
   several available starting distances spanning starts inside and outside
   the configured 0.15 m approach interval. These are comparison cases.
   Choose goals and distances appropriate to the clear space.
3. Authorize the session with START, then send GOAL x y yaw in map metres
   and radians. Record the initial stamped map pose, requested goal and
   planned path endpoint. After confirmed STOP and settle, read the final
   stamped map and odom pose and independently measure the stopped chassis.
   Continue with fresh goals from the resulting starts in the same session.
   Record failures, interrupted attempts and unavailable transforms separately.
4. Save the exact command, outcome, floor observations and uncertainties
   with navigation and traction traces. Record creeping, chatter, overshoot,
   corrective motion and whether cutoff was needed. End the session with
   CANCEL and verify shutdown as in the existing runbook.

For both localization and physical observations, subtract the requested
goal position from the measured position in a common frame. Project the
difference onto the declared approach direction and its left normal for
signed longitudinal and lateral error. Report the vector norm as XY
error and the wrapped difference between measured and requested yaw as
heading error. Compare the path endpoint with the original goal before
interpreting the Goal Checker result. Report the 20 mm comparison separately
for localization and independent physical measurements. If physical uncertainty
spans 20 mm, that comparison is inconclusive. Keep missing pose fields explicit.

The motor-off Pi run on 2026-12-04 passed 29/29 tests, including both DDS
fixtures. All four files in its evidence manifest verified on the laptop.
The supervised physical experiment remains pending.
[Runtime evidence and scope](../handoffs/SIEE_ARCH014_HANDOFF_20261203.md#integrated-jazzy-verification-and-precision-approach-readiness)
