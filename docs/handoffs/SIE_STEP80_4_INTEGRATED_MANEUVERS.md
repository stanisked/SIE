# Step 80.4 integrated maneuver execution

## Step 81 maneuver execution · 2026-12-05

Step 80 comparative evidence is preserved. NavFn + RPP stays the working baseline. The opt-in State Lattice + RPP candidate uses existing execution authority at required direction transitions. The State 303 heading correction and native segmented acceptance remain open. [Evidence and Jazzy procedure](SIE_STEP81_MANEUVER_EXECUTION.md)

Baseline `34a322f97b5233ceb2658fb082cd228bc7061c0f`. Executable
`1c42cee05619bd00e13998c20340e2e3aa79c7bc`. Software verification and
operator-run Jazzy preparation on 2026-12-05.

## Evidence preserved

The Pi comparison `sie-jazzy-goal-recovery.OAcP6N` passed 39/39 manifest entries.
Manifest SHA-256 `13dde7e39e068191c1e5c70c016d9e32eacf492751f3371b389173e4e3349793`.
Both profiles ran Nav2 1.3.14. State Lattice + reverse-capable RPP followed a
straight reverse route in 3.07 s. With a one-pose pure heading path it
commanded 58 direction changes per wheel and finished `FAILED_TO_MAKE_PROGRESS`
with no heading change. The earlier probe has separate proof of server exit,
and its final graph still showed the observer participant. Preserve all those
results. The seventh mission `r4F1gY` remains `PASS / OPERATOR_CANCELLED`,
`EXPLORATION_INCOMPLETE`, with 37/37 source checksums verified.

## Recorded states

The extractor verifies the full original manifest. It selects refusal snapshots
following goals 17, 100 and 303 using the matching planned map start pose and
pose pairs recorded after STOP. It preserves the exact final global grid, raw
local costmap and its receipt time, planned path, paired map/odom SE(2) poses,
boot, epoch, original stamps and footprint. The historical global grid at each
refusal and the exact internal controller snapshot are unavailable.

| State after goal | Compared 0.30 m departure models | Rotation models ±45° |
| --- | --- | --- |
| 17 | Forward, reverse and both arcs clear in both retained grids | Clear in both |
| 100 | Reverse and right arc clear in both. Final global map blocks forward and left arc | Clear in both |
| 303 | Forward and both arcs blocked in both. Reverse clear locally and blocked in the final global map | Clear in both |

These distances and angles describe test probes. They impose no mission
limits. The snapshot after goal 303 is representative of the final 184-action
stationary cluster. Local clearance cannot establish a supported reverse
departure when the retained global map disagrees. A clear pivot independently
shows swept geometry, without establishing useful information gain or onward
access.

## Integrated fixture

The fixture runs the native Planner and Controller Server, the existing SIE
FollowPath supervisor, Nav2UnifiedUart and its UART worker. The existing CRC
mock ESP32 is installed as the exchange implementation before creating the
session, which has no file descriptor. Synthetic encoder totals come from
accepted wheel targets. Wheel odometry and `odom → base_link` are published by
the operating binding. Test-only static `map → odom` positions the fixture
between cases while encoder totals, execution ownership and epochs stay
continuous. A simulated scan supplies the local costmap. No device file is
opened and no physical stopping claim is made.

- A uses State Lattice with reverse-enabled RPP.
- B wraps that RPP in the Jazzy Rotation Shim with path orientations and
  goal-heading rotation enabled. Intermediate turning behavior is a test
  result to collect. It is not inferred from the wrapper configuration.
- C uses MPPI DiffDrive with path-inversion handling, oriented path critics
  and footprint-aware cost scoring. No forward-preference critic is enabled.

Native planning covers forward, reverse, curved motion, heading-only goals and
UNKNOWN. The fixture additionally submits common explicit SE(2) paths to each
controller to isolate a genuine forward/reverse cusp, sampled pure rotation
and an intermediate rotation between translation segments. These explicit
inputs are labeled and are not represented as native planner outputs. Both
planned paths and sampled executed trajectories get an independent full
footprint sweep. The result retains accepted target signs/epochs, reversal
STOPs, action outcome, final stopped pose, heading travel and center travel,
controller command intervals, source stamp to mock ACK latency, CPU and RSS.
It saves final parameters after applying the profile and queries the running
servers for readback. The shutdown record separates process exit from a fresh
DDS inventory after the probe context shuts down.

The recorded-state strategy replay only enables maneuver types demonstrated by
the associated fixture output, where available. It produces hypothetical
choices. Returned goal coordinates alone do not prove that the native plan
uses a supported departure or that equivalent failures cannot recur. The local
comparison without new controller evidence still proposes a frontier from
state 303 under the NavFn baseline. This result is open and must not be reported
as a verified observation-wait at the real terminal state.

## Verification and next action

Host regressions passed 110/110 on Lyrical. The focused final rerun passed
3/3. With the fixture DDS controller, continuous reverse reached accepted
CVEL targets `[-202, -201]` ticks/s. The cusp wire test delivered
`[202, 201]` in epoch 3, confirmed a reversal STOP, then delivered
`[-202, -201]` in epoch 5 after rearm. Both actions reached terminal success
and passed STOP/encoder settle through the existing supervisor. These two
tests use a scripted DDS action server, which separates host execution
proof from real RPP or MPPI behavior. Step 78 and critical-fault regression
coverage ran in the same suite.

The Pi denied unattended SSH, and the laptop lacks the native Nav2 plugins.
The integrated A/B/C results, MPPI and Shim package presence, CPU/load with
SLAM and native capability-conditioned strategy behavior remain open. No
promotion for the eighth physical mission. Keep NavFn + RPP as rollback
and use the isolated Pi results to select a candidate. A successful native
cusp must show the expected wheel sign sequence with exactly the STOP/rearm
transitions required by the route, rather than controller oscillation.

From the laptop checkout on the published revision, with 198 an unused
fixture domain:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step80-integrated
```

The launcher packages a checksum-verified subset of the recorded states
and a checked Git archive. It reports absent/wrong-version plugins without
installing anything and preserves results for each runnable profile. The
private comparison artifacts stay in the reported evidence directory. No
firmware upload, powered motion, deployment of a navigation session or
changes to traction, geometry, calibration or live parameters were made.

## Graphify provenance

Local AST snapshot from executable `1c42cee05619bd00e13998c20340e2e3aa79c7bc`.
It contains 9,747 nodes and 26,438 edges. SHA-256 `1ca16f2bd36c845d683e4b0db91f0be0f0a0276e727c4c761dcc93aea5404022`.
Snapshot path relative to the checkout is
`../graphify-step80-integrated-1c42cee05619/source/graphify-out/graph.json`.
Extraction reported 21 files with partial syntax extraction. The mock
navigation binding, production UART owner and supervisor connection were
verified directly in source as well.

## Step 80.4a startup correction

Preserved Pi evidence `sie-jazzy-goal-recovery.yWuCOg` from staged archive
`e9d3df3bad2045d516e06624210c73220984d827`. All 57 manifest entries verified.
Manifest SHA-256 `16cb3339f683f93dff5cbe4329ac22032a9439ffe9f0733e5dfd85b3f10270bb`.
Keep the original **83 PASS, 5 SKIP** and three **ERROR** profiles. In all
three planner logs, configure succeeded, then global costmap activation
timed out because the `map` frame did not exist. Planner Server remained
INACTIVE (`LIFECYCLE_TRANSITION_REFUSED:3:2`), and Controller Server was
never launched. Each planner exited normally after SIGINT and the final
DDS inventories were EMPTY.

The integrated fixture used to publish `map → odom` only after planner
activation. It now obtains stationary mock encoder feedback after configure,
publishes `map → odom`, and verifies the complete `map → ld19_sensor` chain
at a valid encoder stamp before requesting activation. The fixture uses
the existing transform timeout and pumps ROS callbacks while waiting for
configure and activate responses from each server, checking worker and process
health. The local DDS regression exercises the real mock encoder and TF
publishers with a lifecycle test double that requires new synthetic scan
feedback during both requests and joins the complete TF chain on activation.
All 111 local regressions passed on ROS 2 Lyrical. Native Pi verification of
the correction remains open.

Rerun from the laptop checkout using an unused fixture domain:

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step80-integrated
```

## Step 80.4b spatial consistency

Preserve the 76/76 verified entries and all outcomes in
`sie-jazzy-goal-recovery.taAFCX`. Manifest SHA-256
`b4c1555cc89773472aa07e5aa6d1012c271add92d68bbfb853f96fce1ffdf082`.
On all three profiles, the recorded settled TF position after the
first case equaled encoder odom at the same timestamp and disagreed
with the simulated map pose. Preserve native action results while treating
those inconsistent cases as invalid for maneuver acceptance.

The geometry2 0.36.23 StaticTransformBroadcaster only appends previously
unseen child frame IDs. The upstream Python source was verified and
exercised over local DDS. Unattended SSH to the Pi was denied. The
verification launcher records installed package identity and the actual
installed sendTransform implementation before tests.

The fixture keeps the sensor mount static and publishes map → odom through
a single dynamic broadcaster at encoder timestamps. A new scenario ignores
samples at or before placement and waits for consistent exact-time odom
and map transforms, independent subscriber receipt and latest TF before
sending actions. After STOP it verifies the same relation and uses the
independently checked synthetic map pose for goal errors. An inconsistent
case is INVALID_FIXTURE and cannot establish controller capability. Native
Nav2 reads those same TF topics. Its internal localization lookup is not
directly journaled by this fixture.

The Pi run requests a real ComputePathToPose for the selected state-303
candidate. The report checks its departure against both retained grids
using the stamped pose pair. Only a straight signed departure with matching
demonstrated capability can pass this conservative offline assessment.
A blocked or unsupported plan yields WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE
in the assessment. The regression checks that an irrelevant obstacle update
does not release waiting and that new local support does. This assessment
does not dispatch a FollowPath action in the recorded apartment or change
production mission policy. The actual state-303 native plan remains open
until the Pi run.

Rerun the same `--laptop 198 step80-integrated` command above. The
two-placement DDS regression runs before the profiles. No controller tuning,
firmware, calibration, traction, footprint or live navigation parameters
changed.

Local Lyrical regression suite: 113/113 PASS on an isolated DDS rerun.
An earlier run failed on startup readiness and recorded six
DEVICE_SAMPLE_INTERVAL_EXCEEDED events in the test fixture. The corrected
startup budget and runtime protections were not enlarged to obtain a pass.
The pinned upstream source used for the broadcaster reproduction has
SHA-256 `4840f8fc8451dc68dcffc1256ba2ac72f6349e676932b1a6c01f25d9b9532095`.
The final focused run passed 12/12 after aligning the lifecycle test double
with native costmap activation's latest-transform lookup. The separate
placement regression still verifies each exact encoder timestamp.
