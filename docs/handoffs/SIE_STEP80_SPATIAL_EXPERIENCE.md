# Step 80 spatial experience and navigation capability

## Step 80.4 integrated maneuver fixture · 2026-12-05

The prior Pi comparison demonstrated reverse with State Lattice + RPP and a pure-rotation progress failure. Step 80.4 verifies the host reverse and cusp execution path with the existing supervisor and mock UART. Native integrated Jazzy profiles remain open. [Evidence, limits and Pi command](SIE_STEP80_4_INTEGRATED_MANEUVERS.md)

Date 2026-12-05. Baseline `d54335da6c43c71c62e483d2bc940576b9ff6253`.
Seventh mission `sie_exploration.r4F1gY` remains
`PASS / OPERATOR_CANCELLED`, `EXPLORATION_INCOMPLETE`.
Local checksum verification passed for all 37 files. Manifest SHA-256
`b13258b07596978451c110b2f37224bd16831c46e79e49a0de6b1c447421e202`.

## Reviewable changes

- `6e3b763b2f82d840e5e1118c7cab5e51f1372536` adds the session-local
  maneuver contract, World State Manager storage, strategy evaluation
  and integration through the existing mission supervisor. Enable the
  candidate explicitly with `SIE_SPATIAL_EXPERIENCE=1`. The unmodified
  selection policy remains the comparison and rollback default.
- `e6d349035e204b32c1c69e229666e0162067885d` adds the isolated State
  Lattice profile and native-plugin probe. The production integration
  configuration continues using NavFn and its existing RPP parameters.

World State Manager records attempts independently of the optional
journal. Facts carry a version, attempt, capability, native outcome,
stamped SE(2) start and available stop poses, plan and observation
references, boot and epochs, and known delivered nonzero command counts.
A controller refusal after arm with uncertain progress is distinguishable
from a confirmed zero-delivery refusal. Localization loss, critical fault
and a recoverable motion block retain separate outcomes. No result creates
occupancy. STOP, settle, action termination and recovery rearm remain
owned by the existing supervisor and UnifiedUart.

Departure support samples a full modeled footprint sweep along the
initial maneuver on an odom raster. Distant edits and rolling-array
origins alone do not invalidate experience. A later successful observation
can supersede a failure in comparable context. Context matching uses
anchor overlap at the observation resolution. Successful odom anchors
can be reconsidered as return destinations from the present transform
pair and current observed-free map. Original stamped poses remain part of
the record. Encoder discontinuities mark an explicit continuity break.
This is session-local association. Nonrigid SLAM correspondence and
persistent cross-session submap identity remain open.

The Task Evaluator and Decision Engine consider frontier departures and
local alternatives, including curved departure, a turn with onward
translation, and return toward prior positions. Reverse intent requires a
capability that can follow it. Turn cost and reversal cost are preferences.
A context with no supported proposal yields
`WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE`; new observations can resume selection.
The model guides strategy selection. It is not the RPP collision arc or a
parallel authorization decision over an action already accepted by Nav2.

## Evidence and scores

| Comparison | Verified result |
| --- | --- |
| A · Recorded Step 79 | 184 final stationary controller refusals, zero delivered CVEL, no useful displacement in that sequence. |
| B · Step 80 on the same recorded departure candidates | 110 equivalent attempts deferred by the classifier, 74 distinct modeled contexts. The joint map check found no clear full-length straight reverse witness. The result is a fixed-state counterfactual classification, not a simulated mission. |
| B · Integrated software selection fixture | Unavailable departure support waits through an unrelated update. Changed local evidence regenerates a goal. Existing Step 78 alternate-action, stop, rearm and critical-fault regression scenarios remain available. |
| C · Differential control-set offline check | Nav2 1.3.14 pinned 5 cm, 0.50 m radius, 16 headings, 112 controls: 16 straight, 64 curved and 32 rotation primitives. With 0.290 m track width the nominal inner/outer wheel-speed ratio at the minimum arc radius is 0.5504. Reanchored geometry probes of 80 forward, 80 reverse and 32 rotation trajectories in the final recorded state found shared map/local known-free swept support only for the rotation probes. |
| C · Jazzy native planner and controller | OPEN. Pi refused unattended SSH and the laptop lacks the native plugins. Native latency, CPU, RSS, useful closed-loop progress and wheel reversals remain unmeasured. |

Upstream control-set SHA-256 is
`105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9`.
The offline probe result does not qualify adaptive traction or initialize a
native lattice heading. The trial's earlier archived controller paths and
observer snapshots cannot prove each refusal's physical collision cause.

The candidate planner preserves primitive pose orientations and reverse
expansion. The comparison disables smoothing, preserves UNKNOWN and
uses the measured footprint. Independent full footprint sweeps are recorded
by the fixture because native intermediate-pose sampling and an
orientation-only primitive can have different coverage. RPP reverse
following clips lookahead at a cusp and picks direction from the carrot
position. With rotate-to-heading disabled, it lacks the pure heading
correction branch. A valid pivot or final yaw can therefore remain
unexecutable by this follower. Review native results before considering a
different controller. [Smac source](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_smac_planner/src/node_lattice.cpp) · [RPP source](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)

## Verification and next action

Host regression run 104/104 on Lyrical, including the complete seventh
mission terminal corpus and earlier recorded replay fixtures. The native TF
receiver built and 3/3 real DDS action/TF fixtures passed on Lyrical with
loopback networking available. The isolated
Pi command stages committed files over SSH and runs the existing DDS and
mock-UART checks plus native A/C planner and follower probes. The native
probe uses a simulated plant with no serial device. Mock UART regressions
run separately. A native Nav2 + mock-wire closed loop and a three-way
mission comparison remain open. No Pi run, upload or physical motion was
performed during implementation.

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step80
```

Choose an unused fixture domain if 198 is in use. The probe records exact
package versions, effective parameters, action results, planning latency,
wheel sign changes, synthetic displacement, and process CPU and RSS
snapshots. The Smac package and pinned control set must be available to
execute C. The probe can also run planner-only using a recorded map and
common start/goal pairs. Software evidence is separate from physical
validation. Baseline rollback is to omit the experience flag and use the
existing NavFn + RPP profile.

## Graphify provenance

Local AST snapshot from executable
`e6d349035e204b32c1c69e229666e0162067885d`, 9,683 nodes and 26,207 edges,
SHA-256 `e68fc2f271e535862e2f4391ae5e6cfced2a300179e392bedf576793ba835334`.
Snapshot path relative to the checkout is
`../graphify-step80-e6d349035e20/source/graphify-out/graph.json`.
Extraction reported 21 files with partial syntax extraction. The mission
to contract, World State writer and UART supervisor links were checked in
source as well as against the graph.
