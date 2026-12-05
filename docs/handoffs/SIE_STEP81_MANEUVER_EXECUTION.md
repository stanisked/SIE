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
