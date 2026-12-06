# SIE project instructions for Codex

## Step 87 · Multi-Sensor Active Spatial Exploration · 2026-12-06

**Current continuation:** owner-selected multi-sensor exploration direction, direct ChatGPT + operator workflow without Codex. Autonomous navigation remains an essential SIEE MVP capability. Step 86.1 executable `93d1bbc6a62d1b31c293b75dfe497fbd9015a30b` is the frozen comparison baseline. Mission 12 `sie_exploration.aJfa94` ended FAIL after repeated departure refusals and operator SIGINT; STOP and device release were reported, full evidence audit is OPEN. Mission 11 retains historical FAIL but +14.08 m² free raster gain. Candidate: existing three-sensor Vision Core, SLAM, Frontier + NBV, NavFn + DWB first / MPPI comparison, consistent obstacle representations, existing UnifiedUart. Step 87.1 is traction-disconnected inventory, not implementation or physical motion. New stage repository/workspaces are named `SIEE-Multi-Sensor-Active-Spatial-Exploration`; migration must be verified separately. Read [Step 87 handoff](docs/handoffs/SIE_STEP87_MULTI_SENSOR_ACTIVE_SPATIAL_EXPLORATION.md) for scope and recovery. No firmware, calibration, source or approved contracts changed by the transition.


## Step 86.1 frontier retry hotfix · 2026-12-06

Mission 11 `h84Ov8` remains **FAIL** after an incorrect `DepartureContext` attribute lookup. Before the exception, the robot completed two routes, reached 3.138 m from the start by odometry and added 14.08 m² of free raster area. The controller confirmed STOPPED and both device leases were released. Step 86.1 uses canonical `resolution_m` for frontier retry sampling. Both focused retry cases and the existing regression suite passed. The same NavFn + RPP profile is prepared for the next supervised mission. [Evidence, limits and operator command](docs/handoffs/SIE_STEP86_MINIMAL_EXPLORATION.md#step-861-frontier-retry-hotfix)

## Step 86 minimal exploration candidate · 2026-12-06

The default `explore-apartment` profile uses NavFn, RPP and a nonblocking frontier selector. It requests native plans before considering support for an actual departure. Coherent localization, LD19, wheel odometry, UnifiedUart and Step 78 recovery remain in use. State Lattice, Spin, speculative Spatial Experience strategy selection and mandatory route decomposition are opt-in. Verified maneuver history is retained in World State.

Mission 10 remains `PASS / OPERATOR_CANCELLED`, exploration incomplete after 83.3 mm with no map growth. The Step 86 host replay reproduced the 206 followed by a distinct planner request. Mission 7 replay classified 183 of 184 stationary refusals as repeated after the first observed failure. The original cusp FAIL and all physical records remain preserved. Native Pi verification of Step 86 and physical apartment coverage are OPEN. [Preflight, evidence and exact commands](docs/handoffs/SIE_STEP86_MINIMAL_EXPLORATION.md)

## Step 84 mission acceptance · 2026-12-06

**Accepted for one supervised Step 85 apartment exploration.** State 303, boundary UNKNOWN departure and the nonblocking runtime passed native Jazzy verification with mock UART. The original cusp in `807HXz` remains **FAIL for terminal precision**. Confirmed STOP left a 29.581 mm XY error against the unchanged 20 mm goal tolerance. The motion evidence remains valid. The mission marks the goal unsuccessful and uses fresh localization at the actual stopped pose to reconsider admissible alternatives.

Mission 10 is prepared for separate operator authorization. Use one START, autonomous goal selection and recovery, existing collision/STOP protections and the independent cutoff. The objective remains all accessible rooms and one unified occupancy grid. Physical exploration capability and precision positioning remain open. No firmware, traction, calibration or SLAM/Nav2 settings changed. [Acceptance scope, evidence and operator command](docs/handoffs/SIE_STEP84_SPATIAL_RUNTIME.md#mission-acceptance-scope)

## Step 82 consistent spatial departure · 2026-12-05

The eighth physical mission remains `PASS / OPERATOR_CANCELLED`, exploration incomplete. Its original strict departure refusal at cell `[70,74]` was reproduced for 12/12 recorded plans. Strategy and maneuver execution now use the same spatial check. It requires independently supported local clearance and confines any global UNKNOWN exception to continuous exit from the verified initial footprint. Encoder-time TF gaps remain OPEN. The ninth trial retains the State Lattice, RPP, Spin, Spatial Experience and Step 78 recovery profile. [Replay, acceptance scope and operator commands](docs/handoffs/SIE_STEP81_MANEUVER_EXECUTION.md#step-82-consistent-spatial-departure)

## Step 81.2 native acceptance · 2026-12-05

Jazzy accepted the original State 303 rotation, reverse and forward sequence using mock UART. The original cusp passed and the independent final DDS graph was empty. The eighth supervised exploration is prepared with opt-in State Lattice, RPP, Spin, maneuver execution and Spatial Experience. NavFn + RPP remains the rollback profile. Physical validation is pending separate operator authorization. [Verified evidence and operator procedure](docs/handoffs/SIE_STEP81_MANEUVER_EXECUTION.md#step-812-native-acceptance-and-eighth-mission)

## Step 81.1 explicit rotation · 2026-12-05

Native Jazzy Step 81 accepted the forward-to-reverse cusp and the State 303 translation sequence conditional on heading placement. The opt-in Step 81.1 Spin candidate keeps the original heading primitive and uses the existing UnifiedUart owner. Full State 303 with native Spin and physical acceptance remain OPEN. [Evidence and Jazzy command](docs/handoffs/SIE_STEP81_MANEUVER_EXECUTION.md#step-811-explicit-rotation)


## Step 81 maneuver execution · 2026-12-05

Step 80 comparative evidence is preserved. NavFn + RPP stays the working baseline. The opt-in State Lattice + RPP candidate uses existing execution authority at required direction transitions. The State 303 heading correction and native segmented acceptance remain open. [Evidence and Jazzy procedure](docs/handoffs/SIE_STEP81_MANEUVER_EXECUTION.md)

## Step 80.4 integrated maneuver fixture · 2026-12-05

The prior Pi comparison demonstrated reverse with State Lattice + RPP and a pure-rotation progress failure. Step 80.4 verifies the host reverse and cusp execution path with the existing supervisor and mock UART. Native integrated Jazzy profiles remain open. [Evidence, limits and Pi command](docs/handoffs/SIE_STEP80_4_INTEGRATED_MANEUVERS.md)

## Step 80 spatial experience checkpoint · 2026-12-05

Seventh mission `r4F1gY` remains `PASS / OPERATOR_CANCELLED`, `EXPLORATION_INCOMPLETE`. Step 80 adds an opt-in maneuver experience and departure strategy candidate. The existing NavFn + RPP runtime profile remains the default. State Lattice + reverse-capable RPP is an isolated verification profile. Pi Jazzy plugin results and physical acceptance remain open. ARCH-014 and all existing physical protections apply. [Evidence and Jazzy procedure](docs/handoffs/SIE_STEP80_SPATIAL_EXPERIENCE.md)

**Sixth autonomous mission.** Step 78 Phase B completed one physical recovery cycle. The mission remains FAIL due to the later RIGHT direction fault. Step 79 adds direction evidence and alternative approach selection. [Review and verification](docs/handoffs/SIE_STEP79_ADAPTIVE_NAVIGATION.md)


**CURRENT CHECKPOINT — 2026-12-04, Step 78.** FACT: Phase A physically accepted for supervised manual DIRECT PWM recovery: seven motion blocks, seven confirmed stopped states and new command epochs, no ESP32 reboot, final STOPPED and UART released. This is not collision-avoidance acceptance. Phase B executable `a7896c3e527bb2756027fc2a031bdc4d47068e12` is published and software verified (212 host tests, 3 real DDS/mock-UART tests on Lyrical); Pi Jazzy and sixth supervised autonomous exploration remain OPEN. Reuse installed Phase A image SHA-256 `e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`. Next: the Jazzy mock-UART fixture via `piecake.local`, then separately authorized `explore-apartment` with `motion_recovery_capability=true`. No new calibration, traction parameters or firmware change. [Autonomous recovery handoff](docs/handoffs/SIE_STEP78_AUTONOMOUS_MOTION_RECOVERY.md) · [Manual acceptance and evidence](docs/handoffs/SIE_STEP78_MANUAL_MOTION_RECOVERY.md).


**Historical Step 77.7.1 preparation (superseded by current checkpoint).** Autonomous exploration uses a geometry-consistent SLAM-only scan and a three-entry TF queue. The Step 77.7 A application image is built and its rollback verified. The first Pi startup failed on the driver range-limit assumption; the correction passed motor-off on Pi, and the fifth powered mission ended with LEFT BREAKAWAY_NOT_FOUND. Step 78 addresses recovery rather than repeating that trial. [Evidence, deployment and rollback](docs/handoffs/SIE_STEP77_7_STABILITY_HANDOFF.md#step-7771--slam-observation-reliability-and-firmware-preparation)


**Historical Step 77.7 integrated stability.** Separate candidates address traction after COAST, autonomous planned arrival heading and optional collision evidence. Software verification is complete and the subsequent fifth supervised exploration ended in a motion block. [Evidence, commits and rollback](docs/handoffs/SIE_STEP77_7_STABILITY_HANDOFF.md)

**Velocity Smooth load recovery.** Candidate `d13e2b4` uses current encoder speed and signed recovery progress to allocate the existing PWM ramp. BPuxDN fixed-input replay and native protections passed. Physical validation remains part of autonomous apartment exploration. [Evidence, tests and rollback](docs/diagnostics/esp32_traction_trace_deployment_step77_6.md#velocity-smooth-load-recovery-candidate)

**Second autonomous trial, 2026-12-04.** Observed free map area grew by 6.24 m². An ESP32 fault latch ended the mission. The host now invalidates old STOP evidence and captures the latched controller state during emergency cleanup. Physical completion remains open. [Trial analysis and replay](docs/handoffs/SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#second-physical-trial-and-fault-shutdown)

**Autonomous mission trial, 2026-12-04.** The first physical run generated goals without operator coordinates and ended safely on CANCEL with no map growth. The viewpoint and UNKNOWN-start recovery correction is software-verified. Physical mission completion remains open. [Trial analysis and replay](docs/handoffs/SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#first-physical-trial-and-viewpoint-correction)

**DECISION — OWNER_APPROVED, 2026-12-04.** Autonomous Mission Runtime is the primary mobile MVP. The operator submits apartment exploration and authorizes one powered session. SIE selects goals autonomously and saves a unified map. Manual navigation and diagnostics remain engineering tools. Precision Approach continues independently of autonomous MVP development. [Runtime and verification handoff](docs/handoffs/SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md)

**ARCH-014 Jazzy verification, 2026-12-04.** Executable `234a5f0` passed 29/29 motor-off fixture and regression tests on Pi 5, including both real DDS fixtures. Physical Precision Approach and residual TF observability remain open. Remediation remains PARTIAL and compliance OPEN. [Evidence and next experiment](docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md#integrated-jazzy-verification-and-precision-approach-readiness)

**ARCH-014 goal recovery.** Candidate `a142c57` passed 147 local software tests. Recoverable Nav2 failures can return to goal selection after verified action termination and, where execution was acquired, verified STOP and settle. Live Jazzy and physical validation remain open. [Handoff](docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md#goal-recovery-and-completion)

**Current continuation — 2026-12-03.** ARCH-014 audit completed, remediation partial, compliance open. Executable revision `9df383751ea2cc8e06eee274b28ba8a2239b09bc` passed 130/130 software tests, including the m2Z9MY mock regression. This revision has no Pi deployment or physical validation. Firmware and Precision Approach are unchanged. [Current handoff](docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md)

**ARCH-014 R28/R29 follow-up.** Pi Jazzy synthetic DDS verification at `7a176de4` passed with a known one-shot discovery gap. STOP used mock UART. Candidate `515e11d` handles retained one-shot receipts after discovery and passed local verification. Full coverage and live verification of that correction remain open. [Evidence, measured latency and open boundaries](docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md#pi-jazzy-runtime-verification-and-delayed-attribution)

**Step 77.5 — functional navigation session.** The operator authorizes the session once. Nav2 plans and follows successive goals on the existing UnifiedUart loop. A Nav2 goal failure returns to goal selection after verified STOP if a FollowPath action was sent. The supervisor performs no occupancy-grid footprint admission or parallel swept-route check. The Pi run `xIofBj` reached the forward goal and aborted the return during rotation under `SimpleProgressChecker`. The supervised configuration now selects native `PoseProgressChecker` with an offline-checked angular criterion. The updated configuration awaits live verification. [Session handoff](docs/handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-775--session-authorized-navigation)

**Historical Step 77.3 checkpoint.** The owner accepted Step 77.3 as `LIVE_INTEGRATION_PASS` on Pi Jazzy at `f8edc3931b0bad2da7901b7d7d2b6c80a0bfa742`. One UART owner produced 92 valid odometry estimates from 93 encoder reads. Scan-time input TF was available for 95/95 scans and the map chain for 85/85 after initialization. The run stayed disarmed with zero submitted goals. The next step is supervised live Nav2 motion. `navigation_admitted=false`, `powered_motion_authorized=false`. [Step 77.3 evidence and limits](docs/handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-773--pi-jazzy-motor-off-integration)

**FACT — Step 77.2 checkpoint.** Step 77.2 is software-verified at host commit `95a5ce14d39cb785b8a69930bdb75031e90d456a`. Nav2 stamped velocity uses the existing UnifiedUart command and encoder loop. All 14 adapter cases and 65 execution regressions passed. The four broader failures reproduced on the starting commit. At that checkpoint, Pi Jazzy graph verification and independent physical stopping were open. `navigation_admitted=false`, `powered_motion_authorized=false`. [Step 77.2 results](docs/handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-772--nav2--unifieduart-software-integration)

**FACT — Velocity Smooth baseline.** The owner accepted `VELOCITY_SMOOTH_WORKING_BASELINE` at source `445c994854cc44f06ec1ca7056e12a3408d489d5`. The supervised session recorded 3976 odometry publications, no refusals and final STOPPED. The operator reported that pronounced jerks disappeared and in-place turns were confident. The 21 native and 65 host test results and earlier FAIL evidence remain part of that baseline. [Velocity Smooth evidence](docs/handoffs/SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md)

**DECISION — OWNER_APPROVED, 2026-12-02.** First achieve confident autonomous movement, LiDAR/SLAM mapping, localization, route planning/replanning and exploration of all accessible rooms in the apartment. Save a unified map when reachable unexplored goals are exhausted; report inaccessible/unknown areas. Then return AR0234 and OV9281 for object detection and distance measurement, reusing validated calibration and association knowledge. Cameras are deferred from object perception, not removed from the architecture or waived as a possible safety input. LD19 below-plane obstacles and independent physical stopping remain open. No artificial mission-length or room limits. Nav2 is a replaceable capability, not the Decision Engine or World State authority. Codex is permitted for this transition/documentation and commits; hardware authorization remains separate.

**DECISION — 2026-11-26:** The owner froze `STEREO_LIDAR_LOCAL_SPATIAL_CORRESPONDENCE_DIAGNOSTIC_COMPLETE`. Step 71 adds source-bound AR0234 semantics to the existing OV9281–LD19 diagnostic. Preserve the calibrated artifacts, existing diagnostic policies and disabled admission flags. [Step 70 local correspondence freeze](docs/diagnostics/stereo_lidar_local_correspondence_v1.md#step-70-freeze-2026-11-26).

**DECISION — sensor baseline, 2026-11-26:** Preserve the diagnostic freeze `TEMPORAL_ASSOCIATION_DIAGNOSTIC_COMPLETE`, the current `latest_pair` selection with zero added association wait, the independent RGB–Stereo and RGB–LD19 links, and all existing calibration and Vision Core behavior. For new work, read the [Step 57 evidence and limits](docs/handoffs/SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md#step-57-diagnostic-baseline-freeze-2026-11-26) and [Spatial Association v1 handoff](docs/handoffs/SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md). Keep all admission flags false. The ESP32 v13 brake FAULT remains a separate blocker.

**FACT / DECISION — historical v15 checkpoint.** Step 75.3b closed as
`WHEEL_ENCODER_TELEMETRY_QUALIFIED_MOTOR_OFF` on ESP32 v15. Traction
power disconnection and v13 evidence backups were confirmed for that
qualification. The v13 `BOUNDED_DISTANCE_LIMIT / ENCODER_LIMIT_REACHED`
fault remains open. Motion, flash, fault acknowledgement, and reboot each
require their existing separate authorization.
[Step 75.3b results and limits](docs/diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure) · [v13 brake evidence](docs/handoffs/SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md)

## Scope

This repository is the implementation workspace for SIE. The current cross-project state is recorded in `PROJECT_CONTEXT.md`; it must be read before an engineering task. The active implementation includes DECXIN OV9281 stereo, AR0234 RGB semantics, and ROS 2 integration on Raspberry Pi 5.

Before changing V6 calibration, guard, runtime, capture, or validation code, read:

```text
vision_core/vision_benchmark/hardware_audit/stereo_calibration_v6/V6_HANDOFF.md
```

If that file is not present in the repository, stop and ask for it. Do not reconstruct the current state from filenames alone.

## Required reading order

For every engineering task:

1. Read `AI_CONTEXT.md` as the repository entry point.
2. Read `PROJECT_CONTEXT.md` for current state, accepted decisions, blockers, and safe continuation.
3. Read the applicable approved and frozen Engineering Specifications, including the Phase 1 `ES-000` through `ES-006` set when relevant.
4. Read the applicable canonical architecture, rules, data-model, spatial-model, Evidence Graph, and Data Contract documents.
5. Read this `AGENTS.md` for operational working rules.
6. Read the version-specific handoff, such as `V6_HANDOFF.md`.
7. For Shadow/cart work, read `docs/handoffs/WORKING_BASELINE.md` for already
   demonstrated Pi results and the exact boundary of each result. Consult its
   linked primary reports before contradicting or repeating a completed step.
8. For Fast Shadow or Graphify work, read `docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md` and follow its primary evidence links; do not treat its historical snapshots as live runtime verification.
9. Inspect the implementation, tests, reports, and current working tree.

Reading order does not change normative precedence. If documents disagree, use the precedence defined below.

## Operator command: read-only engineering-memory restoration

The exact command `восстанови память SIEE` requests a read-only recovery
of engineering context in the current or a new chat. Read the latest
`AI_CONTEXT.md`, `PROJECT_CONTEXT.md`, approved applicable ES/Data Contracts,
this `AGENTS.md`, `docs/handoffs/WORKING_BASELINE.md`,
`docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md`, latest Shadow/diagnostic
handoffs, code and linked primary results. Check relevant GitHub/Drive copies
and available branch/commit evidence; do not assume Pi access or Graphify
extraction happened. Return a short Russian summary of verified state,
decisions, uncertainty, source versions and **one next MVP step**. When access
is incomplete, say so. This command does not change files, regenerate graphs,
or run code, ROS, cameras or motors. Only the separate `обнови документ` /
`обновить документ` commands authorize coordinated context writes.

## SIE project identity and purpose

**SIE** is short for **Spatial Intelligence Engine**, pronounced **SEE**. SIE turns
heterogeneous observations of the physical world into a continuously updated,
evidence-backed world model for reliable engineering decisions and safe actions.

Use SIE in current and future documentation. Preserve SIEE where it identifies
the historical experimental stage in evidence and development records. Keep
existing technical identifiers unchanged.
[Canonical naming decision](PROJECT_CONTEXT.md#project-name-and-compatibility)

The project follows this direction:

```text
seeing -> understanding -> deciding -> acting
```

SIE is not an LLM, VLM, VLA, computer-vision library, ROS 2 replacement, or generic workflow engine. Those systems may be replaceable components or integration surfaces. The durable product is the architecture, data contracts, evidence chain, world state, and decision discipline that remain valid when a camera, model, algorithm, or middleware implementation changes.

Observations may come from physical sensors or trusted external engineering sources such as BIM/CAD data, PLC state, maps, and approved operator input. Their origin and authority must remain explicit.

Apply the owner-approved [Fundamental Architecture Principles](PROJECT_CONTEXT.md#fundamental-architecture-principles) to each architecture and implementation task. Preserve source independence, the evidence needed for each association level, and independent safety behavior.

Apply the [Knowledge Architecture Principles](PROJECT_CONTEXT.md#knowledge-architecture-principles) when documenting or reviewing interpretation and information acquisition. Preserve evidence requirements, existing module ownership, and authorization and safety gates.

Apply the [Responsible Autonomy and Decision Governance Principles](PROJECT_CONTEXT.md#responsible-autonomy-and-decision-governance-principles) when reviewing proposed decisions and execution paths. Check authorization and human oversight, and preserve independent runtime safety.

Apply the [Mission and Practical Intelligence Principles](PROJECT_CONTEXT.md#mission-and-practical-intelligence-principles) when assessing task feasibility and execution alternatives. Distinguish verified executor capabilities from intended ones, and use physical evidence to assess completion.

Apply the [Experience, Learning and Controlled Evolution principle](PROJECT_CONTEXT.md#experience-learning-and-controlled-evolution) with the existing evidence, validation, and authorization rules. Its detailed learning mechanisms require implementation-level approval. Use the [MVP Continuation Checkpoint](PROJECT_CONTEXT.md#mvp-continuation-checkpoint) for the project objective and the [spatial navigation handoff](docs/handoffs/SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#step-756-nav2-integration-preparation) for the current navigation checkpoint.

Apply [Task-Sufficient Accuracy over Component-Level Precision](PROJECT_CONTEXT.md#task-sufficient-accuracy-over-component-level-precision) when evaluating component performance. Tie sufficiency to the intended task and preserve independent evidence, uncertainty, and safety gates.

Apply [Hardware Independence and Capability-Aware Adaptation](PROJECT_CONTEXT.md#hardware-independence-and-capability-aware-adaptation) when working across sensors, actuators, or platforms. Use the existing contracts to verify capability and current availability. Preserve World State admission, independent safety, and execution authorization when considering alternatives.

## Canonical information flow

```text
Raw Observation
  -> Observation
  -> Measurement
  -> Interpretation
  -> Fact
  -> World State
  -> Decision
  -> Action
```

Do not collapse adjacent stages or promote data to a later stage merely because it looks plausible.

- **Vision Core** performs perception and measurement. It may emit `Observation` and, after all applicability gates pass, `Measurement`.
- **Geometry Engine** owns transformations between explicit reference frames.
- **Knowledge Engine** owns engineering knowledge, constraints, and approved domain rules.
- **World State Manager** is the only component allowed to update entity-centric `World State` from verifiable `Fact` records.
- **Task Evaluator** evaluates task state and outcomes; it does not make decisions.
- **Decision Engine** decides using `World State`, `Knowledge Engine`, and `Task Evaluator` outputs.
- Execution components perform an approved `Action` and must preserve its link to the originating `Decision`.

## Non-negotiable architectural invariants

- Exchange data only through approved SIE Data Contracts. Library-specific arrays, tensors, OpenCV objects, ROS-specific messages, and similar structures are implementation details, not canonical contracts.
- Every spatial value must declare `reference_frame`, physical `unit`, `confidence`, and provenance. A spatial value without a valid reference frame is not usable for an engineering decision.
- A `Measurement` is quantitative and must state units, reference frame, confidence, provenance, timestamp, and the calibration or method used to produce it.
- `World State` may contain only verifiable `Fact` records with source, timestamp, confidence, and evidence linkage.
- Every entity must have stable identity, state, properties, and lifecycle semantics. Do not use display labels as identity.
- Every `Fact`, `World State` update, `Decision`, and `Action` must be traceable back to source `Observation` records through the Evidence Graph.
- Calibration is a registry, provenance record, and applicability gate. Unknown, invalid, expired, or out-of-scope calibration must block `Measurement` emission.
- Processing cycles must be deterministic and reproducible from declared inputs, versions, configuration, calibration, and policy.
- Insufficient confidence, missing evidence, stale inputs, or an applicability failure requires additional observation or a safe refusal. Never convert uncertainty into an unmarked best guess.
- Diagnostic estimates may be recorded for analysis, but they must remain clearly separated from approved `Measurement`, `Fact`, and `World State` data.

## Durable repository memory and source of truth

Use the following normative precedence when repository artifacts disagree:

1. approved and frozen Engineering Specifications, including the Phase 1 `ES-000` through `ES-006` set;
2. canonical architecture, rules, data-model, spatial-model, Evidence Graph, and Data Contract documents;
3. `AI_CONTEXT.md` as the concise repository entry point;
4. version-specific handoffs such as `V6_HANDOFF.md`;
5. implementation code, tests, examples, generated reports, and filenames.

`AGENTS.md` defines operational behavior for Codex. It must apply the normative documents above and must not silently redefine them. Higher-precedence normative artifacts win. If a conflict cannot be resolved from the repository, stop and report the exact conflicting statements.

`World State` is the operational source of truth about the current modeled physical world. It is not the normative source of truth for repository architecture or Data Contracts.

Keep durable knowledge separate from session state:

- record accepted design decisions and invariants in canonical documents;
- record version-specific evidence, hashes, commands, results, limits, and open items in the relevant handoff;
- label hypotheses, pending measurements, and proposed policy changes explicitly;
- never rewrite an unverified claim as an established fact;
- update the handoff in the same change that materially alters a validated implementation, activation state, operating envelope, or next-step sequence.

`PROJECT_CONTEXT.md` is the change-controlled project snapshot. The operator
commands `обновить документ` and `обнови документ` are equivalent and require
updating BOTH `PROJECT_CONTEXT.md` and
`docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md` together. For each,
synchronize the current repository content with its existing private Google
Drive copy, append a dated change record, and verify both copies match.
Do not update either automatically after ordinary conversation. The Graphify
handoff is an engineering index and history, not a normative specification;
refresh Graphify graphs only after explicitly running extraction.

Changes to frozen SIE contracts follow this lifecycle:

```text
Research -> Draft -> Engineering Review -> at most 1-2 revisions -> Approved -> Freeze -> Implementation
```

Implementation convenience is not sufficient reason to bypass this lifecycle or weaken an invariant.

## Project artifact storage

- For each new SIE topic, use a dedicated folder inside the main SIE project folder in Google Drive.
- Save completed logical blocks as they become ready. Do not wait for the entire topic to finish.
- Preserve existing Drive organization and file identity. Replace or version the corresponding artifact instead of creating uncontrolled duplicates.
- Calibration datasets, manifests, checksums, policies, reports, scripts, validation evidence, architecture documents, and reproducibility records must have a durable project copy.
- Local files are working copies and must not be the only persistent record.
- If Google Drive is unavailable, prepare the local artifact, report the pending upload explicitly, and never claim that it was saved remotely.

## Working rules

- Explicitly enforce the owner-approved [NO RESTRICTIONS rule](PROJECT_CONTEXT.md#no-restrictions)
  in every implementation and code review. Do not introduce artificial
  operational, architectural, functional, or experimental restrictions.
  Preserve essential physical safety mechanisms and require explicit
  project-owner approval before adding any restriction.
- Inspect the working tree and relevant files before editing.
- Before proposing a Raspberry Pi or cart test, check the operator's stated
  available people, equipment and setup. Do not request a scene the operator
  cannot stage. Use recorded offline evidence for unavailable scenarios and
  label the live case as untested.
- Before giving a Pi command for changed code, trace its launcher permissions
  and invocation, then exercise the changed input path through the worker
  output, adapter and decision using the closest available fixture. Run the
  smallest relevant shell and contract checks. If the actual hardware path
  cannot be exercised locally, say so and keep the first Pi run motor-off.
- When a field run refuses, identify which guard failed from its evidence and
  test that cause locally before requesting another run. Preserve the prior
  successful timing, calibration and motion results instead of repeating them.
- Treat existing user changes as authoritative. Do not overwrite unrelated modifications.
- Check SHA-256 before replacing any frozen artifact, calibration, activation record, review, policy, guard, or runtime file.
- Preserve raw datasets. Never edit, rename, reorder, rescale, rectify, recompress, or overwrite frozen source images.
- Do not silently correct depth with a scale factor or offset.
- Every spatial measurement must declare its `reference_frame`.
- A depth value may become an SIE `Measurement` only after calibration, temperature, ROI, and quality gates pass.
- Challenge a calibration with fresh checkerboard and physical near/mid/far validation before activation or policy expansion.
- Keep V6 work isolated from V5. Add new versioned files instead of modifying validated V5 files.
- After Python changes, run `python3 -m py_compile` on every modified Python file and the smallest relevant diagnostic or guard test.
- Report exact paths, commands, outputs, and SHA-256 values. Do not report a test as passed unless it was actually executed.

## Protected V5 reference implementation

Do not modify these files unless the user explicitly requests a V5 change:

```text
vision_core/vision_benchmark/hardware_audit/capture_raw_stereo_pairs.py
vision_core/tools/sie_ds18b20_serial_bridge.py
vision_core/tools/run_guarded_stereo_v5.py
vision_core/stereo/guarded_runtime.py
vision_core/stereo/stereo_calibration_guard.py
vision_core/config/runtime/stereo_calibration_v5_runtime_policy_v3.json
```

Known reference hashes:

| File | SHA-256 |
| --- | --- |
| `capture_raw_stereo_pairs.py` | `0df83f99a6f47a498ca68d41a629fdd999c9278811e35867834f5b09f68378a8` |
| `sie_ds18b20_serial_bridge.py` | `0de8d8454dd6a130fefe70ab45c9cb39dcab3c1f628a1e79fdf4e416b5ed8dc5` |
| `run_guarded_stereo_v5.py` | `47519a5e36b28891e1c8898422edab8dad2ea1f7e5e5fba6449fc11f71c78218` |
| `guarded_runtime.py` | `1a4763572768f402db3c782639c413a15e604a4013be5d1bd1aa5198859d648b` |

If a local hash differs, do not overwrite the file. Inspect the diff and report the mismatch.

## Canonical stereo image semantics

V6 deliberately uses the proven V5 mapping:

| Combined frame region | Physical camera | Saved/runtime semantic |
| --- | --- | --- |
| left half, `x=0:1280` | physical RIGHT | `right_raw` / `right` |
| right half, `x=1280:2560` | physical LEFT | `left_raw` / `left` |

Do not reverse this mapping based on display position, board orientation, filename order, or temperature sensor labels.

Capture contract:

```text
V4L2, MJPG, 2560x800, 60 FPS, buffer size 1, auto_exposure=3
```

The physical baseline measured on the module is `65.1 mm`.

## Temperature channel contract

Final physical mapping:

| Channel | Sensor | ROM | Placement |
| --- | --- | --- | --- |
| `camera_left` | S03 | `28F952990F510A0C` | rear of physical LEFT camera |
| `camera_right` | S02 | `28FE6BA3299C9AC4` | rear of physical RIGHT camera |
| `ambient` | S10 | `289452A555A32FDA` | free air away from the module |

Rules:

- `camera_left` and `camera_right` are gating channels.
- `ambient` is observational only. It must still be present, mapped correctly, finite, and fresh, but its numeric temperature must not block depth.
- Temperature state file: `/tmp/sie_h05b_temperature_state.json`.
- Maximum state age: `5.0 s`.
- Controller reset, stale state, invalid values, missing channels, or ROM mismatch must fail closed.
- Current provisional V6 envelope:
  - `camera_left`: `30.0000..32.3750 C`
  - `camera_right`: `31.1250..33.9375 C`
- Outside the envelope, preview may continue but SIE depth `Measurement` must be blocked.

Reference bridge command:

```bash
python3 vision_core/tools/sie_ds18b20_serial_bridge.py bridge \
  --port /dev/ttyUSB0 \
  --baud 115200 \
  --state-file /tmp/sie_h05b_temperature_state.json \
  --map camera_left=28F952990F510A0C \
  --map camera_right=28FE6BA3299C9AC4 \
  --map ambient=289452A555A32FDA \
  --startup-timeout-s 10 \
  --stream-timeout-s 5 \
  --console-interval-s 2
```

## Authoritative V6 calibration and runtime

Authoritative source calibration:

```text
/home/stanislav/sie_rgb_stereo_fusion/stereo_calibration_v6/
solution_joint_refine_corner_order_filtered_freeze_v2_run07/
stereo_params_v6.npz
```

Expected calibration SHA-256:

```text
bb8fb665c6e06e2cbb633cf4c3c61aa74933dd253c9c7950a8420591975dd5e7
```

V6 implementation files:

```text
vision_core/stereo/stereo_calibration_guard_v6.py
vision_core/stereo/guarded_runtime_v6.py
vision_core/tools/run_guarded_stereo_v6.py
vision_core/config/runtime/stereo_calibration_v6_runtime_policy_v1.json
```

Expected hashes:

| File | SHA-256 |
| --- | --- |
| `stereo_calibration_guard_v6.py` | `42e8eff34700030e32cc0c1419122cd8e23e1d88055fc943f604fefb1f2e0d05` |
| `guarded_runtime_v6.py` | `e9602d318021a934f61116c3b1f6f75e6277b0686eab0810cd387f1a109edee1` |
| `run_guarded_stereo_v6.py` | `2b4a30db75c7265ec800f943f3eb68502180ce054ccd849546b26a24b997bb79` |
| `stereo_calibration_v6_runtime_policy_v1.json` | `a26b4a9335296fe4f5584e4d6ba5a74a1eb03c795833c976db090c661e99464c` |

The V1 files above remain the immutable validated baseline. V2 is now
`DEPLOYED_CONDITIONAL` from the canonical operational repository
`/home/stanislav/dev_ws/sie`; V1 remains available only in the untouched rollback
snapshot at `/home/stanislav/dev_ws/src/sie`.

| V2 candidate artifact | SHA-256 |
| --- | --- |
| `vision_core/stereo/guarded_runtime_v6_v2.py` | `54ac3c7a9d64cbdf6c1eb7fe5c1470a77ff88a1527be81624699b0f9230df3d9` |
| `vision_core/tools/run_guarded_stereo_v6_v2.py` | `afc9d7a06674cd70a58082c7c1c4efe8a5ef0884a6fd39bb222c96b0cd29749f` |
| `vision_core/vision_benchmark/hardware_audit/stereo_calibration_v6/stereo_calibration_v6_runtime_hardening_review_v2.json` | `1d0f5ec650ab2b9a20f142380088cefa346af734b46cd31e0cf24b33eb653390` |
| `vision_core/vision_benchmark/hardware_audit/stereo_calibration_v6/stereo_calibration_v6_activation_conditional_v2.json` | `e38000102dd85bba56a0d256986d1ddf67d801fdb8b73d01e0d649a51333dc7d` |
| `vision_core/config/runtime/stereo_calibration_v6_runtime_policy_v2.json` | `0027a7914d474f9a50dc325260e730a03348e363f3e61f80609a4069cc7a2d71` |

V2 hardens API applicability by making `num_disparities` a required
keyword-only argument and accepting only `192` before matcher creation. It does
not change calibration, extended-range review, geometry, camera-half semantics,
rectification, depth computation, ROI, quality behavior, temperature envelope,
reference frame, or operating range. The active manual operator launch uses
`vision_core/tools/run_guarded_stereo_v6_v2.py` with
`vision_core/config/runtime/stereo_calibration_v6_runtime_policy_v2.json`.

Accepted deployment evidence is canonical-main smoke `run03`, status
`PASS_RUNTIME_V2_CANONICAL_MAIN_SMOKE`. Its Git report SHA-256 is
`8c3df6d9bc70515bf33b0157a08922fc22d06a7417805a2600079c1f70a9fb7f`; the
authoritative later deployment-state record is
`stereo_calibration_v6_runtime_v2_deployment_record_v1.json`, SHA-256
`18563245d47797bd6e5a8254a30f90089e9058042ffc79ac2249e85c93941c32`.
Earlier canonical-main smoke `run01` is not accepted because it contains two
sessions, and `run02` demonstrates fail-closed recovery rather than steady-state
deployment. The hardening review's `deployed=false` field remains immutable and
describes its predeployment state.

The V6 runtime must keep the V5 SGBM profile, including `num_disparities=192`, unless a separate versioned challenge proves a replacement.

## Frozen runtime limits

| Parameter | Value |
| --- | ---: |
| ground-truth validation range | `0.4..2.5 m` |
| accepted measured depth | `0.38..2.55 m` |
| minimum ROI valid ratio | `0.90` |
| maximum disparity MAD | `0.50 px` |
| maximum depth spatial MAD | `0.020 m` |
| ROI center | `(650, 350)` |
| ROI size | `100x100 px` |
| reference frame | `rectified_left_optical_frame` |

Depth can be computed outside `0.38..2.55 m` for diagnostics, but it must not be emitted as an approved SIE `Measurement` under the current policy.

Do not lower the near limit or increase the far limit from a single observation. Use a new versioned validation review and policy.

## Ground-truth reference

The current physical ground-truth datum is the front edge of the physical LEFT lens barrel:

```text
physical_left_lens_front_rim_frame
```

Runtime depth is expressed in:

```text
rectified_left_optical_frame
```

The axial conversion is not yet independently surveyed:

```text
Z_rectified_left_optical = Z_lens_front_rim + t_z
```

`t_z` is positive and pending. Until measured, direct differences between tape or laser readings from the lens rim and stereo optical-frame depth are cross-frame differences, not an approved scale or offset calibration. Hidden correction remains forbidden.

## Current status and safe next steps

- V6 runtime V2 is `DEPLOYED_CONDITIONAL` from `/home/stanislav/dev_ws/sie`.
- `/home/stanislav/dev_ws/src/sie` is retained untouched as a V1 rollback snapshot; rollback must be explicit and manual.
- The accepted steady-state deployment evidence is canonical-main smoke `run03`; `run01` and `run02` are not steady-state deployment evidence.
- Depth is reported as very good from approximately `390 mm` through `2000 mm`.
- Below approximately `390 mm`, SGBM support starts to fail as disparity approaches the `192 px` search limit.
- At approximately `3900 mm`, diagnostic depth around `3876..3890 mm` has been observed, but this is outside the approved runtime range and must remain non-emitting until an extended-range challenge passes.

Safe continuation:

1. Verify installed V6 hashes and linked JSON integrity.
2. Preserve the current conditional policy unchanged.
3. Independently survey `t_z` from the physical LEFT lens front rim to the optical reference.
4. If extended range is required, run a separate challenge at approximately `3000`, `3900`, and `4500 mm`, with at least three thermally stable repetitions per distance and a textured target fully covering the ROI.
5. Create a new review, activation record, and runtime policy version only after the challenge is accepted.
