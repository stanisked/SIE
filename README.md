# SIE — Spatial Intelligence Engine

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

**FACT / DECISION — sensor checkpoint, 2026-11-26:** Live AR0234/OV9281/LD19 Temporal Association is frozen as `TEMPORAL_ASSOCIATION_DIAGNOSTIC_COMPLETE`. The journal confirms independent camera and LD19 ROS header timing associations. Measurement, World State and motor admission remain disabled. Read the [Step 57 evidence and limits](docs/handoffs/SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md#step-57-diagnostic-baseline-freeze-2026-11-26) and [Spatial Association v1 handoff](docs/handoffs/SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md).

**FACT / DECISION — hardware checkpoint.** Deployed ESP32 v15 passed
the owner-confirmed motor-off wheel encoder telemetry qualification. The
v13 short-turn braking fault remains open.
[Step 75.3b closure](docs/diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure) · [v13 brake evidence](docs/handoffs/SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md)

Engineering architecture for robotic perception, spatial reasoning and decision support.

## Baseline Scope

This README describes the historical pre-consolidation repository baseline formed from the local `main` and the available `origin/main` histories dated 2026-07-22.

It is a descriptive entry point, not a normative replacement for approved Engineering Specifications or `AI_CONTEXT.md`. Later operational calibration, runtime, and validation state is outside the scope of this baseline. Historical calibration results below must not be interpreted as identifying the current operational calibration.

For the active Raspberry Pi 5, ROS 2, AR0234 RGB-to-OV9281 stereo work, read
[`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md). It is the change-controlled current
project snapshot and is updated only after the user gives the command
`обновить документ`.

**SIE**, pronounced **SEE**, is the name of the project, architecture, and future
product. Historical records may use **SIEE** for an earlier experimental stage of
the same project. [Canonical naming decision](PROJECT_CONTEXT.md#project-name-and-compatibility)

## Vision

SIE's mission is to protect humans and extend human capabilities through spatial intelligence. It is designed to help robots take on work that is hazardous, demanding, or difficult for people. [Mission and Practical Intelligence Principles](PROJECT_CONTEXT.md#mission-and-practical-intelligence-principles)

Robots should reason about the physical world using measurable, verifiable, and traceable information.

SIE transforms observations into calibrated measurements, evidence-backed world understanding, engineering decisions, and safe actions. Models and algorithms are replaceable implementation components, not sources of architectural authority.

The [Fundamental Architecture Principles](PROJECT_CONTEXT.md#fundamental-architecture-principles) describe how SIE integrates complementary knowledge into an entity-centric representation and uses it to guide interaction. They apply to the full architecture.

The [Knowledge Architecture Principles](PROJECT_CONTEXT.md#knowledge-architecture-principles) define Knowledge and its categories and describe how SIE handles insufficient information.

The [Responsible Autonomy and Decision Governance Principles](PROJECT_CONTEXT.md#responsible-autonomy-and-decision-governance-principles) establish the safety, authorization, and human oversight requirements for how SIE pursues assigned goals.

The [Fundamental Architecture Baseline](PROJECT_CONTEXT.md#fundamental-architecture-baseline) indexes the approved principles, including experience-based learning. The [MVP Continuation Checkpoint](PROJECT_CONTEXT.md#mvp-continuation-checkpoint) describes the mobile platform objective. The [spatial navigation handoff](docs/handoffs/SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#step-756-nav2-integration-preparation) records the current navigation checkpoint.

Use [Task-Sufficient Accuracy over Component-Level Precision](PROJECT_CONTEXT.md#task-sufficient-accuracy-over-component-level-precision) to evaluate whether component accuracy is sufficient for the intended task.

Hardware Independence and Capability-Aware Adaptation sets a design
requirement for operating across platforms using verified capabilities
and authorized interfaces.
[Owner-approved principle](PROJECT_CONTEXT.md#hardware-independence-and-capability-aware-adaptation)

## Engineering Principles

- Geometry First - spatial reasoning begins with geometry and physical constraints.
- Measured Reality over Predictions - predictions do not replace validated measurements.
- Evidence over Opinion - engineering conclusions require traceable evidence.
- Reference Frames Everywhere - every spatial value must declare an explicit `reference_frame` and physical unit.
- Replaceable AI Components - models may change without redefining the system architecture.
- Data Contracts Between Modules - modules exchange approved structured contracts rather than untyped internal state.
- Engineering Validation First - changes require reproducible physical validation before acceptance.
- Fail Closed - missing evidence, insufficient confidence, or failed calibration applicability must block promotion to a trusted measurement.

## Observation and Measurement

An `Observation` records what a sensor or trusted information source produced. Calibration does not produce an Observation.

A `Measurement` is a quantitative engineering result derived from Observation records using an applicable calibration or declared method. It must carry units, `reference_frame`, confidence, timestamp, provenance, and evidence linkage.

The local history adds the normative DM-008 requirement that every published Measurement include quantitative quality assessment and explainable evidence supporting acceptance or rejection. The historical Python scaffolding does not fully enforce DM-008 by construction, so object creation alone must not be treated as proof that the requirement passed.

## System Architecture

```mermaid
flowchart TD
    SOURCE["Sensors and Trusted Sources"]
    OBS["Observation"]
    CAL["Calibration Registry"]
    PERCEPTION["Perception"]
    MEAS["Measurement"]
    INTERP["Interpretation"]
    FACT["Fact"]
    WSM["World State Manager"]
    WORLD["World State"]
    KNOWLEDGE["Knowledge Engine"]
    TASK["Task Evaluator"]
    DECISION["Decision Engine"]
    ACTION["Action"]
    EVIDENCE["Evidence Graph"]

    SOURCE --> OBS
    OBS --> PERCEPTION
    CAL -. "applicability, geometry, provenance" .-> PERCEPTION
    PERCEPTION --> MEAS
    MEAS --> INTERP
    INTERP --> FACT
    FACT --> WSM
    WSM --> WORLD

    WORLD --> TASK
    WORLD --> DECISION
    KNOWLEDGE --> DECISION
    TASK --> DECISION
    DECISION --> ACTION

    OBS -.-> EVIDENCE
    MEAS -.-> EVIDENCE
    INTERP -.-> EVIDENCE
    FACT -.-> EVIDENCE
    DECISION -.-> EVIDENCE
    ACTION -.-> EVIDENCE
```

### Canonical Flow

1. Sensors and trusted information sources produce structured Observation records.
2. The Calibration Registry supplies applicability, geometry, and provenance. It does not create observations.
3. Perception components combine observations with applicable calibration to produce quantitative Measurement records.
4. Unknown, invalid, expired, or inapplicable calibration blocks Measurement emission.
5. Measurement records may support Interpretation, but Measurement and Interpretation remain distinct stages.
6. An Interpretation may produce a candidate Fact only when the claim is verifiable and linked to supporting evidence.
7. The World State Manager is the only component allowed to update entity-centric World State from valid Fact records.
8. The Task Evaluator assesses task state and outcomes. It does not make decisions.
9. The Decision Engine uses World State, Knowledge Engine rules, and Task Evaluator outputs to select an Action.
10. Every stage remains traceable through the Evidence Graph, and the complete processing cycle remains reproducible from declared inputs and versions.

### Architectural Boundaries

- Data Contracts cross module boundaries; OpenCV objects, NumPy arrays, tensors, and middleware messages remain implementation details.
- Spatial values without an explicit `reference_frame` are unusable for engineering decisions.
- World State contains only verifiable facts and may be updated only through its owning manager.
- Every Fact, World State update, Decision, and Action must remain traceable to source observations.
- Diagnostic estimates must remain separate from approved Measurements and World State.
- Insufficient confidence requires additional observation or safe refusal, not an unmarked best guess.

## Historical Implementation Status

At this pre-consolidation baseline, the repository contains early Vision Core and Geometry Engine implementations together with architecture and package scaffolding.

Implemented or represented in the historical tree:

- canonical `Observation` and `Measurement` dataclasses;
- stereo disparity, depth, ROI, quality, and geometry experiments under `sie_core`;
- `QualityReport` and `VisionFrameResult` prototypes;
- physical validation examples and tests;
- architecture, calibration, Evidence Graph, and World State documentation;
- early `sie` package scaffolding for contracts, evidence, geometry, measurements, decisions, temporal processing, and World State;
- CI, requirements, scripts, and configuration scaffolding.

Scaffold files and package presence do not imply completed runtime behavior or approved contract enforcement.

## Historical Validation Record

The following figures were recorded by the pre-consolidation branches for a historical stereo calibration baseline. They are retained for provenance only and do not identify the current operational calibration or authorize a runtime operating envelope.

### Stereo Calibration Baseline v2

| Metric | Historical value |
|---|---:|
| Stereo RMS | 0.479 px |
| Physical baseline | 65.10 mm |
| Solved baseline | 64.305 mm |
| Rectification median vertical error | 0.322 px |

### Historical Depth Checks

| Ground truth | Measured | Absolute error | Relative error |
|---|---:|---:|---:|
| 500 mm | 508.7 mm | 8.7 mm | 1.74% |
| 1000 mm | 1009.2 mm | 9.2 mm | 0.92% |

### Validation Methodology

The historical validation record describes:

- physically measured reference distances;
- frozen calibration parameters identified for the tested baseline;
- ROI-based median disparity estimation;
- repeated measurements;
- engineering acceptance criteria;
- cross-range checks;
- explicit separation between observed evidence and generalized performance claims.

Published metrics apply only to their recorded calibration, target, range, environment, and method. They are not general performance guarantees.

## Historical Repository Layout

The tree below describes the merged pre-consolidation Git baseline, not the final target architecture:

```text
SIE/
├── .github/              # CI and contribution templates
├── configs/              # Configuration scaffolding
├── decision_engine/      # Early decision-engine placeholder
├── docs/                 # Architecture and engineering documentation
├── examples/             # Example applications
├── experiments/          # Experiment scaffolding
├── geometry_engine/      # Geometry-engine placeholder
├── knowledge_engine/     # Knowledge-engine placeholder
├── scripts/              # Development and validation entry points
├── sie/                  # Emerging package layout, mostly scaffolding
├── sie_core/             # Implemented depth, geometry, quality, and contract prototypes
├── tests/                # Unit and validation tests
├── tools/                # Engineering utilities and placeholders
├── vision_core/          # Observation, Measurement, quality, and frame-result prototypes
└── README.md
```

The repository contains overlapping legacy and emerging package layouts. Their presence is historical evidence, not a decision that duplicate contracts or placeholder documents are canonical.

## Reproducibility Discipline

Engineering results should be reproducible from declared:

- source observations and evidence identifiers;
- calibration artifact and SHA-256;
- configuration and policy versions;
- software revision and dependency versions;
- hardware mapping and capture settings;
- reference frames and units;
- test method, acceptance criteria, and environmental conditions.

Historical validation environment recorded by these branches included Ubuntu 24.04, Python, OpenCV, ROS 2 Jazzy, MJPG stereo capture at 2560x800 and 60 FPS, and physical reference measurements. Calibration artifacts referenced by the historical README were stored externally and did not yet have a published repository artifact hash.

## Project Maturity

This baseline is an active research and engineering foundation. Public interfaces, package layout, and internal prototypes may change as approved architecture and Data Contracts are implemented.

README summaries are descriptive. Approved and frozen Engineering Specifications take precedence, followed by canonical architecture and Data Contract documents, then `AI_CONTEXT.md`.

## License

Copyright (c) 2026 SIE contributors. All rights reserved.

No open-source or commercial license is currently granted. See [LICENSE](LICENSE) for authoritative terms.
