# AI_CONTEXT.md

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

**DECISION — 2026-11-27.** The [Fundamental Architecture Baseline](PROJECT_CONTEXT.md#fundamental-architecture-baseline) is complete for the current MVP. The [MVP Continuation Checkpoint](PROJECT_CONTEXT.md#mvp-continuation-checkpoint) describes the project objective and the earlier Step 73 proposal. The [spatial navigation handoff](docs/handoffs/SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#step-756-nav2-integration-preparation) records the current navigation checkpoint.

**DECISION — 2026-11-26:** The owner froze `STEREO_LIDAR_LOCAL_SPATIAL_CORRESPONDENCE_DIAGNOSTIC_COMPLETE`. Step 71 adds source-bound AR0234 semantics to the existing OV9281–LD19 diagnostic. Preserve the calibrated artifacts, existing diagnostic policies and disabled admission flags. [Step 70 local correspondence freeze](docs/diagnostics/stereo_lidar_local_correspondence_v1.md#step-70-freeze-2026-11-26).

**FACT / DECISION — sensor checkpoint, 2026-11-26:** The owner closed Live Three-Sensor Temporal Association as `TEMPORAL_ASSOCIATION_DIAGNOSTIC_COMPLETE`. A SHA-matched Pi journal copy verified 82/83 RGB–Stereo and 80/83 independent RGB–LD19 conversion-header matches, including 80/83 joint matches. All 82 accepted camera matches agreed with Vision Core selection. The two earlier primary files are unavailable locally. For the next stage and remaining clock, latency and spatial limits, read the [Step 57 evidence and limits](docs/handoffs/SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md#step-57-diagnostic-baseline-freeze-2026-11-26) and [Spatial Association v1 handoff](docs/handoffs/SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md). All three admission flags remain false.

**FACT / DECISION — historical v15 checkpoint.** Step 75.3b closed as
`WHEEL_ENCODER_TELEMETRY_QUALIFIED_MOTOR_OFF` on ESP32 v15. The
operator confirmed traction power disconnection and verified v13 evidence
backups. Step 75.3c is closed as `ROS_WHEEL_ODOMETRY_MOTOR_OFF_QUALIFIED`
after the operator-reported stationary Pi integration pass. Physical
odometry accuracy and the v13 braking fault remain open. Navigation
admission remains false.
[Step 75.3b results and limits](docs/diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure) · [Step 75.3c results and limits](docs/diagnostics/wheel_odometry_v1.md#step-753c-motor-off-integration-closure) · [v13 brake evidence](docs/handoffs/SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md)

**DECISION — 2026-11-28.** Step 75.3d is closed as
`PRACTICAL_ODOMETRY_VALIDATION_COMPLETE_WITH_LIMITATIONS`. The completed run
retains its `FAIL`, and the separate offline result is `RECONCILED`.
Backward accuracy remains limited. Step 75.4 is closed as
`ROBOT_GEOMETRY_AND_FOOTPRINT_MOTOR_OFF_QUALIFIED` for the surveyed cart
and isolated static TF. Applicability relies on operator-reported launch
arguments and scan metadata. Rear caster coverage is visually assessed
and runtime parameter readback remains unverified.
[Step 75.3d closure](docs/diagnostics/wheel_odometry_v1.md#step-753d-practical-odometry-closure) ·
[Step 75.4 qualification](docs/diagnostics/robot_geometry_footprint_v1.md#pi-qualification-evidence)
[Task-Sufficient Accuracy over Component-Level Precision](PROJECT_CONTEXT.md#task-sufficient-accuracy-over-component-level-precision)

**DECISION — 2026-11-28.** Step 75.5a is closed as
`SLAM_TOOLBOX_SYNTHETIC_INTEGRATION_QUALIFIED`. Pi Jazzy mapping and TF
publisher attribution were demonstrated with synthetic inputs. Step 75.5b
is closed as `SLAM_TOOLBOX_LIVE_STATIONARY_MOTOR_OFF_QUALIFIED` from
operator-reported stationary map and pose output, scan-time TF coverage,
and UART release. Step 75.5c is closed as
`SLAM_TOOLBOX_LIVE_MANUAL_MAPPING_QUALIFIED` for one manually moved
indoor route. Functional localization and mapped coverage were observed
during motion. Absolute physical accuracy remains unverified. Step 75.6a
is closed as `NAV2_PLANNER_DEPENDENCIES_QUALIFIED` based on operator Pi
readback. Step 75.6b is closed as
`NAV2_RECORDED_MAP_GLOBAL_PLANNING_QUALIFIED` on Pi Jazzy with the real
recorded map. Step 75.6c prepares stationary live global planning from
audited localization and the live SLAM map. Its first Pi trial stopped
at LD19 discovery. The next attempt reached a live map and refused an
occupied footprint and incomplete native TF receipt coverage. Both raw
captures were verified. The later stationary filtered v1 Pi trial
failed the footprint check. Offline v2 retains ambiguous returns.
The LD19 mount was redesigned on 2026-11-30. Step 75.6c.3 is suspended
for the previous assembly. The revised 0.465 m scan plane and candidate
TF require a new isolated qualification. Earlier Camera–LiDAR transforms
are incompatible. The World State Manager remains the sole writer of
accepted spatial facts.
[Step 75.5a closure](docs/diagnostics/slam_toolbox_step75_5a_jazzy_attribution.md#pi-synthetic-qualification-closure) ·
[Step 75.5b evidence](docs/diagnostics/slam_toolbox_step75_5a.md#step-755b-stationary-motor-off-qualification) ·
[Step 75.5c evidence](docs/diagnostics/slam_toolbox_step75_5c_manual.md#step-755c-manual-mapping-qualification) ·
[Step 75.6 audit and plan](docs/diagnostics/nav2_motor_off_preparation_20261128.md) ·
[Step 75.6b recorded-map qualification](docs/diagnostics/nav2_recorded_map_step75_6b.md#raspberry-pi-qualification) ·
[Step 75.6c live planning](docs/diagnostics/nav2_live_global_planning_step75_6c.md) ·
[LD19 mount v2 qualification](docs/diagnostics/robot_geometry_footprint_v2.md)

**DECISION — 2026-11-28.** Adapt to the available platform's verified
capabilities, current state, and authorized interfaces. Use the existing
evidence, decision, and execution boundaries when selecting alternatives
or refusing a task.
[Hardware Independence and Capability-Aware Adaptation](PROJECT_CONTEXT.md#hardware-independence-and-capability-aware-adaptation)

# Spatial Intelligence Engine (SIE)

Version: 0.2

Status: Approved

This file has higher priority than implementation examples.

When examples conflict with Engineering Specifications, Engineering Specifications always take precedence.

When Engineering Specifications conflict with this file, Engineering Specifications take precedence.

## Purpose

This document is the primary entry point for AI assistants working on the SIE repository.

Its purpose is to establish a shared engineering context before generating architecture, code, experiments, or documentation.

Every AI assistant shall read this document before performing any engineering task.

After reading this file, read `PROJECT_CONTEXT.md` for the current cross-project snapshot, then the applicable approved and frozen Engineering Specifications and canonical Data Contracts, `AGENTS.md`, the relevant version-specific handoff, and the implementation under inspection.
For current Fast Shadow / Graphify tasks, include `docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md` in the version-specific handoff review.

The operator commands `обновить документ` and `обнови документ` are equivalent.
Either command authorizes a coordinated update of BOTH `PROJECT_CONTEXT.md`
(the project snapshot) and `docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md`
(the code-dependency map and experiment/LLM continuation journal). Update each
repository file and its existing private Google Drive copy; verify both pairs
match before reporting completion. Preserve later evidence and keep technical
changes distinct from documentation updates. Graphify graphs are refreshed only
when the source checkout is available and a new extraction is actually run;
do not claim automatic regeneration. The project snapshot remains subordinate
to the normative precedence below.

## Read-only engineering-memory restoration command

The exact operator command `восстанови память SIEE` means **restore engineering
context by reading current sources**, including in a fresh ChatGPT/Codex chat.
It is NOT equivalent to the write commands `обнови документ` /
`обновить документ` and does not authorize edits, new extraction, camera or
motor operations.

On this command: read the latest accessible `AI_CONTEXT.md`,
`PROJECT_CONTEXT.md`, applicable approved ES/Data Contracts, `AGENTS.md`,
`docs/handoffs/WORKING_BASELINE.md`,
`docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md`, relevant current
diagnostic handoffs (including `docs/diagnostics/shadow_uart_candidate_20261029.md`)
and the cited primary evidence, code and tests. Start with the currently
identified engineering branch `codex/shadow-turtlesim-follow-20261111` and
check newer branches/commits or operator evidence before declaring it current.
Where accessible, compare both source documents with their existing private
Drive copies. Do not assume a historical Graphify AST snapshot reflects
latest Pi runtime. Explicitly state which source/branch/runtime could not be
checked.

Respond in Russian with: project/MVP goal, implemented and verified progress,
accepted decisions, hypotheses/unverified facts, dates/commit provenance,
conflicts and exactly one next testable step. Do not replay experiments, run
hardware, refresh Graphify or modify documents just to answer this command.
If sources cannot be reached, request the current files and report the gap
instead of claiming a complete recovery.

## Project name and technical compatibility

Use **SIE** (Spatial Intelligence Engine, pronounced **SEE**) for the project,
architecture, and future product. **SIEE** designates an earlier experimental
stage of the same project. Keep original names in evidence and reproducibility
records and preserve existing technical identifiers.
[Canonical naming decision](PROJECT_CONTEXT.md#project-name-and-compatibility)

## Normative precedence

When repository artifacts disagree, use this order:

1. approved and frozen Engineering Specifications, including Phase 1 `ES-000` through `ES-006` when applicable;
2. canonical architecture, rules, data-model, spatial-model, Evidence Graph, and Data Contract documents;
3. this `AI_CONTEXT.md` entry point;
4. version-specific handoffs;
5. implementation code, tests, examples, generated reports, and filenames.

`AGENTS.md` defines operational behavior for Codex and must apply this normative hierarchy without redefining it.

If a conflict cannot be resolved from repository evidence, stop and report the exact conflicting statements. Never guess which contract was intended.

The owner-approved [Fundamental Architecture Principles](PROJECT_CONTEXT.md#fundamental-architecture-principles) apply across SIE, including future development. Follow the distinction between Surface-Level Association and Entity-Level Association when evaluating complementary source evidence.

**DECISION — `OWNER_APPROVED`, 2026-12-01.** The mandatory
[NO RESTRICTIONS rule](PROJECT_CONTEXT.md#no-restrictions) applies to every
implementation and code review. Explicitly check for artificial operational,
architectural, functional, and experimental restrictions. Preserve essential
physical safety mechanisms and require explicit owner approval before adding
any restriction.
[ARCH-014](docs/architecture/SIE_RULES.md#arch-014)

The owner-approved [Knowledge Architecture Principles](PROJECT_CONTEXT.md#knowledge-architecture-principles) define Knowledge, distinguish its categories, and describe how SIE identifies and fills a knowledge gap within the existing evidence and authorization boundaries.

The owner-approved [Responsible Autonomy and Decision Governance Principles](PROJECT_CONTEXT.md#responsible-autonomy-and-decision-governance-principles) define how safety, binding constraints, authorization, and human oversight govern autonomous decisions. Apply them within the existing ARCH-006 responsibilities and runtime safety boundaries.

## Mission

SIE's mission is to protect humans and extend human capabilities through spatial intelligence. Assess alternative ways to achieve assigned goals against verified executor capabilities, safety, and authorization, and verify physical outcomes with evidence. [Mission and Practical Intelligence Principles](PROJECT_CONTEXT.md#mission-and-practical-intelligence-principles)

SIE is an engineering architecture for Spatial Intelligence.

SIE transforms heterogeneous observations into a continuously evolving, evidence-backed understanding of the physical world to support reliable engineering decisions and safe actions.

## Identity

SIE is:

- Spatial Intelligence Architecture;
- World Modeling System;
- Engineering Decision Platform;
- Evidence-driven System.

SIE is not:

- an LLM;
- a VLM;
- a VLA;
- a computer-vision library;
- a ROS 2 replacement;
- a workflow engine.

AI models, perception libraries, middleware, and sensor implementations are replaceable components. They are never the architecture.

## Engineering principles

1. **Think in Reality**

   Model the real world, not algorithms.

2. **Connect through Contracts**

   Modules communicate only through approved Data Contracts.

3. **Replace without Fear**

   Implementations are replaceable. Data Contracts are stable.

4. **Evidence over Opinion**

   Engineering conclusions require evidence. Never guess.

5. **Challenge Before Acceptance**

   Architectural and calibration decisions begin as hypotheses and require explicit engineering validation before acceptance.

## Canonical engineering objects

- Entity
- Observation
- Measurement
- Interpretation
- Fact
- World State
- Decision
- Action
- Task
- Role
- Capability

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

Do not collapse adjacent stages or promote data merely because it appears plausible.

## Component boundaries

- **Vision Core** acquires and processes sensor data. It may emit `Observation` and, after all applicability gates pass, `Measurement`.
- **Geometry Engine** owns transformations between explicit reference frames.
- **Knowledge Engine** owns approved engineering knowledge, constraints, and domain rules.
- **World State Manager** is the only component allowed to update entity-centric `World State` from verifiable `Fact` records.
- **Task Evaluator** evaluates task state and outcomes. It does not make decisions.
- **Decision Engine** makes decisions using `World State`, engineering knowledge, and task-evaluation outputs.
- Execution components perform an approved `Action` and preserve its link to the originating `Decision`.

Do not create shortcuts from sensor output, disparity, depth, a model prediction, or an interpretation directly to `World State`, `Decision`, or `Action`.

## Observation and Measurement

An `Observation` records what a source produced, together with its identity, timestamp, provenance, and quality state.

A `Measurement` is an independent quantitative result derived from one or more observations. Every `Measurement` must declare:

- physical value and unit;
- explicit `reference_frame`;
- timestamp;
- source observation identity;
- confidence and quality status;
- method and calibration identity;
- calibration and runtime-policy version or hash when applicable;
- sufficient provenance to reproduce or audit the result.

Unknown, invalid, expired, stale, or out-of-scope calibration must block `Measurement` emission. A diagnostic estimate may be logged for investigation but must not be presented as an approved `Measurement`.

## Spatial language

Every spatial value must declare:

- `reference_frame`;
- physical unit;
- confidence;
- provenance.

No engineering decision may use a spatial value without a valid reference frame.

Frame transformations must name their source frame, target frame, transform identity, validity, and uncertainty.

## Evidence

Every `Fact`, `World State` update, `Decision`, and `Action` must be traceable to source `Observation` records through the Evidence Graph.

Insufficient evidence, missing provenance, stale input, inadequate confidence, or an applicability failure requires additional observation or a safe refusal. Never convert uncertainty into an unmarked best guess.

## World State

`World State` is the operational source of truth about the current modeled physical world.

Only the `World State Manager` may modify it, and only from verifiable `Fact` records with source, timestamp, confidence, and evidence linkage.

`World State` is not the normative source of truth for repository architecture, Engineering Specifications, or Data Contracts. Those follow the normative precedence defined above.

## Data Contracts

Modules communicate exclusively through approved SIE Data Contracts.

Internal implementation details must never cross module boundaries as canonical contracts. This includes OpenCV objects, NumPy arrays, tensors, model-specific structures, and ROS-specific messages.

## Preferred engineering mindset

Always reason through the canonical engineering flow:

```text
Reality
  -> Raw Observation
  -> Observation
  -> Measurement
  -> Interpretation
  -> Fact
  -> World State
  -> Decision
  -> Action
```

Do not organize architecture around implementation details such as OpenCV, tensors, YOLO, ROS messages, or NumPy arrays.

## Development priorities

1. Working SIE
2. Stable architecture
3. Clear code
4. Good documentation
5. Performance optimization

Never sacrifice architecture for convenience.

Never sacrifice a usable implementation for unnecessary perfectionism.

## Current development phase

```text
Architecture Foundation: v0.1
Engineering Specifications: completed
Current implementation target: Vision Core v1.0
```

These phase statements are project status, not permanent architectural invariants. Update them when the approved project state changes.

## Current Vision Core goals

Vision Core shall:

- build stable depth maps;
- measure distances;
- estimate object dimensions;
- compute object coordinates;
- evaluate measurement quality;
- publish standardized `Observation` records;
- publish standardized `Measurement` records.

## Repository structure

```text
docs/
sie_core/
vision_core/
geometry_engine/
knowledge_engine/
decision_engine/
tests/
```

The actual repository may evolve, but architectural ownership must remain explicit and consistent with approved specifications.

## Before writing code

Always verify:

- Does this improve SIE?
- Does this comply with Engineering Specifications?
- Does this preserve Data Contracts?
- Does this preserve explicit reference-frame semantics?
- Does this increase explainability and reproducibility?
- Can this decision be traced through the Evidence Graph?

If any answer is no, stop and rethink.

## Project artifact storage

All artifacts created or updated as part of SIE work shall be uploaded to the corresponding SIE project folder in Google Drive.

For each new topic, create or use a dedicated folder inside the main SIE project folder. Save completed logical blocks as they become ready instead of waiting for the entire topic to finish.

This includes:

- Engineering Specifications and architecture documents;
- calibration protocols and parameters;
- frozen datasets, manifests, and checksums;
- experiment inputs, outputs, reports, plots, and accepted conclusions;
- source snapshots, policies, activation records, and validation evidence;
- other files required to reproduce an engineering result.

Local files are working copies and must not be treated as the only persistent project record.

Preserve existing Google Drive organization and file identity. Updated artifacts should replace or version the corresponding Drive artifact instead of creating uncontrolled duplicates.

If Drive access is unavailable, prepare the local artifact, report the pending upload explicitly, and never claim that it was saved remotely.

## Change discipline

- Preserve immutable raw observations and frozen evidence.
- Label hypotheses, proposals, pending measurements, and unverified observations explicitly.
- Record accepted decisions in canonical documents.
- Record version-specific evidence, hashes, commands, limits, and open items in the relevant handoff.
- Update the handoff in the same change that alters a validated implementation, activation state, operating envelope, hardware mapping, or safe continuation order.
- Create a new versioned artifact instead of mutating a frozen contract or concealing behavior changes behind an old name.

Changes to frozen SIE contracts follow this lifecycle:

```text
Research -> Draft -> Engineering Review -> at most 1-2 revisions -> Approved -> Freeze -> Implementation
```

Implementation convenience is not sufficient reason to bypass this lifecycle or weaken an invariant.

---

End of AI Context
