# SIE cart + Shadow: verified working baseline

## Step 87 · Multi-Sensor Active Spatial Exploration · 2026-12-06

**Current continuation:** owner-selected multi-sensor exploration direction, direct ChatGPT + operator workflow without Codex. Autonomous navigation remains an essential SIEE MVP capability. Step 86.1 executable `93d1bbc6a62d1b31c293b75dfe497fbd9015a30b` is the frozen comparison baseline. Mission 12 `sie_exploration.aJfa94` ended FAIL after repeated departure refusals and operator SIGINT; STOP and device release were reported, full evidence audit is OPEN. Mission 11 retains historical FAIL but +14.08 m² free raster gain. Candidate: existing three-sensor Vision Core, SLAM, Frontier + NBV, NavFn + DWB first / MPPI comparison, consistent obstacle representations, existing UnifiedUart. Step 87.1 is traction-disconnected inventory, not implementation or physical motion. New stage repository/workspaces are named `SIEE-Multi-Sensor-Active-Spatial-Exploration`; migration must be verified separately. Read [Step 87 handoff](SIE_STEP87_MULTI_SENSOR_ACTIVE_SPATIAL_EXPLORATION.md) for scope and recovery. No firmware, calibration, source or approved contracts changed by the transition.


## Step 86.1 frontier retry hotfix · 2026-12-06

Mission 11 `h84Ov8` remains **FAIL** after an incorrect `DepartureContext` attribute lookup. Before the exception, the robot completed two routes, reached 3.138 m from the start by odometry and added 14.08 m² of free raster area. The controller confirmed STOPPED and both device leases were released. Step 86.1 uses canonical `resolution_m` for frontier retry sampling. Both focused retry cases and the existing regression suite passed. The same NavFn + RPP profile is prepared for the next supervised mission. [Evidence, limits and operator command](SIE_STEP86_MINIMAL_EXPLORATION.md#step-861-frontier-retry-hotfix)

## Step 86 minimal exploration candidate · 2026-12-06

The default `explore-apartment` profile uses NavFn, RPP and a nonblocking frontier selector. It requests native plans before considering support for an actual departure. Coherent localization, LD19, wheel odometry, UnifiedUart and Step 78 recovery remain in use. State Lattice, Spin, speculative Spatial Experience strategy selection and mandatory route decomposition are opt-in. Verified maneuver history is retained in World State.

Mission 10 remains `PASS / OPERATOR_CANCELLED`, exploration incomplete after 83.3 mm with no map growth. The Step 86 host replay reproduced the 206 followed by a distinct planner request. Mission 7 replay classified 183 of 184 stationary refusals as repeated after the first observed failure. The original cusp FAIL and all physical records remain preserved. Native Pi verification of Step 86 and physical apartment coverage are OPEN. [Preflight, evidence and exact commands](SIE_STEP86_MINIMAL_EXPLORATION.md)

## Step 84 mission acceptance · 2026-12-06

**Accepted for one supervised Step 85 apartment exploration.** State 303, boundary UNKNOWN departure and the nonblocking runtime passed native Jazzy verification with mock UART. The original cusp in `807HXz` remains **FAIL for terminal precision**. Confirmed STOP left a 29.581 mm XY error against the unchanged 20 mm goal tolerance. The motion evidence remains valid. The mission marks the goal unsuccessful and uses fresh localization at the actual stopped pose to reconsider admissible alternatives.

Mission 10 is prepared for separate operator authorization. Use one START, autonomous goal selection and recovery, existing collision/STOP protections and the independent cutoff. The objective remains all accessible rooms and one unified occupancy grid. Physical exploration capability and precision positioning remain open. No firmware, traction, calibration or SLAM/Nav2 settings changed. [Acceptance scope, evidence and operator command](SIE_STEP84_SPATIAL_RUNTIME.md#mission-acceptance-scope)

## Step 82 consistent spatial departure · 2026-12-05

The eighth physical mission remains `PASS / OPERATOR_CANCELLED`, exploration incomplete. Its original strict departure refusal at cell `[70,74]` was reproduced for 12/12 recorded plans. Strategy and maneuver execution now use the same spatial check. It requires independently supported local clearance and confines any global UNKNOWN exception to continuous exit from the verified initial footprint. Encoder-time TF gaps remain OPEN. The ninth trial retains the State Lattice, RPP, Spin, Spatial Experience and Step 78 recovery profile. [Replay, acceptance scope and operator commands](SIE_STEP81_MANEUVER_EXECUTION.md#step-82-consistent-spatial-departure)

## Step 81.2 native acceptance · 2026-12-05

Jazzy accepted the original State 303 rotation, reverse and forward sequence using mock UART. The original cusp passed and the independent final DDS graph was empty. The eighth supervised exploration is prepared with opt-in State Lattice, RPP, Spin, maneuver execution and Spatial Experience. NavFn + RPP remains the rollback profile. Physical validation is pending separate operator authorization. [Verified evidence and operator procedure](SIE_STEP81_MANEUVER_EXECUTION.md#step-812-native-acceptance-and-eighth-mission)

## Step 81.1 explicit rotation · 2026-12-05

Native Jazzy Step 81 accepted the forward-to-reverse cusp and the State 303 translation sequence conditional on heading placement. The opt-in Step 81.1 Spin candidate keeps the original heading primitive and uses the existing UnifiedUart owner. Full State 303 with native Spin and physical acceptance remain OPEN. [Evidence and Jazzy command](SIE_STEP81_MANEUVER_EXECUTION.md#step-811-explicit-rotation)


## Step 81 maneuver execution · 2026-12-05

Step 80 comparative evidence is preserved. NavFn + RPP stays the working baseline. The opt-in State Lattice + RPP candidate uses existing execution authority at required direction transitions. The State 303 heading correction and native segmented acceptance remain open. [Evidence and Jazzy procedure](SIE_STEP81_MANEUVER_EXECUTION.md)

## Step 80.4 integrated maneuver fixture · 2026-12-05

The prior Pi comparison demonstrated reverse with State Lattice + RPP and a pure-rotation progress failure. Step 80.4 verifies the host reverse and cusp execution path with the existing supervisor and mock UART. Native integrated Jazzy profiles remain open. [Evidence, limits and Pi command](SIE_STEP80_4_INTEGRATED_MANEUVERS.md)

## Step 80 spatial experience checkpoint · 2026-12-05

Seventh mission `r4F1gY` remains `PASS / OPERATOR_CANCELLED`, `EXPLORATION_INCOMPLETE`. Step 80 adds an opt-in maneuver experience and departure strategy candidate. The existing NavFn + RPP runtime profile remains the default. State Lattice + reverse-capable RPP is an isolated verification profile. Pi Jazzy plugin results and physical acceptance remain open. ARCH-014 and all existing physical protections apply. [Evidence and Jazzy procedure](SIE_STEP80_SPATIAL_EXPERIENCE.md)

**Sixth autonomous mission.** Step 78 Phase B completed one physical recovery cycle. The mission remains FAIL due to the later RIGHT direction fault. Step 79 adds direction evidence and alternative approach selection. [Review and verification](SIE_STEP79_ADAPTIVE_NAVIGATION.md)


**CURRENT CHECKPOINT — 2026-12-04, Step 78.** FACT: Phase A physically accepted for supervised manual DIRECT PWM recovery: seven motion blocks, seven confirmed stopped states and new command epochs, no ESP32 reboot, final STOPPED and UART released. This is not collision-avoidance acceptance. Phase B executable `a7896c3e527bb2756027fc2a031bdc4d47068e12` is published and software verified (212 host tests, 3 real DDS/mock-UART tests on Lyrical); Pi Jazzy and sixth supervised autonomous exploration remain OPEN. Reuse installed Phase A image SHA-256 `e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`. Next: the Jazzy mock-UART fixture via `piecake.local`, then separately authorized `explore-apartment` with `motion_recovery_capability=true`. No new calibration, traction parameters or firmware change. [Autonomous recovery handoff](SIE_STEP78_AUTONOMOUS_MOTION_RECOVERY.md) · [Manual acceptance and evidence](SIE_STEP78_MANUAL_MOTION_RECOVERY.md).


**Historical Step 77.7.1 preparation (superseded by current checkpoint).** Autonomous exploration uses a geometry-consistent SLAM-only scan and a three-entry TF queue. The Step 77.7 A application image is built and its rollback verified. The first Pi startup failed on the driver range-limit assumption; the correction passed motor-off on Pi, and the fifth powered mission ended with LEFT BREAKAWAY_NOT_FOUND. Step 78 addresses recovery rather than repeating that trial. [Evidence, deployment and rollback](SIE_STEP77_7_STABILITY_HANDOFF.md#step-7771--slam-observation-reliability-and-firmware-preparation)


**Historical Step 77.7 integrated stability.** Separate candidates address traction after COAST, autonomous planned arrival heading and optional collision evidence. Software verification is complete and the subsequent fifth supervised exploration ended in a motion block. [Evidence, commits and rollback](SIE_STEP77_7_STABILITY_HANDOFF.md)

**Velocity Smooth load recovery.** Candidate `d13e2b4` uses current encoder speed and signed recovery progress to allocate the existing PWM ramp. BPuxDN fixed-input replay and native protections passed. Physical validation remains part of autonomous apartment exploration. [Evidence, tests and rollback](../diagnostics/esp32_traction_trace_deployment_step77_6.md#velocity-smooth-load-recovery-candidate)

**Second autonomous trial, 2026-12-04.** Observed free map area grew by 6.24 m². An ESP32 fault latch ended the mission. The host now invalidates old STOP evidence and captures the latched controller state during emergency cleanup. Physical completion remains open. [Trial analysis and replay](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#second-physical-trial-and-fault-shutdown)

**Autonomous mission trial, 2026-12-04.** The first physical run generated goals without operator coordinates and ended safely on CANCEL with no map growth. The viewpoint and UNKNOWN-start recovery correction is software-verified. Physical mission completion remains open. [Trial analysis and replay](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#first-physical-trial-and-viewpoint-correction)

**DECISION — OWNER_APPROVED, 2026-12-04.** Autonomous Mission Runtime is the primary mobile MVP. The operator submits apartment exploration and authorizes one powered session. SIE selects goals autonomously and saves a unified map. Manual navigation and diagnostics remain engineering tools. Precision Approach continues independently of autonomous MVP development. [Runtime and verification handoff](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md)

**ARCH-014 Jazzy verification, 2026-12-04.** Executable `234a5f0` passed 29/29 motor-off fixture and regression tests on Pi 5, including both real DDS fixtures. Physical Precision Approach and residual TF observability remain open. Remediation remains PARTIAL and compliance OPEN. [Evidence and next experiment](SIEE_ARCH014_HANDOFF_20261203.md#integrated-jazzy-verification-and-precision-approach-readiness)

**ARCH-014 goal recovery.** Candidate `a142c57` passed 147 local software tests. Recoverable Nav2 failures can return to goal selection after verified action termination and, where execution was acquired, verified STOP and settle. Live Jazzy and physical validation remain open. [Handoff](SIEE_ARCH014_HANDOFF_20261203.md#goal-recovery-and-completion)

**Current continuation — 2026-12-03.** ARCH-014 audit completed, remediation partial, compliance open. Executable revision `9df383751ea2cc8e06eee274b28ba8a2239b09bc` passed 130/130 software tests, including the m2Z9MY mock regression. This revision has no Pi deployment or physical validation. Firmware and Precision Approach are unchanged. [Current handoff](SIEE_ARCH014_HANDOFF_20261203.md)

**ARCH-014 R28/R29 follow-up.** Pi Jazzy synthetic DDS verification at `7a176de4` passed with a known one-shot discovery gap. STOP used mock UART. Candidate `515e11d` handles retained one-shot receipts after discovery and passed local verification. Full coverage and live verification of that correction remain open. [Evidence, measured latency and open boundaries](../handoffs/SIEE_ARCH014_HANDOFF_20261203.md#pi-jazzy-runtime-verification-and-delayed-attribution)

**Step 77.6.5 — traction hysteresis candidate.** Step 77.6.4 is the working traction baseline for a supervised straight goal, with no recorded loss of rotation or emergency stop in sBSzs1. Its binary, source and evidence are retained. The next candidate requires a new encoder estimate and separates cutoff from re-entry by one count per window. The software replay showed fewer total transitions. Physical smoothness and mean-speed tracking are open. [Evidence, thresholds and upload](../diagnostics/esp32_traction_trace_deployment_step77_6.md#step-7765--traction-speed-hysteresis)

**Step 77.6.4 — hardware-aware traction candidate.** The 9epocH trial of Step 77.6.3 failed on right-wheel no-progress during low-speed recovery. The new trace-enabled candidate uses the operator-reported loaded PWM floor of 170 for both wheels and restores breakaway effort for stationary recovery. Targeted software checks and the ESP32 build passed. Physical performance is open. [Evidence, upload and recovery](../diagnostics/esp32_traction_trace_deployment_step77_6.md#step-7764--hardware-aware-traction-candidate)

**Step 77.6.3 — low-speed traction candidate.** Source `78035f4d9e0f72f97b51938e5b2621fdc6675bae` passed targeted software checks and an ESP32 trace-enabled build. The correction retains 115/95 rolling PWM minima and ramps recovery from rolling effort. The accepted Velocity Smooth image remains the rollback baseline. Physical smoothness is open. [Evidence, upload and recovery](../diagnostics/esp32_traction_trace_deployment_step77_6.md#step-7763--low-speed-traction-correction)

**Step 77.5 — functional navigation session.** The operator authorizes the session once. Nav2 plans and follows successive goals on the existing UnifiedUart loop. A Nav2 goal failure returns to goal selection after verified STOP if a FollowPath action was sent. The supervisor performs no occupancy-grid footprint admission or parallel swept-route check. The Pi run `xIofBj` reached the forward goal and aborted the return during rotation under `SimpleProgressChecker`. The supervised configuration now selects native `PoseProgressChecker` with an offline-checked angular criterion. The updated configuration awaits live verification. [Session handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-775--session-authorized-navigation)

**Historical Step 77.3 checkpoint.** The owner accepted Step 77.3 as `LIVE_INTEGRATION_PASS` on Pi Jazzy at `f8edc3931b0bad2da7901b7d7d2b6c80a0bfa742`. One UART owner produced 92 valid odometry estimates from 93 encoder reads. Scan-time input TF was available for 95/95 scans and the map chain for 85/85 after initialization. The run stayed disarmed with zero submitted goals. The next step is supervised live Nav2 motion. `navigation_admitted=false`, `powered_motion_authorized=false`. [Step 77.3 evidence and limits](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-773--pi-jazzy-motor-off-integration)

**FACT — Step 77.2 checkpoint.** Step 77.2 is software-verified at host commit `95a5ce14d39cb785b8a69930bdb75031e90d456a`. Nav2 stamped velocity uses the existing UnifiedUart command and encoder loop. All 14 adapter cases and 65 execution regressions passed. The four broader failures reproduced on the starting commit. At that checkpoint, Pi Jazzy graph verification and independent physical stopping were open. `navigation_admitted=false`, `powered_motion_authorized=false`. [Step 77.2 results](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md#step-772--nav2--unifieduart-software-integration)

**FACT — Velocity Smooth baseline.** The owner accepted `VELOCITY_SMOOTH_WORKING_BASELINE` at source `445c994854cc44f06ec1ca7056e12a3408d489d5`. The supervised session recorded 3976 odometry publications, no refusals and final STOPPED. The operator reported that pronounced jerks disappeared and in-place turns were confident. The 21 native and 65 host test results and earlier FAIL evidence remain part of that baseline. [Velocity Smooth evidence](SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md)

**DECISION — OWNER_APPROVED, 2026-12-02.** First achieve confident autonomous movement, LiDAR/SLAM mapping, localization, route planning/replanning and exploration of all accessible rooms in the apartment. Save a unified map when reachable unexplored goals are exhausted; report inaccessible/unknown areas. Then return AR0234 and OV9281 for object detection and distance measurement, reusing validated calibration and association knowledge. Cameras are deferred from object perception, not removed from the architecture or waived as a possible safety input. LD19 below-plane obstacles and independent physical stopping remain open. No artificial mission-length or room limits. Nav2 is a replaceable capability, not the Decision Engine or World State authority. Codex is permitted for this transition/documentation and commits; hardware authorization remains separate.

This is a short navigation map for the next engineering session. It records
demonstrated results and their limits, with links to the detailed evidence.
Read it before proposing another latency optimization, straight-line motion
probe, steering-from-scratch task, or calibration change. The detailed reports
and raw journals remain the evidence; this page does not promote diagnostics
into an approved Measurement.

Earlier linked reports use SIEE for the experimental stage of the same project.
[Canonical naming decision](../../PROJECT_CONTEXT.md#project-name-and-compatibility)

The [Fundamental Architecture Principles](../../PROJECT_CONTEXT.md#fundamental-architecture-principles) distinguish local surface correspondence from common entity identity. Use the checkpoints below as diagnostic evidence with their recorded limits.

The [Knowledge Architecture Principles](../../PROJECT_CONTEXT.md#knowledge-architecture-principles) describe knowledge sufficiency and information acquisition.

The [Responsible Autonomy and Decision Governance Principles](../../PROJECT_CONTEXT.md#responsible-autonomy-and-decision-governance-principles) govern future decision and execution designs. Any supervised trial remains subject to its recorded authorization and safety boundaries.

Use the [Mission and Practical Intelligence Principles](../../PROJECT_CONTEXT.md#mission-and-practical-intelligence-principles) when evaluating a proposed next step against demonstrated executor capabilities and the available evidence of physical outcomes.

## 2026-11-27: MVP continuation checkpoint

**DECISION — 2026-11-27.** Close Step 74 as
`LIVE_ENTITY_CENTRIC_DIAGNOSTIC_INTEGRATION_COMPLETE` and start Step 75,
ROS 2 Spatial Navigation Integration. The operator reported 61 static and
68 moving provisional camera entity updates, with 302 and 315 independent
LD19 obstacle updates. These are diagnostic results under the 500 ms camera
trial policy. Admission and execution boundaries remain in force.
[Step 74.5 results, checksums, and limits](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md#step-745--live-entity-centric-diagnostic-integration-complete)

**DECISION — OWNER_APPROVED, 2026-11-27.** Step 75.2 is complete as `NAVIGATION_PREFLIGHT_COMPLETE_ODOMETRY_IMPLEMENTATION_REQUIRED`. Start Step 75.3a, software-only independent cumulative signed wheel encoder telemetry, preserving v13 command-local counters, braking and safety. Pi preflight found the sole LD19 publisher, no visible odom/TF/map, and no visible Nav2 or SLAM Toolbox. Saved v13 evidence confirms signed command-local pairs, not continuous timestamped odometry. No flash, reset, motion or admission changes are authorized by that decision. [Step 75.2 closure and original Step 75.3 decision](SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#step-752-closure-and-step-753-owner-decision-2026-11-27)

**DECISION — OWNER_CONFIRMED.** Step 75.3b is closed as
`WHEEL_ENCODER_TELEMETRY_QUALIFIED_MOTOR_OFF`. v15 is the deployed diagnostic
build. The operator reported stationary, four-direction manual rotation,
and boot-boundary passes with traction power disconnected. The two failed
manual trials remain part of the evidence. The v13 braking defect remains
open. Loaded wheel scale and odometry accuracy remain unverified.
[Step 75.3b results and limits](../diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure)

**DECISION — OWNER_APPROVED INTEGRATION.** Step 75.3c is closed as
`ROS_WHEEL_ODOMETRY_MOTOR_OFF_QUALIFIED`. The operator reported a stationary
Pi 5/Jazzy retry pass with 290 matching steady-state odometry/TF pairs and
zero pose and twist extrema. The first attempt remains `BLOCKED` in the
evidence record. Physical odometry accuracy and powered-motion telemetry
remain unqualified. Wheel scale and track width remain provisional, and
navigation admission remains false.
[Step 75.3c results and limits](../diagnostics/wheel_odometry_v1.md#step-753c-motor-off-integration-closure) ·
[Step 75.3d practical protocol and original pilot](../diagnostics/wheel_odometry_v1.md#step-753d-practical-odometry-validation)

**DECISION / FACT — Step 75.3d.** The owner closed practical motor-off
validation as `PRACTICAL_ODOMETRY_VALIDATION_COMPLETE_WITH_LIMITATIONS`.
The strict pilot retains `INCONCLUSIVE`. The completed twelve-trial run
retains `FAIL`, and offline reconciliation is recorded separately as
`RECONCILED`. The operator confirmed backward physical deviation.
The probable rear swivel caster contribution remains a hypothesis.
[Step 75.3d closure and limits](../diagnostics/wheel_odometry_v1.md#step-753d-practical-odometry-closure)

**DECISION / FACT — Step 75.4.** Close as
`ROBOT_GEOMETRY_AND_FOOTPRINT_MOTOR_OFF_QUALIFIED` for the surveyed cart.
The 0.2985 m by 0.320 m wheel-inclusive footprint has visual support
for caster coverage. Both Pi runs passed isolated static TF and retain
their `BLOCKED` verdicts. The operator-reported launch arguments and scan
metadata support reuse of the qualitative LD19 orientation evidence.
Runtime parameter-service readback remains unverified.
[Pi qualification evidence](../diagnostics/robot_geometry_footprint_v1.md#pi-qualification-evidence)

**DECISION / FACT — Step 75.5a.** Close as
`SLAM_TOOLBOX_SYNTHETIC_INTEGRATION_QUALIFIED`. The operator-reported
Jazzy retry passed mapping, message-level TF attribution and the
missing-TF negative case with synthetic inputs. Original trial verdicts
are preserved.
[Step 75.5a evidence and limits](../diagnostics/slam_toolbox_step75_5a_jazzy_attribution.md#pi-synthetic-qualification-closure)

**DECISION / FACT — Step 75.5b.** Close stationary live integration as
`SLAM_TOOLBOX_LIVE_STATIONARY_MOTOR_OFF_QUALIFIED`. The operator reported
297/297 input TF checks, 287/297 full map chains with ten startup misses,
map and pose output, clean shutdown and UART release. Dynamic
localization and physical mapping accuracy remain unverified.
[Step 75.5b evidence](../diagnostics/slam_toolbox_step75_5a.md#step-755b-stationary-motor-off-qualification)

**DECISION / FACT — Step 75.5c.** Close as
`SLAM_TOOLBOX_LIVE_MANUAL_MAPPING_QUALIFIED` for one manually moved
motor-off indoor route. The Pi trial reported complete scan-time input
TF, full map-chain connectivity throughout movement, increased mapped
coverage and clean shutdown. The operator's checksum output verified
all 30 manifest entries. Absolute physical accuracy remains unverified.
[Step 75.5c evidence](../diagnostics/slam_toolbox_step75_5c_manual.md#step-755c-manual-mapping-qualification)

**DECISION — Step 75.6a, 2026-11-28.** Close as
`NAV2_PLANNER_DEPENDENCIES_QUALIFIED` from the operator's Jazzy arm64
package readback.

**DECISION — Step 75.6b, 2026-11-28.** Close as
`NAV2_RECORDED_MAP_GLOBAL_PLANNING_QUALIFIED` on Pi Jazzy/Nav2 1.3.14.
The operator's verification covered the manifest and all 15 listed files.

**FACT / NEXT — Step 75.6c.** The first Pi trial stopped at LD19
discovery and is retained. The subsequent live map trial refused an
occupied footprint and incomplete native TF coverage. Verified raw
captures support a provisional stationary filter. Local raster replay
retained one occupied footprint cell. The stationary filtered v1 Pi
trial failed its footprint check. Offline v2 preserves ambiguous
returns. The 2026-11-30 LD19 mount revision suspends Step 75.6c.3 on
the previous hardware. Qualify the candidate static transform and
raw coverage at the higher scan plane before reviewing mapper intake.
The earlier Camera–LiDAR extrinsics are hardware-specific. Powered
motion and navigation admission remain disabled.
The v13 braking defect remains open.
[Step 75.6 architecture and dependencies](../diagnostics/nav2_motor_off_preparation_20261128.md) ·
[Recorded-map qualification](../diagnostics/nav2_recorded_map_step75_6b.md#raspberry-pi-qualification) ·
[Historical live planning](../diagnostics/nav2_live_global_planning_step75_6c.md) ·
[LD19 mount v2 qualification](../diagnostics/robot_geometry_footprint_v2.md)

**DECISION — 2026-11-27.** Close the offline entity integration stage as
`ENTITY_CENTRIC_OFFLINE_INTEGRATION_COMPLETE`. Proceed to the separately
opt-in Step 74 live diagnostic with existing admission and safety boundaries.
[Step 73.4 Pi results and evidence limits](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md#step-734--offline-entity-integration-complete)

**DECISION.** The owner closed the fundamental architecture discussion phase
for the current MVP and approved returning to practical MVP development.
[Fundamental Architecture Baseline](../../PROJECT_CONTEXT.md#fundamental-architecture-baseline)

**FACT / operator report.** Step 72 reported 53/53 coherent RGB–Stereo
masked-depth cycles and zero coherent three-sensor Surface-Level candidates.
The primary artifacts were unavailable locally. Physical LD19 target
membership remains unverified.
[Step 72 counts, hashes, and limitations](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md#step-72--operator-reported-three-sensor-replay)

**PROPOSAL.** Review Step 72 and independent sensor observations to define
the minimum integration for complementary entity evidence.
[Step 73 — Entity-Centric Knowledge Integration for MVP](../../PROJECT_CONTEXT.md#step-73--entity-centric-knowledge-integration-for-mvp)

**OPEN.** The ESP32 v13 brake fault remains a separate actuator blocker.

## 2026-11-26: Step 70 local correspondence freeze

**FACT / operator report** Step 67 and Step 68 yielded 377 coherent local
candidates across all 42 matched frames, with 39 ambiguous beams and zero
global disposition mismatches. The private artifacts remain
`PRIMARY_EVIDENCE_NOT_LOCALLY_AVAILABLE`.

**DECISION** Freeze the diagnostic and continue to Step 71 source-bound
semantic association. [Metrics and hashes](../diagnostics/stereo_lidar_local_correspondence_v1.md#step-70-freeze-2026-11-26).

## 2026-11-26: Live Three-Sensor Temporal Association (FACT / DECISION / OPEN)

**FACT** The final journal was SHA-matched and independently recalculated.
It contains 82/83 RGB–Stereo matches, all using the actual Vision Core
stereo selection, and 80/83 RGB–LD19 header matches. Forty of 82
publications met the experimental three-source 250 ms freshness limit.

**DECISION** Freeze `TEMPORAL_ASSOCIATION_DIAGNOSTIC_COMPLETE`. Preserve the
zero-added-wait camera selector and disabled admission flags. **OPEN**
Common-frame geometry and spatial association remain to be validated.
[Step 57 evidence](SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md#step-57-diagnostic-baseline-freeze-2026-11-26) · [Spatial Association v1](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md).

## 2026-11-23: v13 brake diagnostic checkpoint (FACT / OPEN)

v13 `v4_2_uart_shadow_v13_brake_continuity` was flashed and Pi-UART verified. One raised-wheel RIGHT 8° trial still ended `ENCODER_LIMIT_REACHED` / FAULT, final PWM 0/0 and STOP confirmed. Trigger R/L 15/13, final 27/25 (+12/+12), software request-to-write 38 µs, goal 21/21 and hard limit 22/22. v11 and v12 also FAULT (+13/+13). `stopMotors()` before `brakeMotors()` was removed in v13 but it did NOT demonstrate sufficient braking. [Current handoff](SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md) / [comparison](../diagnostics/siee_esp32_brake_v11_v13_20261123.md). At this historical checkpoint, motor power OFF and the off-Pi archive had not yet been confirmed. Both were confirmed for Step 75.3b. No oscilloscope was available. v14 only a diagnostic proposal; no new motor operations authorized.

## 2026-11-16: ESP32 UART v2 initial-bias and physical bilateral steering (FACT / OPEN)

**FACT — firmware and transport:** On Raspberry Pi 5 `piecake`, the operator copied `traction_control_v4_2_uart_shadow_v1` to `firmware/esp32/traction_control_v4_2_uart_shadow_v2_initial_bias/`, set `FIRMWARE_BUILD_ID=v4_2_uart_shadow_v2_initial_bias`, expanded UART SHADOW_START/SHADOW_RESUME to accept `bias_pwm` as the eighth core field, and extended `CommandRecord` with `shadowLastBiasPwm`. Initial bias is integer-validated within ±20 and saved for START/RESUME and duplicate detection. START records bias after queue setup and before the loop invokes `startMotion()`; RESUME records it after `configureBoundedCommand()`. `updateDriving()` applies the bias only in DRIVING, not STARTING. The operator compiled this ESP32 sketch in Arduino IDE 2.3.10 (504463 bytes program; 71880 bytes globals), flashed it (verified hash), and obtained HTTP 200 /status with matching build ID, `READY`, PWM 0/0 and no latched faults. The operator's changed Pi Python `uart_http_transport.py` and `run_shadow_uart.py` include initial bias in START/RESUME, gate on firmware BUILD v2, and remove an unnecessary immediate post-DRIVING STEER; a five-operation UART field test and static checks passed. **These Pi runtime/source modifications are operator-confirmed local changes; this documentation update does not claim they were committed to GitHub.**

**FACT — raised-wheel trial:** `shadow_fast_20261116_194409`: 9 × requested 0.100 m segments, START + 8 RESUME, all HTTP 202 with `bias_pwm=-20`; terminal `SESSION_ENDED`, READY, PWM 0/0, no faults. Last command reported 9 nonzero-biased drive cycles, first/last applied bias -20, right/left PWM sums 2016/1215. Distances and heading in final status describe **the last segment**, not cumulative travel.

**FACT — floor left trial:** `shadow_fast_20261116_195100`: one 0.100 m requested segment, operator saw a slight leftward chassis turn; final right/left wheel distances 0.1198/0.1094 m; encoder heading +0.0359 rad (~+2.06°), one biased drive cycle, applied bias -20, READY/PWM 0/0/no faults. Heading is encoder-derived, not independently measured chassis yaw.

**FACT — floor right trials:** `shadow_fast_20261116_195358`: one segment, applied bias +20, one biased cycle, wheel distances 0.1000/0.0994 m, heading +0.0019 rad (near zero); this run alone does **not** demonstrate a rightward chassis turn. `shadow_fast_20261116_195714`: operator visibly observed rightward steering across three START/RESUME segments, all accepted with bias +20. Last-segment distances 0.0950/0.0964 m, heading -0.0049 rad (~-0.28°), 3 biased cycles, READY/PWM 0/0/no faults. No independently measured cumulative yaw.

**FACT — moving-person raised-wheel sign reversals:** In `shadow_fast_20261116_200624` the first Shadow session completed 14 accepted START/RESUME segments then STOPped on `NEW_TRACK_REQUIRES_NEW_SESSION`. Initial bias sequence (HTTP 202 each): `+20,+20,+20,+20,+20,+11,-15,-18,-20,-20,-20,-20,-13,+2`; two sign changes within the same session (segments 7 and 14). Launcher created a **new** Shadow session. Second session reported 19 segments, `SESSION_ENDED`, final READY/PWM 0/0, 17 biased cycles **in the last command record**, first applied +20 and last -20; its individual per-segment bias sequence has not been independently enumerated here. `last_steer_update_seq=0` at final status; sign changes are consistent with the initial START/RESUME-bias path, not proof of accepted separate mid-segment STEER.

**BOUNDARY / OPEN:** These are supervised experiments, not autonomous collision-safe person following. The primary camera preview still shows frequent `DEPTH_MAD_EXCEEDED` and diagnostic-only range; its `motors=DISABLED` refers to the camera diagnostic node while the separate authorized experimental Shadow runner executes motors. Do not promote torso-front diagnostics to canonical admitted SIE Measurement or claim a physically validated moving-person distance error. Track ID changed after 14 segments; robust target continuity/loss/re-entry, STOP on loss under loaded dynamic conditions, independent total cart yaw/trajectory, obstacle clearance, and continuous following at controlled target distance remain open. Preserve original calibrations and safety boundaries.

**Evidence (operator Pi; paths are not GitHub artifacts):**
- `/home/elwis/.local/state/sie/evidence/shadow_fast_20261116_194409/bridge.jsonl`
- `.../shadow_fast_20261116_195100/bridge.jsonl`
- `.../shadow_fast_20261116_195358/bridge.jsonl`
- `.../shadow_fast_20261116_195714/bridge.jsonl`
- `.../shadow_fast_20261116_200624/{bridge.jsonl,bridge.session-002.jsonl}` (second session file naming to verify on Pi).

**NEXT:** supervised, bounded floor trial with a moving person and explicit logged `track_id`, `bearing`, per-segment bias, accepted range provenance, per-segment odometry, independent body heading/trajectory, and terminal motor-off; verify target loss and clearance before claiming end-to-end autonomous follow. See `docs/diagnostics/siee_uart_v2_initial_bias_steering_20261116.md`.

## Already demonstrated on the Raspberry Pi 5

| Result | Actual evidence | Boundary |
| --- | --- | --- |
| Fast, same-cycle AR0234 + OV9281 mask-depth processing | The new-RGB preview `20261015_190656` produced 75 coherent masked-depth outputs. AR driver-declared SOE to result median/max was 266.59/275.70 ms, OV 266.79/287.59 ms; host cycle including new-frame wait was 263.54/299.43 ms. [Control-input preview](../diagnostics/control_input_preview.md) | The driver timestamp was not independently checked against actual exposure. Result time is before ROS publication and a motor command. This is **already below 0.5 s to the result**, not a certified exposure-to-command age. |
| Another fast live preview | The 99-cycle v1 preview had 98/98 steady coherent driver ages within 250 ms and host median/max 195.3/242.2 ms. The static-v2 run had host median/max 195.9/242.2 ms, with 97/98 coherent driver ages within 250 ms (max 255.4 ms). [Current work](CURRENT_WORK.md) | All control previews emitted STOP; no motor decision or admitted Measurement follows from these timing numbers. |
| Experimental freshness budget | The operator selected a **500 ms experimental limit**; the preview labels it `experimental_freshness_500ms_v1`. [Current work](CURRENT_WORK.md) | Do not replace that with the older 250 ms target or infer command age from host duration. |
| Live steering on the floor toward a camera target | In the v2 run, a 0.20 m live-steered command accepted two steering updates at −7 and −4 PWM, and the operator saw a left turn toward the target. Encoder center travel was 0.1910 m, heading about 5.5°. [V2 floor report](../diagnostics/live_steering_envelope_v3_20261028.md) | This **did** demonstrate steering during one active forward command. It ended in `BOUNDED_DISTANCE_LIMIT` fault; v3 then completed 0.20 m with READY/SUCCESS but turned left while the target was right. The v4 steering correction was compiled, without a recorded v4 motor trial. [V3/v4 review](../diagnostics/live_steering_direction_v4_20261028.md) |
| Shadow UART drivetrain on the floor | The earlier bounded-forward trial reached roughly 0.10 m. On 2026-11-11 the separate Shadow UART candidate made one approximately 2 cm supervised floor step and terminal STOP. [Shadow UART handoff](../diagnostics/shadow_uart_candidate_20261029.md) | This validates the separate UART Shadow transport's short floor step, not the camera-driven live-steering result above. Do not repeat a straight segment solely to prove that wheels move. |

## Current Shadow integration, not a fresh latency benchmark

`vision_core/tools/run_shadow_live_follow.sh` currently starts the *full
resolution dynamic association audit*, not the optimized control preview.
On 2026-11-11 its four-cycle diagnostic-range run found four current RGB
targets and one `ASSOCIATED_DIAGNOSTIC_ONLY` depth; three were refused at the
existing 0.05 m MAD threshold. This path took **1.29–1.37 s** from capture
start to bridge receive. [Four-cycle report](../diagnostics/shadow_uart_candidate_20261029.md#first-05-45-m-pi-preview-2026-11-11)

That slow audit run does **not** overturn the sub-0.5 s fast-path results. Its
single association also does not establish continuous person-owned depth.
The optimized half-resolution preview uses current-frame instance-mask depth
and intentionally skips the full-resolution frustum association. Its output
cannot be passed unchanged to the current Shadow bridge, which expects
current target confirmation and 3D association. The COCO segmentation model
and the Shadow RGB v3 detector also have different provenance.

## Next implementation boundary

This section records the November 2026 Fast Shadow checkpoint. The current
engineering proposal is indexed in the [MVP continuation checkpoint](#2026-11-27-mvp-continuation-checkpoint).

The local candidate now uses the optimized capture, matching and mask-depth
path for the Shadow stream. It binds a same-pixel v3 detection to one COCO
instance without treating a box as a mask; the mask, stereo, track, front
profile and both driver stamps must match the same cycle. The bridge checks
age at its decision and journals the original driver stamps. The separate
`run_shadow_fast_preview.sh` launcher cannot execute motors. See the
[candidate detail](../diagnostics/shadow_uart_candidate_20261029.md#fast-shadow-input-local-candidate-2026-11-11).

Local contract tests passed before the first Pi run. The combined v3 + mask
age, reacquisition and two-person cases still require live evidence before
changing the motor boundary. An old full-resolution audit speed benchmark
and another straight-wheel proof are unnecessary.

**First combined Pi run, 2026-11-12:** 117 camera cycles, all PAUSE. The
selected one-person COCO target appeared in three intervals separated by
two 15-cycle losses. In all 87 selected cycles v3 reported two boxes, so
there was no accepted v3-to-mask match or Shadow track. Both driver-to-decision
ages had about 668 ms median and exceeded 500 ms on every cycle. This is a
new combined-path blocker, not a contradiction of the older mask-only
sub-500 ms results. [Per-cycle findings](../diagnostics/shadow_uart_candidate_20261029.md#first-fast-shadow-pi-camera-only-journal-2026-11-12)

**Second combined Pi run, 2026-11-12:** The 43 camera cycles from
`shadow_fast_20261112_124510/bridge.jsonl` were all PAUSE. In 26 cycles the
segmentation model found no person; in 17 it found one. The v3 detector
reported a left-edge box in all 43 cycles, including all 26 no-person cycles,
and an additional box over the segmented person in 15 cycles. The left-edge
box cannot be declared a false positive without inspecting the RGB image.
Its presence makes the strict v3-to-mask binding unavailable. v3 inference
alone had a 490.44 ms median; driver-to-bridge-decision median was 551.13 ms
for AR and 566.01 ms for OV. Every cycle exceeded 500 ms for at least one
camera. No two-person scene was tested.

**Next isolated test:** `vision_core/tools/run_shadow_fast_mask_preview.sh`
uses the already reviewed COCO instance mask as the sole semantic source,
with its own explicit source marker. It retains exact RGB/mask/stereo hashes,
one-instance and confirmed-track requirements, front geometry, driver stamps
and the 500 ms decision-age gate. It cannot execute motors. The v3-plus-mask
launcher stays strict and separate. The operator currently has one person
available. The next live scene can check loss and reacquisition with that
person; a two-person live scene remains pending until it can be staged.
Existing reviewed offline two-person evidence is recorded in
`PROJECT_CONTEXT.md` and does not substitute for this live test. Record one
RGB still of the left camera edge to explain the persistent v3 box. A fast
mask-only age remains a diagnostic
result, not a certified exposure-to-command age.

**First isolated mask-only Pi run, 2026-11-12:** The bridge journal
`shadow_fast_20261112_130853/bridge.jsonl` has 115 camera cycles. Both
driver-declared ages to the bridge decision stayed below 500 ms in every
cycle: medians 257.80 ms (AR) and 262.27 ms (OV), maxima 289.03/284.86 ms.
The host processing median/max was 261.77/309.38 ms. The segmentation model
found exactly one eligible instance throughout, so this run did not test loss,
reacquisition or two people. Mask depth was coherent in 26 cycles, exceeded
the unchanged MAD gate in 88 and had multiple/no plausible layers in one.
Every decision remained PAUSE because the new mode failed to request RGB
payload and individual mask hashes from the worker; this is an integration
error, not a failed latency measurement. The next commit enables those hashes
for both Shadow semantic modes. Recheck the complete binding on Pi before
drawing any conclusion about FOLLOW_ELIGIBLE or motion.

**Second isolated mask-only Pi run, 2026-11-12:** The bridge journal
`shadow_fast_20261112_133000/bridge.jsonl` has 122 camera cycles. All 122
driver-declared ages to the bridge decision were within 500 ms (AR median/max
252.20/287.93 ms; OV 249.84/282.68 ms). The first 19 cycles had one eligible
person, cycles 20–71 had no eligible non-edge target, and cycles 72–122 again
had one. This supports an observed disappearance and return, without asserting
the operator's exact movements from the journal alone. The bridge emitted 21
`FOLLOW_ELIGIBLE` *diagnostic decisions* and 101 PAUSE. Of 64 cycles with a
current eligible target and masked-depth audit, 21 passed the unchanged MAD
gate and 43 did not. The 21 eligible decisions were split across 13 track IDs;
the longest uninterrupted eligible run was five cycles. Nine diagnostic ranges
were over the separate 2.0 m activated Measurement limit. Two same-track
range jumps were 2.041→1.032 m in 0.272 s and 1.571→2.289 m in 0.267 s.
The journal does not explain their physical cause. No motion was executed,
and these results do not establish stable target-owned range or safe floor
following. Inspect source frames and full per-cycle diagnostics before
considering a continuity policy; do not adjust MAD or activate motors from
these results.
In this saved bridge journal, the no-target rows were incorrectly labeled
`V3_MASK_BINDING` by a preview fallback even though v3 inference was absent.
The old summary also counted missing v3 data as zero boxes. These bookkeeping
fields have been corrected for future journals; the decisions and driver
timestamps above are unaffected.

**Full-audit follow-up:** The 124 saved upstream JSON records show that the
fast front `p05` is computed over every mask-owned depth point, whereas the
MAD gate checks only the one selected plausible depth layer. Ten of the 21
bridge-eligible cycles contain another supported layer, and 14 use more front
points than candidate-layer points. Cycle 19 has 321 near-layer samples at
1.282 m and 2529 far-layer samples at 2.383 m; the all-point front p05 is
1.045 m. Cycle 96 shows a large p05-versus-median gap even with one reported
layer. All 124 upstream previews remained STOP. The full evidence, source
hashes, examples and limits are in the [front-layer audit](../diagnostics/shadow_fast_front_layer_audit_20261112.md).
The front range does not yet satisfy selected-layer ownership, so fast-mask
motor execution remains disabled. No fresh Pi run is needed to establish this
particular mismatch.
The adapter now refuses the current all-mask front point set with
`FRONT_LAYER_BINDING_UNVERIFIED`; replaying the 122 archived bridge cycles
produced 122 PAUSE. This is an offline fail-closed check, not a new Pi run.

**Next camera-only evidence run:** Enable `SHADOW_CAPTURE_SNAPSHOTS=1` on the
mask-only launcher for one one-person enter/leave/reappear scene. Selected
cycles with a front-point-set disagreement, first coherent reacquisition, or
periodic sample retain the original RGB and stereo JPEG packets, exact
instance mask, disparity/LR arrays, calibration arrays and driver timestamps.
The launcher stops the camera process and drains the background writer before
verifying those bundles against the Bridge journal. This is new opt-in
instrumentation, not a repeat of the earlier speed proof. Compare its age at
decision separately, review the saved frames to explain the front layer and
range jumps, and keep all motor actions disabled. Two-person live evidence
remains pending because the operator currently has one person available.
See [source snapshot design](../diagnostics/shadow_fast_front_layer_audit_20261112.md#opt-in-source-snapshots-for-the-next-camera-only-run).

**Source snapshot Pi result, 2026-11-12:** The 75-second motor-off run saved
9/9 exact source bundles. All 296 camera cycles had driver-declared age to
Bridge decision below 500 ms; the AR0234/OV9281 medians were 176.76/175.51
ms and maxima 359.34/355.10 ms. One segmented person was present on cycles
1–48 and absent on 49–296; there was no post-exit reappearance. Thirteen
coherent mask-depth cycles formed five intervals with new track IDs after
MAD refusals; the same person did not become one uninterrupted track. All
decisions remained PAUSE. The all-point and numerical candidate front p05
differed by at most 29.2 mm in this scene, so the older two-layer mismatch
was not reproduced here. The archived source arrays exactly replay the Pi
depth/front calculations, but physical person ownership and optical datum
remain unverified. [Full run report](../diagnostics/shadow_fast_source_snapshot_run_20261112.md).

**Candidate-front adapter, 2026-11-13 (local candidate):** The Fast Shadow
adapter now reads `candidate_layer_front_geometry` instead of the all-mask
front p05. It requires matching current-cycle provenance, profile, selected
sample count, mask/track confirmation, unchanged MAD and driver-age checks.
The all-mask geometry remains in the audit and bridge journal for comparison.
This restores a *diagnostic* range path; numerical layer membership does not
establish physical person ownership or distance accuracy. Motor execution,
calibration and Measurement policy are unchanged. Eight focused adapter and
bridge tests passed. A contract smoke assembled from the saved cycle 44
candidate-front manifest and the adapter fixture produced 1.454037 m from
the candidate p05 of 1.466537 m and the existing 0.0125 m operator offset.
This is not a full replay of the original Pi audit or a physical ground truth
check. The producer code is unchanged; its focused test could not run here
because SciPy is missing from the local test environment. Next: one motor-off
Pi preview with one person, checking eligible/PAUSE decisions, layer range,
track continuity and driver age. Eligible rows do not admit motor motion.

**Fast Shadow Pi run, 2026-11-13 10:46:34:** The motor-off Bridge journal
`shadow_fast_20261113_104634/bridge.jsonl` (uploaded SHA-256
`76c19f3abdbd7bdbc677adbcdbd502a2c4689523142c175d8d4782ba314d702e`)
has 120 camera cycles in 31.83 s. One RGB instance was eligible in every
cycle. Thirty-five cycles produced diagnostic `FOLLOW_ELIGIBLE`; 85 stayed
PAUSE because mask depth exceeded the unchanged 0.05 m MAD gate. The 35
eligible cycles were split over 14 track IDs, longest consecutive run nine.
Adjacent RGB boxes had IoU at least 0.677, while the code discarded its
confirmed track after each MAD refusal. Candidate-layer and all-mask front
p05 differed by at most 0.000088 m; both camera driver-declared ages to
decision stayed below 0.5 s. Selected front ranges were 2.605–3.420 m,
within the 0.5–4.5 m Shadow diagnostic interval. The existing conditional
0.5–4.5 m static v2 profile must not be confused with the v1 activation
file still named by the Fast Shadow launcher. Neither profile authorizes
motion from this run.

**RGB continuity implementation, 2026-11-13 (GitHub commit
`76ce60a68caf803c9413534c7c7f196ede9ca141`):** In the mask-only Fast
Shadow path, a confirmed ID may continue across a MAD-only PAUSE when the
next unique current RGB box matches the prior box within 0.5 s using the
existing 0.20 IoU and 0.75 relative-centre criteria. The previous depth is
never reused. Target loss, ambiguity, geometry refusal or a processing error
clears the carried ID. The audit and compact Bridge journal distinguish the
RGB continuity ID from a stereo-confirmed ID. Offline traversal of the 120
recorded boxes, with their driver timestamp intervals, kept one RGB ID
through all 85 MAD refusals and assigned all 35 eligible cycles to it. This
is a logic replay, not a new Pi measurement or proof of personal identity.
The MAD gate, range source, calibration and motor-off launcher are unchanged.

**RGB continuity Pi result, 2026-11-13 11:58:49:** The motor-off Bridge
journal `shadow_fast_20261113_115849/bridge.jsonl` (uploaded SHA-256
`e34b62a172669cec8715d4833a5f93edec82a5cbfb274b7f327359a53098ff09`)
contains 97 camera cycles over 25.334 s and 656 polls without a new cycle.
Every camera cycle reported exactly one eligible RGB mask. The first two
cycles had MAD refusals before a track was confirmed. Cycles 3–97 used one
RGB continuity ID: 46 had fresh coherent masked depth and diagnostic
`FOLLOW_ELIGIBLE`; 49 had `DEPTH_MAD_EXCEEDED`, retained that RGB ID only,
and stayed PAUSE with no confirmed `track_id` or published `distance_m`.
The longest MAD-only PAUSE interval was cycles 49–80 (8.233 s from first to
last decision); cycle 81 resumed with the same ID and fresh depth. All 51
MAD refusals stayed PAUSE. The accepted diagnostic front distances were
2.514–3.096 m. Driver-declared camera-to-Bridge-decision ages had median/max
0.263350/0.294845 s for AR0234 and 0.267712/0.355332 s for OV9281, all
below 0.5 s. The journal has no source snapshot bundles, no observed RGB
disappearance/reappearance and no two-person scene; it demonstrates continuity
through depth refusals in this one-person scene, not identity across loss,
physical range accuracy or target ownership. Driver SOE is declared, not
independently verified exposure timing. Motor execution was disabled and
`FOLLOW_ELIGIBLE` did not authorize motion. Next MVP depth issue is the 51/97
MAD refusals, especially the 32-cycle pause; investigate source geometry and
a measured physical datum before revising the depth policy or enabling motion.

**Fast local depth in the motor-off Shadow preview, 2026-11-13 (code
candidate):** The mask-only launcher now requests the existing two-fold
same-cycle local disparity-plane diagnostic on every frame. The compact
Bridge journal records its exact source-frame/mask binding, fitted fraction,
held-out axial residual MAD/p90 and the separate `control_depth_quality_shadow`
status alongside legacy whole-person MAD. No local quality or physical-error
limit has been invented; the old `FOLLOW_ELIGIBLE`/PAUSE and motor-disabled
boundary are unchanged. A local replay of the nine archived source bundles
from `shadow_fast_20261112_193449_review.tar.gz` used the saved original mask,
LR-gated disparity, calibration and bbox-derived inner ROI. It reproduced all
nine recorded mask-depth statuses and candidate sample counts. In the two
MAD-refused snapshots, cycles 10 and 30, local held-out residual MAD was
0.035/0.027 m, while absolute residual p90 was 0.143/0.109 m. Thus a low
local MAD alone would conceal substantial tails in these frames. The local
fit took 0.020 s median, 0.080 s maximum on this workstation replay (nine
bundles); this is not Pi timing. Twelve focused existing tests, one Bridge
record check, Python compilation and launcher syntax passed. Next: one
motor-off Pi run of this exact path to observe per-cycle local coverage,
residual tails and driver age; compare against the global-MAD pauses before
designing a versioned shape-aware decision rule. Physical error and person
surface ownership remain unverified.

**Fast local Pi result, 2026-11-13 13:29:08:** The motor-off Bridge journal
`shadow_fast_20261113_132908/bridge.jsonl` (uploaded SHA-256
`b44daf3543514d22fc0f958dd081abcea9a6967757c775eb2e1df39502cc58a5`)
has 96 camera cycles over 25.221 s and 658 no-new-frame polls. Each camera
cycle had one eligible instance, one supported depth layer, an exact
current-cycle/mask-bound local surface assessment, and driver-declared ages
below 0.5 s (AR median/max 0.26167/0.30525 s; OV 0.26737/0.30101 s).
Forty-two cycles were diagnostic `FOLLOW_ELIGIBLE`; 54 remained PAUSE from
whole-mask `DEPTH_MAD_EXCEEDED`, all retaining the same RGB continuity ID.
Local held-out axial residual MAD median/max was 17.14/30.09 mm and absolute
residual p90 median/max 57.80/90.34 mm over all 96. The local MAD medians for
global-MAD pass/refusal were 17.0/17.6 mm, and p90 medians 58.3/57.2 mm;
they do not separate the two groups here. Cycles 79–96 were an uninterrupted
global-MAD PAUSE for 4.500 s from first to last decision; local MAD remained
11.0–12.9 mm on sampled cycles 79–81 and 95–96, and p90 40.1–47.9 mm.
The candidate-layer front p05 was still computed, but no distance was
published during PAUSE. No source snapshot or independently measured person
surface distance was retained in this run. These figures show the existing
whole-mask 50 mm veto is a poor sole *shape-quality* discriminator in this
one-person scene; they do not establish that the low-residual surface is the
person or that its range is physically accurate. Local residual limits cannot
be chosen from these pass/refusal labels as if they were ground truth. Keep
the motor-off boundary while building an explicitly local, source-bound
front-surface candidate and checking it against a physical datum.

**Locally fitted candidate front, 2026-11-13 (code candidate):** The existing
Fast Shadow current-cycle worker now reports a separate
`local_candidate_front_geometry` when the one numerical depth candidate has
at least 100 points in locally fitted patches. The geometry uses original
measured stereo depths of only those candidate-layer points, not fitted or
corrected depths. A secondary depth group is excluded from the candidate's
local fit; the existing all-mask local diagnostic, all-mask front and
candidate-layer front remain available separately. The worker and client
bind the new report to the exact cycle, individual mask, segmentation model,
fusion arrays and front profile. Bridge journals its status, point count,
point-set label, provenance and p05. No local residual threshold, approved
Measurement or motor decision is added; selecting fitted patches can shift
the front p05 in either direction, so it is not a conservative clearance
bound. Replay of the nine previously verified 2026-11-12 source bundles
reproduced all nine original mask-depth statuses and candidate sample counts;
the locally fitted front existed in all nine, including the two global-MAD
refusals. The p05 difference relative to all candidate-layer points ranged
from -44.3 to +33.9 mm in those nine bundles. This is a source replay, not
new Pi timing or a measured person-surface error bound. Next: compare the
separately reported current-frame candidate with a measured physical datum
before using it in a shape-aware follow decision.

**Local candidate source capture, 2026-11-13:** Operator archive
`source-review.tar.gz` has SHA-256
`d40e70797541b8fc0bd98e8ea4a38b6a19783957e05cf5d8b4876004a4b08880`.
Its 416 Bridge rows contain 37 camera cycles and 379 no-new-cycle polls.
Four source bundles (cycles 6, 10, 20, 30) match their journal records by
bundle/JPEG/mask hashes, selected instance, model, driver timestamps and
decoded RGB payload; all four include the current stereo disparity, LR mask
and calibration arrays. The 37 cycles show one segmented person; the saved
RGB frames show that person approaching and changing posture, not a static
distance datum. All 37 have a locally fitted candidate front with 2,249–3,069
points and 0.859–0.995 fitted fraction. Whole-candidate depth MAD exceeds
0.05 m in 26/37 cycles, producing PAUSE; local held-out residual MAD in those
26 has median 0.0220 m. The other 11 are `FOLLOW_ELIGIBLE` under the existing
policy. This is a Bridge decision label, not motor admission. RGB continuity
retains one diagnostic ID in 32/37 cycles, including 21 PAUSE cycles.
Candidate-front known-term p05 changes from 2.915 to 2.275 m over the
9.84-second camera span, consistent with the saved images showing approach.
All 37 driver-declared ages to Bridge decision remain below 0.5 s (maximum
AR/OV 0.320/0.316 s); actual exposure timing remains unverified. No physical
front-rim-to-person measurement accompanied the archive. The local p05 is
therefore still unvalidated as a physical range or clearance bound. Obtain
the operator's before/after torso distance measurements if available; this
moving sequence cannot be treated as a stationary reference scene.

**Approximate stationary person datum, 2026-11-13:** The next operator archive
`source-review.tar(1).gz`, SHA-256
`cc559ca0fcca2f98916a61ccbfa624d1476b594fe23b01debe5863f57ba8d2a7`,
has 37 camera cycles over 9.96 s and four original-source bundles. All four
match the Bridge journal's bundle/JPEG/mask hashes, decoded RGB, selected
instance/model and driver timestamps; they retain disparity, LR mask and
calibration. Saved RGB frames show one mostly stationary person. All 37 cycles
have the same RGB/stereo-confirmed track and `FOLLOW_ELIGIBLE`; this is a
motor-off Bridge label. Whole-candidate MAD stays below 0.05 m (median
0.0352 m); local held-out residual MAD median is 0.0136 m. The locally fitted
candidate front has 3,783–3,903 points; its known-term p05 median is 2.256 m
and spans 2.234–2.272 m. Bridge's existing all-candidate range median is
2.239 m. The operator later clarified that the *approximate* 2,650 mm
reference was measured from the camera lens to the chest, not from the robot
front to the chest. Our earlier 394 mm comparison with the front-frame p05
was invalid because the origins, axis projection and selected surfaces differ.
The saved stereo optical-axis candidate median across the torso-like ROI is
2.689 m over the 37 cycles. A source-bound reconstruction of cycle 20
reproduced its 3,915 selected points and front p05, then found 807 points
projected into the central RGB chest patch x=770..1070, y=560..700 with
median optical-axis depth 2.653 m. This is a nearby axial-depth diagnostic,
not the same physical lens-to-chest tape length; the patch and lens surface
were not surveyed. The front geometry still has unsurveyed mount assumptions
and an unknown optical-to-rim datum. No metric error bound, correction factor
or motion admission follows from this approximate single reference. Do not
tune a local threshold to this run's labels.

**MVP working conclusion, confirmed by operator 2026-11-13:** In this
stationary-person scene, OV9281 supplies a stable depth surface on the
person's central chest. The source-bound cycle-20 axial-depth median of
2.653 m agrees at the scale of the operator's approximate 2.650 m
lens-to-chest observation. Treat person depth as available and practically
useful for the current MVP perception work. The apparent 3 mm difference is
not a calibrated accuracy claim; the tape length and axial depth are not
identical measurements. The outstanding implementation issue is selecting
the current-frame person surface and deriving a reliable robot-front range
without making whole-mask depth MAD the sole veto. The separate front-frame
geometry and motion admission are not established by this optical comparison.

**Current-frame stable local patch preview, 2026-11-13 (code candidate):**
The fast mask worker now screens each fitted patch of the one numerical
candidate layer using held-out axial residual MAD at most 0.05 m and absolute
p90 at most 0.10 m, with at least 24 points per patch and 100 selected points
in total. These are provisional diagnostic consistency limits, not a bound
on physical depth error. A separate `stable_candidate_front_geometry` uses
the original measured depths at only the selected patch points; the existing
all-mask, candidate-layer and all-fitted fronts remain in the audit. Provenance
binds the new field to the exact RGB instance, mask, model, fusion arrays,
cycle and front profile. The fast Bridge can use this field only in its
motor-off local preview when whole-mask MAD refuses, and only for a fresh
single RGB mask whose already confirmed ID continues unambiguously. It
cannot bootstrap an ID from an unconfirmed depth-refused cycle. Missing,
ambiguous, stale, mismatched or insufficient local evidence still yields
PAUSE. The existing coherent-depth path is unchanged; `--execute` remains
forbidden for fast-mask input. In a source-bound NumPy replay of the eight
newly saved bundles, all eight retained at least 2,032 stable points. The
MAD-refused moving-person bundle (cycle 10) retained 2,515 points in 48
patches; its selected-front p05 was 2.787 m. This replays the patch screen
and geometry on saved arrays, not a Pi timing or end-to-end adapter run.
Next: one motor-off Pi preview to observe the exact-cycle Bridge decision
and driver age with this branch before discussing a physical follow step.
