# SIEE — Nav2 + UnifiedUart + Velocity Smooth handoff
Date: 2026-12-02

## Owner-approved development order
**DECISION — OWNER_APPROVED.** First achieve confident autonomous movement, LiDAR/SLAM mapping, localization, route planning and replanning, and autonomous exploration of all accessible rooms in the apartment. Save one unified map when reachable unexplored goals are exhausted; report inaccessible/unknown areas. No artificial room, distance or mission-duration caps. Frontier selection is a candidate, not a frozen contract.
After confident autonomous movement, return AR0234 for object detection and OV9281 for distance measurement, reusing validated calibration and three-sensor spatial/temporal association. Camera object perception is deferred, not removed from the architecture; below-LD19-plane obstacle protection remains open. Do not waive applicable safety.
The owner requests Nav2 integration in a new ChatGPT chat and allows Codex for transition/documentation and commits. Do not infer motion or flash authorization. Work one checkable step at a time.

## Authoritative baseline
- Repository: stanisked/SIE.
- Branch: codex/siee-three-sensor-spatial-association-v1-20261126.
- Last executable source: 445c994854cc44f06ec1ca7056e12a3408d489d5. Subsequent documentation-only commits do not identify a different application.
- Firmware: v4_2_uart_shadow_v16_4_velocity_smooth.
- Application SHA-256: 55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57.
- Tested host archive SHA-256: 0bbee7e0eb46ef572dc789e37a6a97264fb660edb6864277a6d45c406ebc6053.
- Exact tested powered source, binary and host archive backup: /home/kestabor/SIEE_backups/velocity_smooth_baseline_20261202.Xnqv82.
- Published source defaults to inhibited continuous drive; installed application is the separately tested powered build. Host compatibility/provenance publication changes passed regression, not another powered trial.
- Laptop local HEAD was 445c994854cc44f06ec1ca7056e12a3408d489d5 at publication; only reported untracked item was firmware build/. Verify branch and local/remote HEAD; fast-forward only where appropriate. Preserve local work, no reset/clean/force push or merge to main. PR #13 remains draft and unchanged.
- Pi piecake, SSH elwis@100.70.100.29, ROS 2 Jazzy. Laptop ROS 2 Lyrical / Python 3.14.4. Last diagnostic domain 199/LOCALHOST; verify actual runtime settings rather than freezing diagnostic settings as mission policy.

[Full Velocity Smooth baseline, evidence and recovery](SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md).

## Facts and limits
**FACT (operator terminal and observation).** Final supervised session CAPTURE_COMPLETE, no refusals, 3976 odometry publications, final epoch 180, final STOPPED, no UART owners after close. Pronounced jerks disappeared; confident in-place turns. Owner accepted VELOCITY_SMOOTH_WORKING_BASELINE. Tests: 12 native controller, 9 historical illustrative plant, 65 host regression; 86 total. Plant tests are not calibrated physical Velocity Smooth validation.
Evidence: /home/elwis/.local/state/sie/evidence/step76_velocity_smooth.b_c53zt5; manifest SHA-256 e8705937a86e08c303c0ecbe09299c42d94ec570ceec8a7e51504885955a0547; boot 536A2869485497E1. Original source_commit=null, physical_stop_verified=false and traction_power_disconnected_operator_attestation=false remain unchanged. No independent physical-stop proof or new hardware trial claimed.
Reuse scoped milestones: 75.5c Mount v2 manual motor-off mapping, 75.6c planning, 75.6d shutdown correction (original physical FAIL preserved), 75.6e Controller Server recorder-only, Step 76 motor-off mock, 76.2 motor-off firmware, 76.3 unified UART/odometry. Recorder-only is not live Nav2 actuation. Preserve all earlier FAIL evidence.
**OPEN:** live Nav2 actuation, independent stopping/braking evidence, legacy v13 bounded braking fault (assess relevance from evidence), below-LD19-plane obstacles (nominal plane 465 mm), scan-time TF availability, autonomous exploration. General navigation_admitted=false; powered_motion_authorized=false. Maintain applicable existing authorization and physical safety; no powered motion merely to recover context.

## First engineering task
Read current PROJECT_CONTEXT.md, AI_CONTEXT.md, AGENTS.md, README.md, docs/architecture/SIE_RULES.md and applicable ES/Data Contracts, WORKING_BASELINE.md, this handoff, Velocity Smooth handoff, SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md and SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md. Review ../diagnostics/nav2_controller_step75_6e.md, continuous_motion_step76.md, unified_uart_step76_3.md, physical_continuous_motion_step76_4.md.
Inspect tools/diagnostics/step76/{execution,unified_uart,qualify_unified,motor_off_v16,keyboard_drive}.py and launch-unified-from-laptop.sh; ros2/sie_ros2/sie_ros2/wheel_odometry_uart.py; existing Nav2/SLAM/TF/config/recorder modules and tests. Discover exact topic names and message types from actual code and target graph; do not assume /cmd_vel type. Historical Graphify AST last verified 2026-11-16/db8097ea4239dcf45ef7598c831a45648d2498fd; stale for current code. Use as index and verify source; refresh if available/useful. No refresh claimed here.

First checkable deliverable: read-only audit of current Nav2 command topic/type, timebases, and executor/odometry/TF ownership; then minimal compatible integration with regression evidence. Reuse UnifiedUart (offer, step, request_stop, rearm, initialize), its single UART owner, live encoder odometry, common wheel scaling, freshness/lease, reversal stop/rearm, zero, STOP precedence, command silence and watchdog. No direct PWM/keyboard route for Nav2. Preserve frame IDs, geometry, calibration and source provenance. Check map -> odom -> base_link -> sensor frame ownership; prevent duplicate UART or odom publishers.
**Proposed integration, not frozen contract:** Nav2 velocity output -> existing authorized execution boundary -> UnifiedUart -> CVEL_V1 -> Velocity Smooth. Encoder feedback -> same UART owner -> odometry/TF -> SLAM/localization and Nav2. Nav2 is replaceable; World State Manager sole writer; Decision Engine operates on World State. No parallel execution authority.
If needed, motor-off/simulated wiring regression on target Pi Jazzy before authorized supervised motion; no gratuitous repeat of closed transport or traction tests. Physical cutoff and applicable stopping/obstacle safeguards required for powered trial. Preserve ARCH-014 NO RESTRICTIONS, Challenge Before Acceptance, Task-Sufficient Accuracy, Hardware Independence, Evidence Graph, Data Contracts and versioned calibration.

## New chat
Title: SIEE | Autonomous Spatial Exploration | Nav2 + UnifiedUart | 02.12.2026.
Prompt: Restore SIEE from GitHub using this handoff, verify current branch HEAD and last executable source. Recover Velocity Smooth baseline, navigation-first/cameras-second decision, open safety issues. Begin with the read-only interface/ownership audit above. Do not redo traction tuning, reflash, reset calibration, repeat closed experiments or start powered motion for context recovery. Work one verifiable step at a time; distinguish FACT / DECISION / HYPOTHESIS / OPEN.

Documentation-only transition. No executable source changes, hardware actions, Graphify refresh, PR #13 changes or Drive synchronization claimed.
