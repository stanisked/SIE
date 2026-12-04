# SIE | Step 75.1 Spatial Navigation Architecture Audit

**Second autonomous trial, 2026-12-04.** Observed free map area grew by 6.24 m². An ESP32 fault latch ended the mission. The host now invalidates old STOP evidence and captures the latched controller state during emergency cleanup. Physical completion remains open. [Trial analysis and replay](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#second-physical-trial-and-fault-shutdown)

**Autonomous mission trial, 2026-12-04.** The first physical run generated goals without operator coordinates and ended safely on CANCEL with no map growth. The viewpoint and UNKNOWN-start recovery correction is software-verified. Physical mission completion remains open. [Trial analysis and replay](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md#first-physical-trial-and-viewpoint-correction)

**DECISION — OWNER_APPROVED, 2026-12-04.** Autonomous Mission Runtime is the primary mobile MVP. The operator submits apartment exploration and authorizes one powered session. SIE selects goals autonomously and saves a unified map. Manual navigation and diagnostics remain engineering tools. Precision Approach continues independently of autonomous MVP development. [Runtime and verification handoff](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md)

**ARCH-014 Jazzy verification, 2026-12-04.** Executable `234a5f0` passed 29/29 motor-off fixture and regression tests on Pi 5, including both real DDS fixtures. Physical Precision Approach and residual TF observability remain open. Remediation remains PARTIAL and compliance OPEN. [Evidence and next experiment](SIEE_ARCH014_HANDOFF_20261203.md#integrated-jazzy-verification-and-precision-approach-readiness)

**ARCH-014 goal recovery.** Candidate `a142c57` passed 147 local software tests. Recoverable Nav2 failures can return to goal selection after verified action termination and, where execution was acquired, verified STOP and settle. Live Jazzy and physical validation remain open. [Handoff](SIEE_ARCH014_HANDOFF_20261203.md#goal-recovery-and-completion)

**Current continuation — 2026-12-03.** ARCH-014 audit completed, remediation partial, compliance open. Executable revision `9df383751ea2cc8e06eee274b28ba8a2239b09bc` passed 130/130 software tests, including the m2Z9MY mock regression. This revision has no Pi deployment or physical validation. Firmware and Precision Approach are unchanged. [Current handoff](SIEE_ARCH014_HANDOFF_20261203.md)

**Historical continuation — 2026-12-02.** [Nav2 integration handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next: Nav2 integration and autonomous LiDAR/SLAM exploration of the entire accessible apartment, then return RGB/stereo object detection and distance measurement after confident autonomous movement. Historical checkpoints, original failures and qualification limits below remain unchanged. No general navigation or powered-motion admission.

**DECISION — `OWNER_APPROVED`, 2026-11-27.** Close Step 74 as
`LIVE_ENTITY_CENTRIC_DIAGNOSTIC_INTEGRATION_COMPLETE` and start Step 75, ROS 2
Spatial Navigation Integration. The immediate goal is the shortest defensible
path to the Autonomous Person Following MVP. Step 75.1 audits and proposes.
Implementation, execution, and admission require their existing approvals.
[Step 74.5 closure and evidence](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md#step-745--live-entity-centric-diagnostic-integration-complete)

**FACT.** The audited source is `35e103d700a8d764241f08c9eb770dd51b8983dc`.
Local and GitHub matched at the start. The private Step 74 primary files were
unavailable locally. Pi SSH rejected authentication, so package installation,
ROS graph, and loaded configuration on the Pi remain unverified. Historical
runtime results below are explicitly operator-reported. The available
2026-11-16 Graphify AST report names ancestor `db8097ea4239dcf45ef7598c831a45648d2498fd`.
The graph file matched recorded SHA-256
`9e068e27a46cfca02382370cb21465c749a3e6ad35fc1d16e948ab96e04c4e93`.
It predates the live three-sensor work. The findings below use the current
tracked manifests, launchers, interfaces, profiles, and firmware.

## ROS 2 implementation inventory

| Capability | FACT — tracked implementation and existing evidence | PROPOSAL — gap and dependencies |
| --- | --- | --- |
| Package and launch | [`sie_ros2` package.xml](../../ros2/sie_ros2/package.xml) is the only tracked ROS package manifest. [setup.py](../../ros2/sie_ros2/setup.py) installs two launches and the contract-node entry points. [`sie_pipeline.launch.py`](../../ros2/sie_ros2/launch/sie_pipeline.launch.py) starts Perception, Navigation Contract, and Supervisor, with optional LD19 and static TF off by default. Its composed sensor launch was reported working on the Pi. The separate [supervised launch](../../ros2/sie_ros2/launch/sie_pipeline_supervised_mvp.launch.py) explicitly enables the bounded-forward executor path. No launch starts Nav2, SLAM, odometry, or a state publisher. [Launch evidence](../../ros2/sie_ros2/README.md#integrated-launch-acceptance-2026-11-25-operator-evidence) | Inventory Pi overlays and installed Jazzy packages first. Preserve both existing launches and keep any future motor-off navigation bringup separate from the supervised motion launch. |
| Perception interfaces | [`PerceptionContractNode._callback`](../../ros2/sie_ros2/sie_ros2/perception_node.py) validates JSON from `/sie/perception/raw_measurement` for `/sie/perception/measurement`. [`Ar0234Ov9281MetricMeasurementNode`](../../ros2/sie_ros2/sie_ros2/ar0234_ov9281_metric_measurement_node.py) is a separate producer with a conditionally activated static or stop-and-measure recommendation profile. It is outside the default phase 1 launch. Step 74 instead consumes the existing camera audit and raw scan and publishes two isolated diagnostic String streams via [`DiagnosticSession`](../../ros2/sie_ros2/sie_ros2/live_entity_centric_node.py). Its Pi trials are operator-reported. [Static activation scope](../calibration/ar0234_ov9281_decision_chain_activation_v1.md) · [Step 74 interface](../diagnostics/live_entity_centric_integration_v1.md#ros-2-interface) | Preserve source evidence. Qualify the moving-target position and validate its effect on navigation separately from the activated static path and from diagnostic readiness. |
| Navigation and Decision Engine | [`NavigationContractNode._callback`](../../ros2/sie_ros2/sie_ros2/navigation_node.py) calls [`navigation_decision`](../../ros2/sie_ros2/sie_ros2/contracts.py#L656) directly from a validated Measurement. It emits `STOP`, `TURN_REOBSERVE`, or `FORWARD_REOBSERVE` with `execution_authorized=false` on `/sie/navigation/decision`. [Contract tests](../../ros2/sie_ros2/test/test_contracts.py) cover the recommendation boundary. [`PersonApproachDecisionEngine`](../../vision_core/person_approach/decision.py) is a separate bounded stabilization prototype; `sie/decision_engine/engine.py` is a [scaffold](../../sie/decision_engine/engine.py). This branch has no implemented ARCH-006 navigation loop using modeled-world facts from World State. | Reuse the recommendation and fail-closed test patterns. Put admitted moving-target facts through the World State Manager and use existing decision roles. Use Nav2 to plan and control within an admissible request. A topic name or class name alone supplies no authority. |
| World State, Knowledge Engine, Task Evaluator | [`sie/world_state/updater.py`](../../sie/world_state/updater.py), [state](../../sie/world_state/state.py), [Evidence Graph](../../sie/evidence/graph.py), and [Task Evaluator](../../sie/task_evaluator/evaluator.py) are scaffolds. No wired ROS World State or Knowledge Engine interface was found. The [approved architecture rules](../architecture/SIE_RULES.md) assign factual updates to the World State Manager and require the approved Knowledge Engine and Task Evaluator boundaries. | Implement only the approved minimum for current target and task evaluation after the input qualification path is defined. Reuse Data Contract boundaries and evidence links. |
| Supervisor and actuator bridge | [`SupervisorContractNode._callback` and `_execute_decision`](../../ros2/sie_ros2/sie_ros2/supervisor_node.py) default to execution disabled. The separately configured supervised mode checks its profile, session, timestamps, controller state, and re-observation, then uses one bounded HTTP forward action. The newer [`run_session` / `_run_session_unlocked`](../../vision_core/tools/run_shadow_uart.py) uses [`ShadowSupervisor`](../../vision_core/tools/shadow_supervisor.py) and [`UartHttp`](../../vision_core/tools/uart_http_transport.py) for guarded segments and status. Earlier supervised motion evidence applies to those envelopes, and v13's short turn still faulted. No tracked ROS velocity-to-actuator bridge or validated continuous velocity contract was found. [Approach evidence](../diagnostics/v7_supervised_approach.md) · [v13 evidence](SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md) | Reuse bounded feedback and stop patterns as evidence for a later reviewed executor. Keep motion output disconnected until a suitable actuator interface, stop behavior, authorization, and an independent protection path are verified. |
| Robot description, TF and navigation configuration | The tracked launch inventory contains no URDF, Xacro, robot state publisher, robot footprint, map, Nav2 costmap, planner/controller, or SLAM configuration. The only tracked navigation-relevant broadcaster is the optional LD19 `static_transform_publisher`. [`sie_pipeline.yaml`](../../ros2/sie_ros2/config/sie_pipeline.yaml) configures JSON transport and recommendation thresholds. It is not a navigation-stack configuration. | Verify installed packages independently, establish frame ownership and measured geometry, then create the smallest separate motor-off Nav2/SLAM configuration. A minimal description can publish the measured static frames without a detailed visual model. |

## Frames and datums

**FACT.** ES-005 requires explicit spatial frames and deterministic
transforms. Use the existing calibrated functions and source identities.
Display aliases, provisional assumptions, and approximate offsets do not
supply validated TF edges. [Spatial Model](../architecture/SIE_SPATIAL_MODEL.md)

| Frame or link | FACT — source and status | PROPOSAL — required disposition |
| --- | --- | --- |
| `map → odom` | Neither a map producer nor this TF edge is tracked in the launches. No persisted map/localizer configuration was found. | Use one mapping or localization authority once the odometry and scan TF chain are verified. No fabricated static map alignment. |
| `odom → base_link` | No continuous odometry producer, `nav_msgs/msg/Odometry` publisher, or dynamic robot TF broadcaster was found. `base_link` is named as an LD19 TF parent with no tracked wheel-centred datum definition. | Establish the body origin relative to the wheel geometry, with X forward, Y left, and Z up. Give one odometry source authority for dynamic TF and twist. |
| `base_footprint` | No tracked SIE definition or transform was found. | Use the measured `base_link` convention initially if it meets the chosen stack's configuration. Introduce a ground projection only if required and supported by the measured datum. |
| `base_link → ld19_sensor` | [`generate_launch_description`](../../ros2/sie_ros2/launch/sie_pipeline.launch.py) optionally publishes `(-0.023, 0, +0.212) m` with zero RPY. The operator confirmed publication and qualitative orientations. Z uses optical-window centre and the alignment is provisional. | Verify actual origin, laser plane, alignment, and applicability to the chosen base origin before using this as navigation TF. One broadcaster owns the child frame. |
| AR0234 and OV9281 camera frames | `ar0234_image_frame` is pixel space. `ar0234_optical_frame` is the camera optical frame named by the offline replay. Its extrinsic to OV9281 physical left has scoped static evidence. The stereo pipeline uses `rectified_left_optical_frame`, `R1ᵀ` into physical left, and physical right as part of the stereo calibration. Source labels include `ov9281_physical_left_optical_frame` in the camera audit and `physical_left_optical_frame` in the diagnostic geometry model. There is no tracked camera-to-base TF tree. [Activation](../calibration/ar0234_ov9281_decision_chain_activation_v1.md) · [Stereo reconstruction](../diagnostics/stereo_lidar_joint_static_v1.md) | Bind the exact source label and calibration revision at the adapter. Validate the camera-to-base pose for navigation while preserving the camera-internal calibration and distinction between optical and pixel coordinates. |
| `physical_left_lens_front_rim_frame` | [`mechanical_transform`](../../sie_core/geometry/camera_lidar_mechanical_geometry_v1.py) uses the reported LD19 offset from the rim `(+0.158, +0.030, +0.195) m` in robot-aligned axes and camera pitch `20°`. Yaw and roll have provisional assumptions and geometric uncertainty is unknown. It refuses an optical-centre transform. [`estimated_ld19_transform`](../../sie_core/geometry/camera_lidar_optical_datum_v1.py) adds an estimated optical datum of about `13.3022 mm` using the historical `12.5 mm` forward component and an optical-axis assumption. This returns `estimated_physical_left_optical_frame` for diagnostics. | Keep both profiles out of navigation TF. Reuse their provenance in a narrowly scoped transform review. Physical rim, estimated optical origin, and calibrated stereo frames remain distinct. |
| Robot front-plane datum | [Front mount profile](../../vision_core/config/diagnostics/robot_front_mount_operator_v1.json) records `0.21 m` rim setback and `15°` pitch with unknown optical-centre-to-rim forward offset. [`describe_front`](../../vision_core/person_localization/robot_front_geometry.py) outputs a partial value in `robot_longitudinal_axis_from_front_plane` with `distance_from_front_m=null`. Step 74 uses this profile independently of the separate 20° camera–LiDAR mechanical profile. | Reconcile the 15° and 20° datums and their mount revisions against the installed configuration before any base transform or clearance is admitted. Preserve both historical profiles. Do not construct a footprint or clearance by chaining them. |

## Odometry and motion feedback

**FACT.** The audited [v13 sketch](../../firmware/esp32/traction_control_v4_2_uart_shadow_v13_brake_continuity/traction_control_v4_2_uart_shadow_v13_brake_continuity.ino)
contains signed per-wheel counters. `onRightEncoderA` and `onLeftEncoderA`
trigger on A rising and use B phase for sign. `readMotionCounts` documents
forward sign correction `right=-rightRaw`, `left=leftRaw`, then applies the
active command direction. The source records effective loaded diameters
`0.0646 m` right and `0.0652 m` left (effective radii `0.0323 m` and
`0.0326 m`), `205/206` rising counts per wheel revolution, and
`TRACK_WIDTH_M=0.290`. `TURN_EFFECTIVE_TRACK_WIDTH_M=0.2941` is a
turn-specific fit. These are recorded controller parameters and limited trial
calibrations. Their accuracy for accumulated navigation pose and twist is
unverified. Neither track width defines footprint width.

**FACT.** `startMotion` calls `resetEncoderCounts`; `updateDistancesFromEncoders`
computes per-command wheel distances, average progress, and encoder-derived
heading. The regulated loop calculates wheel speed from count deltas over
its local interval. The HTTP status builder exposes wheel/profile speed
fields. The v13 UART `buildUartStatus` and `buildUartStatusCompact` expose
boot and command context, raw wheel counts, command-local distances and
heading, without continuous signed twist or a count-snapshot time. Fault
and steering timing fields concern specific controller events.
[`UartHttp.__call__`](../../vision_core/tools/uart_http_transport.py)
provides request identity and CRC. [`run_shadow_uart.call`](../../vision_core/tools/run_shadow_uart.py)
journals host `started_s` and `completed_s`; these bound the request interval
where the response is valid. They are not a firmware encoder sample clock.
[`expand_status`](../../vision_core/tools/shadow_uart_compact_status.py)
expands compact names with the same telemetry limits.

**FACT.** Current evidence supports per-command progress and controller
diagnostics. Continuous ROS odometry is not established. The counters
reset at motion start within a boot. UART response snapshots lack a
continuous count epoch and sample timestamp that would disambiguate
resets, gaps, direction, and stopped intervals. No usable IMU acquisition,
calibration, topic, or hardware evidence was found in the audited branch.
Pi-side external sources remain unknown. The v13 supervised right-turn
trial latched `BOUNDED_DISTANCE_LIMIT` and ended FAULT, STOP confirmed and
PWM 0/0. Physical traction-power state and independent off-Pi v13 archive
were not confirmed in that record. [v13 handoff](SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md)

**PROPOSAL.** First inspect the installed graph and existing telemetry.
If no adequate source exists, separately review a minimally invasive,
boot-scoped signed cumulative wheel-count sample with firmware monotonic
sample time, sample/reset identity, and fault provenance. Keep bounded
motion counters and the recorded fault intact. Use the recorded wheel
scales and physical sign as candidates to check. Survey the effective
wheel separation and chassis datum only where existing measurement
records leave gaps. Verify rollover, reset, reverse, monotonicity, timeout
and invalid-output behavior on fixtures and saved records before proposing
any physical calibration. A later separately authorized validation should
compare encoder-derived forward progress and heading with independent
distance and angle references under load and establish drift, timing and
covariance. One odometry adapter should publish consistent `Odometry` and
`odom → base_link`, with pose and twist expressed in their declared frames.
An IMU or filter is optional if wheel-only odometry meets the validated
MVP envelope. [Nav2 Jazzy state estimation](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/state_estimation/)

## Raw LD19 to SLAM, localization, costmaps and protection

**FACT.** The external `ldlidar_stl_ros2` package was previously built on
the Pi under `~/siee_lidar_ws`. The default launch opens no LD19 serial
port. Its opt-in configuration identifies `/dev/ttyUSB0` at 230400 baud,
`/sie/lidar/scan_raw` as `sensor_msgs/msg/LaserScan`, `ld19_sensor`,
CCW and no crop. Runtime scan publication and the provisional TF have
operator evidence. Actual device binding, active publisher, QoS and
loaded `use_sim_time` need an inventory rather than an assumption.
LD19 header time describes the driver's ROS conversion/publication.
Physical acquisition time is `UNKNOWN`. The Step 74 obstacle topic is
an independent JSON diagnostic and carries no admitted navigation or
safety status. [Sensor launch provenance](../../ros2/sie_ros2/README.md) ·
[LD19 timestamp policy](../ros2/ld19_timestamp_provenance_freshness_v1.md)

| Use of the existing raw scan | PROPOSAL — minimum route and prerequisites |
| --- | --- |
| SLAM and mapping | Configure SLAM Toolbox Jazzy to subscribe directly to `/sie/lidar/scan_raw` after verifying scan geometry, timestamp/TF compatibility, and frame ownership. Supply time-aligned `odom → base_link → ld19_sensor`. Validate with already available replay or isolated outputs before an authorized live stage. SLAM owns `map → odom` when mapping. [SLAM Toolbox Jazzy](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy) |
| Localization | For a repeatable route, preserve the map and tested initialization; use the verified SLAM Toolbox localization mode on its saved pose graph if it meets the MVP requirement. Select one `map → odom` authority for the chosen localization mode. An alternative localization package can wait. [SLAM Toolbox Jazzy localization](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy) |
| Local obstacles and Nav2 costmaps | Feed the same raw scan to the configured Nav2 LaserScan obstacle layer. Use a measured footprint and tested inflation policy. Use local `odom` and global `map` when available. Check frame/time transforms, valid hit marking, and cleared/unknown cells independently. Keep missing or invalid returns unknown and verify any proposed finite-ray clearing policy before relying on it. Avoid a second beam projection solely for costmaps. [Nav2 Jazzy Costmap 2D](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/) |
| Independent runtime protection | Use validated scan and feedback freshness and stop behavior independent of target identity, decision approval, and planning success. Evaluate a direct-scan software gate such as Nav2 Collision Monitor with verified coverage, fail-closed stale/invalid data and stop-chain tests. It is an additional CPU-level tool with no hard real-time certification. Preserve the physical cutoff and independent firmware protections, and validate the end-to-end stop envelope separately. [Nav2 Jazzy Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/) |

**FACT.** No SIE Nav2/SLAM configuration or dependency declaration was found,
and the Pi package query did not authenticate. Installation of Nav2, SLAM
Toolbox, Collision Monitor, or robot-state publisher remains unknown.
An upstream launch or installed package is a dependency candidate, with no
evidence of a working SIE stack. No planner, controller, footprint, command
topic type, lifecycle setup, or Pi navigation configuration is validated.

**PROPOSAL.** Check Jazzy package versions and existing overlays before
choosing exactly one shipped planner and one differential-drive-compatible
controller. Verify message type, frame IDs, rate, and lifecycle defaults
against the installed versions. Use the same Pi 5, headless, and isolate or
disconnect motion outputs in initial software verification. Measure CPU,
memory, and diagnostic latency with perception and navigation software
together before drawing capacity conclusions from the Step 74 Pi rates.
Do not introduce a second path planner, a custom localization engine, or a
robot-localization filter solely to satisfy an example.

## Moving target evidence and role boundaries

**FACT.** [`semantic_from_camera`, `spatial_from_camera` and `camera_view`](../../ros2/sie_ros2/sie_ros2/live_entity_centric_v1.py)
retain source cycle, session-local track, instance, mask/model and calibration
references, packet IDs, camera timestamps, age, and method-specific quality.
The live spatial output is scalar. The preferred stable torso-core median is
a partial longitudinal known term. The fallback is rectified optical Z.
The upstream [control preview](../../ros2/sie_ros2/sie_ros2/ar0234_ov9281_control_preview_node.py)
can emit `shadow_target_bearing_deg` from an undistorted AR0234 centre ray.
That bearing is camera-relative, and Step 74 does not package it as a base-frame
target vector. The separate full-resolution [audit `_frustum_associate`](../../ros2/sie_ros2/sie_ros2/ar0234_ov9281_dynamic_association_audit_node.py)
and static [Metric Measurement `_associate`](../../ros2/sie_ros2/sie_ros2/ar0234_ov9281_metric_measurement_node.py)
paths have physical-left XYZ or bearing candidates in their own scopes.
They do not validate dynamic base-relative XY, uncertainty, target validity
time, or odometry alignment for this Step 74 stream.

**PROPOSAL.** For the first moving-target adapter, reuse same-cycle
camera geometry to qualify planar position or a defensible bearing/range
pair referenced to one validated frame. Optical depth, AR0234 ray bearing,
and the partial front term have distinct origins and axes; combining them
as if they were one vector would lose datum and lateral information.
Produce a goal only from an accepted current target fact after applying
observable uncertainty, source freshness, time-appropriate base/odom TF,
and the approved standoff and visibility constraints. Use the existing
[depth-admission draft](../diagnostics/control_depth_admission_draft_v1.md)
as a checklist for focused validation, including lateral/axial error,
target loss and reacquisition, measurement age, and applicable transform.
The 500 ms diagnostic window supplies no navigation freshness threshold.
A planar position is sufficient to evaluate the MVP; a full torso pose,
permanent identity, or LD19 membership is optional for this milestone.

**DECISION.** Preserve the approved [Fundamental Architecture Baseline](../../PROJECT_CONTEXT.md#fundamental-architecture-baseline)
and [Responsible Autonomy and Decision Governance Principles](../../PROJECT_CONTEXT.md#responsible-autonomy-and-decision-governance-principles).
Only the World State Manager writes accepted modeled-world facts, with
provenance and confidence traceable through the Evidence Graph. The Decision
Engine obtains modeled-world facts from World State and retains its approved
Knowledge Engine and Task Evaluator inputs under ARCH-006. The Knowledge
Engine owns approved engineering knowledge and rules. The Task Evaluator
assesses task state and outcomes. Independent
admissibility validation and authorized execution remain distinct.
Independent runtime protection must work through camera loss or semantic
uncertainty. [Evidence Graph](../architecture/SIE_EVIDENCE_GRAPH.md) ·
[Architecture rules](../architecture/SIE_RULES.md#arch-006)

**PROPOSAL.** Use this data flow when its prerequisites are accepted.

```text
Camera evidence → applicable Measurement → interpretation → verifiable Fact
  → World State Manager → World State → Decision Engine
                                        ↑ Knowledge Engine rules and Task Evaluator outputs
  → independent admissibility validation → authorized execution request
  → Nav2 goal or path processing → protected executor → outcome feedback

LD19 raw scan + qualified TF/odometry → SLAM or localization + Nav2 costmaps
LD19 raw scan + independent freshness/stop inputs → independent runtime protection
```

Use one reviewed, cancellable goal interface supported by the installed
version. Nav2 supplies planning and local control for the authorized
request, while SIE owns target selection, task sufficiency, and admissible
interaction. Keep target-loss/cancel handling and outcome re-observation
within approved boundaries. Earlier `FORWARD_REOBSERVE` decisions and
Step 74 diagnostics cannot serve as live goals or bypass this chain.

## Critical path and actual blockers

1. **PROPOSAL — Step 75.2, read-only odometry-input and Pi navigation preflight.**
   Identify the installed Jazzy stack, currently visible TF/odom authorities,
   and the actual signed counter/timing fields in saved v13 status evidence.
   Record observed, absent-from-graph, or unverified status for each item.
   This resolves dependency and telemetry uncertainty without reopening
   perception work.
2. **PROPOSAL — establish the minimum frame and odometry foundation.** Once
   Step 75.2 resolves inputs, qualify one signed-wheel odometry source with
   timestamp/reset semantics and a measured base/LD19 transform and footprint.
   Validate first using software and recorded data. These are prerequisites for
   useful SLAM, costmaps, and a stable local navigation reference.
3. **PROPOSAL — qualify moving target evidence in parallel.** Reuse the
   existing camera observations and calibration. Limit new work to the
   missing base-relative position, clocks, error/age, and approval evidence.
   Route accepted data through the World State and decision boundaries.
4. **PROPOSAL — verify navigation with outputs isolated.** First verify the
   local `odom`-relative path on the validated frames, then add one
   SLAM/localization authority for map-based routing. Configure costmaps
   and one installed planner/controller. Verify error and cancellation behavior,
   target expiry, independent obstacle handling, and Pi resource use under
   comparable load. Keep executor commands disconnected.
5. **PROPOSAL — qualify execution and independent protection before moving.**
   The v13 braking fault, controlled actuation/feedback, stop/cancel
   behavior, independent collision protection, and owner authorization are
   actual blockers to autonomous motion. Resolving them is separate from
   configuring a planner. Until then, qualifying execution remains open.

**FACT.** Diagnostic perception, independent raw LD19 geometry, and
conditional static recommendations already have scoped evidence. Full
camera–LiDAR extrinsics, semantic matching of obstacles, an IMU or
multi-sensor odometry filter, detailed URDF visuals, an additional
localization stack, and generalized reasoning can be deferred unless the
chosen, validated MVP requires them.

## Step 75.2 exact read-only Pi preflight

**PROPOSAL.** Run this once from the Pi's existing Jazzy environment with
its normal deployed overlay already sourced. The commands inspect packages,
an existing ROS graph, and private saved telemetry. They do not install
packages, launch navigation, open a UART, or send controller commands.
If the graph is idle, record the resulting nonvisibility.
`ros2 pkg prefix` probes overlays as well as binary installs, while
`dpkg-query` identifies installed Debian packages.

```bash
source /opt/ros/jazzy/setup.bash
if test -r /home/elwis/siee_lidar_ws/install/local_setup.bash; then
  source /home/elwis/siee_lidar_ws/install/local_setup.bash
fi

repo=/home/elwis/dev_ws/sie_live_identity_20261119
git -C "$repo" rev-parse HEAD
git -C "$repo" status --short --branch
printf 'ROS_DISTRO=%s ROS_DOMAIN_ID=%s\n' "$ROS_DISTRO" "${ROS_DOMAIN_ID:-0}"
for pkg in sie_ros2 ldlidar_stl_ros2 tf2_ros nav_msgs slam_toolbox \
  nav2_bringup nav2_msgs nav2_planner nav2_controller nav2_costmap_2d \
  nav2_collision_monitor robot_state_publisher robot_localization; do
  printf '%s: ' "$pkg"
  ros2 pkg prefix "$pkg" 2>/dev/null || printf 'not visible in sourced overlays\n'
done
for pkg in ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-collision-monitor ros-jazzy-robot-state-publisher; do
  dpkg-query -W -f='${binary:Package} ${db:Status-Abbrev} ${Version}\n' "$pkg" 2>/dev/null ||
    printf '%s: not present in dpkg records\n' "$pkg"
done

ros2 node list --no-daemon
ros2 topic list --no-daemon -t
for topic in /sie/lidar/scan_raw /odom /tf /tf_static /map /robot_description /cmd_vel; do
  timeout 6s ros2 topic info "$topic" --no-daemon --verbose || true
done
timeout 6s ros2 topic echo /sie/lidar/scan_raw sensor_msgs/msg/LaserScan \
  --no-daemon --once --field header --qos-reliability best_effort || true
timeout 6s ros2 topic echo /tf_static tf2_msgs/msg/TFMessage \
  --no-daemon --once --qos-durability transient_local || true
timeout 6s ros2 topic echo /tf tf2_msgs/msg/TFMessage --no-daemon --once || true
timeout 6s ros2 topic echo /odom nav_msgs/msg/Odometry --no-daemon --once || true
```

For saved v13 status evidence, report filenames, hashes and field coverage
without exposing command payloads or serial identifiers. Keep the raw files
private.

```bash
evidence=/home/elwis/.local/state/sie/evidence/v13_right8_20261123_205406
if test -d "$evidence"; then
  find "$evidence" -maxdepth 2 -type f -printf '%P\n'
  python3 - "$evidence" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
fields = ("boot_session_id", "right_encoder_raw_count", "left_encoder_raw_count",
          "right_speed_m_s", "left_speed_m_s", "heading_rad")
found = False
for path in sorted(root.glob("**/*.jsonl")):
    n = paired = bracketed = 0
    covered = set()
    for line in path.read_text().splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if not isinstance(row, dict) or row.get("method") != "GET" or row.get("code") != 200:
            continue
        if row.get("endpoint") not in ("/status", "/status-compact"):
            continue
        body = row.get("body")
        if not isinstance(body, dict):
            continue
        n += 1
        covered.update(key for key in fields if key in body)
        paired += (("right_encoder_raw_count" in body and "left_encoder_raw_count" in body)
                   or (body.get("_") == 1 and "x" in body and "w" in body))
        bracketed += "started_s" in row and "completed_s" in row
    if n:
        found = True
        print(path.relative_to(root), "sha256", hashlib.sha256(path.read_bytes()).hexdigest(),
              "status rows", n, "count pairs", paired, "host brackets", bracketed,
              "full status fields", sorted(covered))
if not found:
    print("No usable saved status rows found")
PY
else
  printf 'v13 evidence directory unavailable\n'
fi
```

Pass forward the package/graph inventory, current TF authorities and
visible frame names, and status telemetry coverage. Record missing
snapshot time, count continuity across resets, and any unverified
physical scale explicitly. Step 75.2 ends at this evidence report.

## Step 75.2 closure and Step 75.3 owner decision (2026-11-27)

**FACT — operator-reported Pi preflight.** Jazzy, ROS_DOMAIN_ID=0, detached perception checkout 35e103d700a8d764241f08c9eb770dd51b8983dc. Sourced LD19 diagnostic overlay and /opt/ros/jazzy. sie_ros2, ldlidar_stl_ros2, tf2_ros, nav_msgs and robot_state_publisher visible; robot_state_publisher Debian version 3.3.4-1noble.20261106.031427. SLAM Toolbox, Nav2 bringup/messages/planner/controller/costmap/collision monitor and robot_localization not visible in sourced overlays; queried SLAM Toolbox and Nav2 Debian packages not present. Sole visible node /siee_ld19, one reliable volatile publisher on /sie/lidar/scan_raw, LaserScan header frame ld19_sensor. /odom, /tf, /tf_static, /map, /robot_description and /cmd_vel not visible in this graph. No installation or navigation launch performed.

**FACT — operator-reported saved telemetry audit (75.2a/b).** Evidence directory /home/elwis/.local/state/sie/evidence/v13_right8_20261123_205406 contains events.jsonl (26587 bytes), fault_diagnostics.json, initial_status.json, turn_terminal_status.json and final_status.json. Initial schema-specific JSONL query found no matching rows; subsequent inspection found 34 events (17 request and 17 response rows), with host_time and response data. Raw right/left pairs: READY 0/12; forward BRAKING -2/+2 then -3/+4; PAUSED -3/+4; right turn STARTING +1/0; terminal +27/+25. Forward physical sign convention from audited firmware is right=-raw, left=raw. Command-local resets prevent continuous odometry; no firmware encoder snapshot timestamp established. Host event timestamps are not firmware sample timestamps. No new physical trial or independent primary file inspection. V13 fault remains BOUNDED_DISTANCE_LIMIT / ENCODER_LIMIT_REACHED, final PWM 0/0; brake request 15/13, final 27/25, targets 21/21, limits 22/22. Do not infer loaded odometry accuracy from this trial.

**DECISION — OWNER_APPROVED.** Step 75.2 closes as `NAVIGATION_PREFLIGHT_COMPLETE_ODOMETRY_IMPLEMENTATION_REQUIRED`. Start Step 75.3 Continuous Wheel Odometry. Preserve the existing motor-control and command-local counter semantics. Add an independent boot-scoped signed cumulative encoder telemetry path; calculate navigation pose on Pi, not ESP32. Physical forward-positive signs must be independent of command direction. Proposed fields: boot_session_id, sample_sequence, sample_monotonic_us, right_total_signed_ticks, left_total_signed_ticks, controller_state, fault_latched. Use a coherent count-pair/time snapshot; explicit version, reset/overflow semantics and fault provenance. Avoid changes to braking, actuator logic, limits, and safety. Qualify ISR/critical-section overhead; do not assert timing neutrality without evidence.

**NEXT — Step 75.3a, software implementation only.** Inspect v13 firmware and existing UART framing, compact/full status compatibility, ISR synchronization, and boot identity. Preserve v13 unchanged; create a separately versioned derivative with minimal read-only odometry telemetry, preferably opt-in. Test signed increments/decrements, command-local resets without cumulative reset, idle/coast pulses, reboot identity, sequence/time monotonicity, rollover or explicit invalidation, coherent snapshots, CRC/framing and existing motion/safety regressions. Compile if toolchain available; report unrun checks honestly. No flash/reset, hardware commands, motor operation, fault clearing, or authorization changes. No invented sample rates or validated wheel scale. Document deployment and motor-off validation plan, not execution. Subsequent steps: 75.3b telemetry qualification; 75.3c ROS Odometry adapter and one TF authority; 75.3d independent physical validation under separate approval. Frame/footprint qualification, camera base-relative target and SLAM/Nav2 remain open. Step 74 stays closed; no perception/calibration repetition without new defect evidence. PR #13 untouched.

## Step 75.3a — Continuous wheel encoder telemetry software

**FACT.** Candidate `v4_2_uart_shadow_v15_cumulative_encoder_telemetry`
adds the read-only `WHEEL_ENCODERS_V1` exchange and an offline host validator.
A coherent count pair and ESP32 sample time use lock-free, revision-checked
publication from the existing GPIO callbacks. The v13 directory, motion
runners, and admission boundaries are unchanged.
[Protocol, firmware audit, and verification](../diagnostics/wheel_encoder_telemetry_v1.md)

**PROCEDURE — Step 75.3b.** Start with physical verification that motor power is
disconnected and SHA-256 verification of archived v13 fault evidence.
Any flash or reboot is a separately authorized action. Qualify the candidate
using stationary reads and manual rotations with motor power off before
considering an odometry adapter. The v13 braking fault remains open.
[Motor-off qualification plan](../diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-plan)

## Step 75.3b — Motor-off wheel encoder telemetry qualified

**DECISION — OWNER_CONFIRMED.**
`WHEEL_ENCODER_TELEMETRY_QUALIFIED_MOTOR_OFF`. Step 75.3b is closed.

**FACT — operator-reported qualification.** v15 was deployed and checked on
UART2 with physical traction power disconnected and v13 evidence preserved.
Stationary and boot-boundary trials passed. The successful manual run
passed all four polarity and independent-wheel checks. The two earlier
manual trials remain FAIL because telemetry recorded a wheel-count change
in each stationary phase. The operator confirmed premature wheel movement
or contact separately. Across the five completed trials, 2,374 of 2,376
decoded samples were accepted. The authorized reset produced a new
`REBOOT_BASELINE` at sequence 1 and offline replay of old-boot evidence
returned `RETIRED_BOOT`.
[Detailed results, sequence ranges, and private evidence index](../diagnostics/wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure)

**OPEN.** The earlier unexpected boot ID change is unresolved. The v13
braking defect and loaded wheel scale and odometry validation remain open.
Step 75.3c is the ROS odometry adapter and TF authority stage in the existing
plan. This closure adds no implementation or execution authorization.

## Step 75.3c — ROS 2 wheel odometry software

**DECISION — OWNER_APPROVED.** Implement a standalone ROS 2 wheel odometry
adapter and one configurable `odom → base_link` authority. Both physical
wheel diameters were measured at 0.068 m. The kinematic model separately
uses provisional effective diameters 0.0646 m right and 0.0652 m left,
205/206 counts per revolution and 0.290 m track width. No firmware constants
or calibration artifacts changed.

**FACT.** The software uses the v15 codec and production boot continuity
validator. Unavailable intervals preserve the prior pose with an explicit
discontinuity. Accepted odometry and TF share the ROS receipt stamp.
UART ownership and navigation admission remain separate from the
actuator path. [Implementation and software verification](../diagnostics/wheel_odometry_v1.md)

## Step 75.3c motor-off ROS wheel odometry qualified

**DECISION — OWNER_APPROVED INTEGRATION, 2026-11-27.** Step 75.3c closes as
`ROS_WHEEL_ODOMETRY_MOTOR_OFF_QUALIFIED`. The implementation commit is
`e9820ad66442b9f5539b6a8f14b768d2447797ae`.

**FACT — operator-reported Step 75.3c.1 integration.** The initial attempt
remains `BLOCKED` after a UART STATUS timeout before adapter launch. UART
recovered and the retry passed using the verified existing deployment on
Pi 5 with ROS 2 Jazzy and ESP32 boot `5144699EFD0B1E9B`. The initial
timeout and the boot change from `E41B90553131A237` have unverified physical
causes. The 32-second retry included 290 matching steady-state odometry/TF
pairs with stable stationary counts, zero pose and twist extrema, and about
9.09 Hz output. The adapter shut down cleanly and released UART. The operator
reported that all 14 retry evidence file checksums passed.
[Both attempts, timing, and evidence provenance](../diagnostics/wheel_odometry_v1.md#step-753c-motor-off-integration-closure)

**OPEN.** Physical odometry accuracy and powered-motion telemetry
performance remain unqualified. Effective wheel scales and track width
remain provisional. Navigation admission remains false. The earlier
unexplained ESP32 boot ID change and the v13 braking defect remain open.

## Step 75.3d practical validation approved

**DECISION — `OWNER_APPROVED`, 2026-11-27.** Apply the task-sufficient
accuracy principle to twelve motor-off manual floor trials. Use a tape
measure and floor marks for straight travel and visual alignment against
perpendicular floor lines for turns. Preserve approximate measurement
provenance, identify unsupported comparisons, and keep the existing
odometry parameters and telemetry continuity checks.
[Canonical principle](../../PROJECT_CONTEXT.md#task-sufficient-accuracy-over-component-level-precision)

**DECISION — OWNER_CONFIRMED, 2026-11-28.** Close Step 75.3d as
`PRACTICAL_ODOMETRY_VALIDATION_COMPLETE_WITH_LIMITATIONS`. The original
strict pilot retains `INCONCLUSIVE`. The completed twelve-trial run
retains `FAIL`. The offline collector fix reconciled 10,043 triplets,
and independent replay recovered the original twelve poses and all 24
endpoints. The three backward trials exceeded the practical
longitudinal target. The operator confirmed physical deviation. The
probable rear swivel caster contribution remains a hypothesis.
Powered-motion accuracy and backward-motion limits remain open.
Navigation admission stays off.
[Step 75.3d closure and evidence](../diagnostics/wheel_odometry_v1.md#step-753d-practical-odometry-closure)

## Step 75.4 Robot Geometry and Footprint

**DECISION — architecture application, 2026-11-28.** Treat the body datum,
footprint and installed sensor geometry as evidence about this cart. Use
the existing frame and capability boundaries when assessing what its
hardware supports for the MVP.
[Hardware Independence and Capability-Aware Adaptation](../../PROJECT_CONTEXT.md#hardware-independence-and-capability-aware-adaptation)

**FACT — operator survey, 2026-11-28.** The drive-wheel axle midpoint is
0.035 m above the floor. The wheel-inclusive physical envelope extends
0.034 m forward, 0.2645 m rearward and 0.160 m to either side of this
datum, giving 0.2985 × 0.320 m. The earlier chassis-front measurement
was 0.0255 m. Width was measured at the outermost drive-wheel edges.
The LD19 scan plane is horizontal and 0.222 m above the floor. The
operator's correction places the scan centre 25 mm behind the axle.
The candidate `base_link → ld19_sensor` transform is [−0.025, 0.000,
0.187] m with nominal zero RPY. The 2026-11-25 orientation evidence is
retained for the same mount and driver configuration.

**PROPOSAL — diagnostic frame ownership.** The existing wheel adapter owns
`odom → base_link` when its TF output is enabled. The XY kinematics and
Z = 0 output are compatible with an axle-centred `base_link` when
`odom` is defined at initial axle height. One separate static publisher
owns the candidate LD19 edge in an isolated test graph. The historical
provisional transform remains available in its existing optional launch
and is excluded from that test graph.

**FACT — coverage limit.** The operator reports that photographs show
the installed equipment and rear caster within the candidate. The full
caster swivel envelope was visually assessed and has no independent
measurement.

**DECISION — 2026-11-28.** Step 75.4 closes as
`ROBOT_GEOMETRY_AND_FOOTPRINT_MOTOR_OFF_QUALIFIED`. Both Pi trials passed
isolated static TF and retain their original `BLOCKED` results. The
first had no active LD19 publisher, and the second was blocked by a
parameter read timeout. The reported launch arguments of the running
driver match the historical orientation baseline. The operator confirmed
unchanged hardware, mount, and driver implementation. The observed topic,
frame, and scan span support reusing the qualitative orientation evidence
for this configuration. The parameter-service timeout remains unexplained.
[Profile, provenance, and qualification limits](../diagnostics/robot_geometry_footprint_v1.md#pi-qualification-evidence)

## Step 75.5 SLAM Toolbox integration

**PROPOSAL — minimum motor-off integration.** Use the qualified cart
geometry for the diagnostic mapping setup. Keep navigation admission
false, powered motion disabled, and existing safety boundaries in force.
The v13 braking defect and backward odometry limitations remain open.

1. **Preflight.** Inventory the Pi's Jazzy package and installed SLAM
   Toolbox version, for example with `ros2 pkg prefix slam_toolbox` and
   `dpkg-query -W ros-jazzy-slam-toolbox`. The package was absent in the
   Step 75.2 survey. Verify current availability and launch arguments
   before proposing dependency changes. Inventory scan QoS, clocks and
   TF publishers in the intended diagnostic graph.
2. **Configure one mapper.** Prepare a separate opt-in async mapping
   profile from the installed Jazzy defaults. Set `scan_topic` to
   `/sie/lidar/scan_raw`, `base_frame` to `base_link`, `odom_frame` to
   `odom`, and `map_frame` to `map`. Use `online_async_launch.py`
   with `slam_params_file` and an explicit `use_sim_time` consistent
   across the diagnostic graph. The launch's default simulation clock
   needs an explicit `false` for live host-clock scans.
   [Jazzy launch](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/launch/online_async_launch.py) ·
   [Jazzy mapping configuration](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_async.yaml)
3. **Verify frame ownership at scan time.** Keep one wheel odometry
   authority for `odom → base_link`, one qualified static publisher
   for `base_link → ld19_sensor`, and SLAM Toolbox as the only
   `map → odom` authority. Exclude the historical provisional LD19 TF
   from this graph. In replay, exclude recorded map transforms and any
   duplicate child-frame authority. Verify `odom → ld19_sensor` at
   each selected LaserScan header timestamp and report lookup misses
   and dropped scans. Preserve header provenance and keep physical
   LD19 acquisition time unknown.
4. **Check an isolated map.** Begin with an existing usable recording
   or synthetic scan and odometry fixtures. Confirm the mapper
   reaches active state, consumes valid scans, publishes one occupancy
   grid on `/map` with frame `map`, and broadcasts the sole
   `map → odom` edge. Record the package version, profile, source
   inputs, TF inventory, and map or pose-graph output. Check refusal
   or nonproduction of a map with missing TF. A separately authorized
   stationary motor-off Pi smoke test can check the live input chain.
   Mapping accuracy and navigation authorization require their own
   evidence.
   [Jazzy interfaces and pose-graph API](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/README.md#api)

### Step 75.5a isolated mapper

**DECISION — 2026-11-28.** Close as
`SLAM_TOOLBOX_SYNTHETIC_INTEGRATION_QUALIFIED`. The operator-reported
Jazzy retry produced maps and scan-stamped poses with synthetic inputs,
verified input TF at 64/64 scan stamps and attributed all three edges
to one message-level GID each. The 15 full-chain misses preceded the
first attributed mapper transform. Withheld wheel TF produced no map
or mapper poses. Preserve the original trial dispositions and keep
navigation admission and powered motion disabled.
[Step 75.5a evidence and applicability](../diagnostics/slam_toolbox_step75_5a_jazzy_attribution.md#pi-synthetic-qualification-closure)

### Step 75.5b stationary live motor-off SLAM

**DECISION — 2026-11-28.** Close as
`SLAM_TOOLBOX_LIVE_STATIONARY_MOTOR_OFF_QUALIFIED` from the operator-reported
Pi Jazzy trial with SLAM Toolbox 2.8.5. The stationary run resolved input
TF for 297/297 scan stamps and the map chain for 287/297. All ten
missing map-chain lookups preceded the first attributed map transform.
Six maps and one scan-stamped pose were observed. Nine queue-full log
events remain distinct from TF misses. All three edges were attributed
to single publisher GIDs, lifecycle shutdown was clean, and UART was
released. The first live discovery run retains its original `FAIL`.
[Step 75.5b evidence and limits](../diagnostics/slam_toolbox_step75_5a.md#step-755b-stationary-motor-off-qualification)

### Step 75.5c manual motion mapping

**DECISION — 2026-11-28.** Close as
`SLAM_TOOLBOX_LIVE_MANUAL_MAPPING_QUALIFIED` for one manually moved
indoor route. The operator reported approximately 2.5 m forward and an
approximately 90° left turn with small translation. The run passed with
1435/1435 input TF lookups, 1113/1113 full chains during movement, map
coverage increasing by approximately 6.51 m², one authority per edge,
and clean shutdown and UART release. All 30 individual checksums passed
in the operator's strict verification output. Absolute accuracy remains
unverified. Retain all original failure evidence.
[Step 75.5c evidence and limits](../diagnostics/slam_toolbox_step75_5c_manual.md#step-755c-manual-mapping-qualification)

### Step 75.6 Nav2 integration preparation

**DECISION — Step 75.6a, 2026-11-28.** Close as
`NAV2_PLANNER_DEPENDENCIES_QUALIFIED`. The operator reported Jazzy arm64
Nav2 1.3.14 and SLAM Toolbox `2.8.5-1noble.20261106.034518`, Planner
Server and Costmap 2D executables, and the ComputePathToPose interface.

**DECISION — Step 75.6b, 2026-11-28.** Close as
`NAV2_RECORDED_MAP_GLOBAL_PLANNING_QUALIFIED`. The Pi Jazzy/Nav2 1.3.14
run reproduced the 1.265 m swept-footprint-clear route and rejected
occupied, unknown and out-of-bounds goals. The operator's strict
checksum output covers the manifest and all 15 entries. The fixture
transforms constrain the result to offline recorded-map planning.

**FACT / NEXT — Step 75.6c.** The first Pi trial stopped with an empty
LD19 publisher lookup in the observer after the launcher received a scan.
The next trial reached the live map and refused occupied footprint cells
and incomplete native TF coverage. Both stationary LD19 captures passed
manifest verification. The provisional filter retains ambiguous returns
and one footprint cell remains occupied in local raster replay. The
next trial uses a separate filtered topic, stationary with traction
power disconnected, and retains the established native TF drain and
receipt checks. Review the resulting map before considering movement.
[Filtered stationary integration](../diagnostics/ld19_self_body_step75_6c.md#stationary-filtered-integration)
Local costmap diagnostics remain a later stage.

Nav2 remains a replaceable capability. The World State Manager remains
the sole writer of accepted spatial facts. Apply existing SIE decision
governance and execution authorization before any future operational
use. Navigation admission and powered motion remain disabled. The v13
braking defect remains open.
[Step 75.6 architecture, dependencies and acceptance criteria](../diagnostics/nav2_motor_off_preparation_20261128.md) ·
[Recorded-map qualification](../diagnostics/nav2_recorded_map_step75_6b.md#raspberry-pi-qualification) ·
[Live planning and operator procedure](../diagnostics/nav2_live_global_planning_step75_6c.md)

## Session close — 2026-11-29: Step 75.6c self-body and TF evidence

**FACT — last independently verified implementation baseline:** `8cdac4ee2e81d5acbc475c21d201f80d1dd5926b`, branch `codex/siee-three-sensor-spatial-association-v1-20261126`. PR #13 remains open draft, unmerged, head bdb29621d698d8e3192ef5fc6c0eeff59f6e2c97. Pi detached baseline 2a00bd80348e8d10d4577e886f354d30e24057c1. This handoff is a documentation-only update. No v2 implementation or further hardware run was confirmed before session close.

**FACT — retained data:** captures A and B, 60 scans each, at `/home/elwis/.local/state/sie/evidence/step75_6c_self_body.flNMWy` and `step75_6c_self_body.DNqVmX` under the same evidence root; laptop copies under ~/siee_evidence/. Both manifests verified in Codex report. Near-return medians 222 and 219 mm. Candidate v1 suppression counts 170/198; retained 277/217 ambiguous candidates, all 39 A out-of-footprint candidates and all 34 B nominal-sector returns above 1 m. Offline Karto 2.10.0 fixed-pose raster remained 48 free, one occupied with or without v1. See [self-body diagnostic](../diagnostics/ld19_self_body_step75_6c.md).

**FACT — live v1 trial, operator terminal and strict checksum output:** evidence C `/home/elwis/.local/state/sie/evidence/step75_6c_1su1xz0i`, deployment `/home/elwis/.local/state/sie/deployments/step75_5b_self-body-filter.tPpnot`. All 33 listed files verified by operator. Diagnostic source SHA256 044c6c6aca60abe944e46c876bb51925e571eb376e69ccda4c15e793bb026d99. Boot 7A7CCC47B809524B, Jazzy domain 196, SLAM Toolbox 2.8.5, laser_geometry 2.7.2. Installed consumer fixture PASS: masked NaN produces no Karto ray trace, laser projection preserves valid indices. 309 filtered scans, 1085 provisional suppressions, 846 ambiguous no nominal intersection, 181 farther/uncertain, 33 nearer/uncertain. Raw topic preserved; mapper on /sie/lidar/scan_environment. 296/296 input TF, 271 full map chains, 25 before first map TF, 10 queue-full log events (not an exact dropped-scan count), six maps, one matched mapper pose. Clean producer shutdown, native drain, UART released. Physical LD19 acquisition time UNKNOWN.

**DECISION — scoped TF receipt qualification.** Live evidence confirms 1689 parsed receipts = footer count, no journal error, observer/native distinct stamps 1/1 static, 248/248 map→odom, 290/290 odom→base_link, zero missing, native-only or unattributed stamps. Accept corrected TF drain/reconciliation for this run; do not reopen without new failure. Historical failure root cause remains unknown.

**FACT — overall live v1 result FAIL:** sole refusal SELF_BODY_FILTERED_FOOTPRINT_REMAINS_BLOCKED. Final map pose [0,0,0], resolution 0.05000000074505806 m, origin [-1.9727513000854147,-3.7611579798753154]. Footprint 47 free, one unknown [34,74] center [-0.2477512743809116,-0.03615792436848997], one occupied [35,75] center [-0.19775127363585354,0.013842076376568091]. Different sessions/maps cannot establish a causal reduction from earlier three occupied cells. No planner or actuator enabled.

**FACT — discretization diagnostic:** operator read installed /opt/ros/jazzy/include/karto_sdk/Karto.h lines 4421–4436 (WorldToGrid uses math::Round), 4722–4727 (delegation), 6210–6226 (ray tracing and hit counting). Nominal stationary projection of all 309 scans with ROS floor finds zero direct endpoint hits in both cells. Karto rounding reproduces 1272 hits in [35,75], 839 suppressed, 400 retained no nominal intersection, 33 retained nearer/uncertain, retained hits in 291/309 scans. Range 218–223 mm, median 221 mm; azimuth 176.414348–181.077851 deg. Unknown cell has zero direct endpoints under both models. This supports the discretization explanation and persistent near-return hypothesis; not exact reconstruction of corrected scan poses or proof of individual membership. Do not change ROS grid semantics or Karto. Unknown is not free.

**NEXT — v2 offline only, proposed to Codex at session close (implementation unconfirmed).** Retrieve C read-only if necessary, verify manifest, preserve A/B/C (429 scans total). Combine nominal geometry and narrow empirically supported near-return signature in versioned diagnostic filter; test against real/nearer obstacles, ambiguous, distant and out-of-footprint returns. Keep raw observations, indices, timestamps, reason codes and digest provenance. Replay raw/v1/v2 through Karto with correct discretization, report pass/hit counts, ray traversal and occupancy; distinguish fixed-pose replay from live corrected poses. Investigate unknown cell independently; no artificial clearing, no threshold widening merely to pass footprint. If evidence insufficient, propose an independent observation strategy. Use installed consumer semantics; preserve NaN as no evidence. No further physical tests today. Do not run hardware automatically. Publish implementation only after offline checks and return one justified operator command. Automatic read-only STATUS obtains/pins boot, no manual BOOT_ID or MOTOR-OFF prompt in motor-off diagnostic commands; physical traction disconnect remains required and cannot be verified by STATUS alone.

**OPEN / constraints:** Step 75.6c live global planning not qualified, v2 not implemented/verified at this checkpoint, unknown-cell observation unresolved, v13 braking defect open, navigation_admitted=false, powered_motion_authorized=false. Preserve geometry, calibration, firmware, odometry, PR #13 and all failed evidence. Step 75.6d local costmap and 75.6e controller recorder-only remain subsequent stages. Respect Task-Sufficient Accuracy, Hardware Independence, World State Manager sole writer, Data Contracts and Evidence Graph. GitHub is authoritative; Google Drive synchronization remains pending/unverified. Before continuing, check actual local and remote HEAD (including documentation-only updates), read PROJECT_CONTEXT.md, AI_CONTEXT.md, AGENTS.md, README.md and WORKING_BASELINE.md, and reconcile any newer Codex work. Operator executes commands, Codex edits/tests on laptop, ChatGPT independently reviews published source and evidence. No automatic hardware startup.

### Step 75.6c — recovered C and v2 offline checkpoint, 2026-11-29

**FACT.** A/B/C verified locally against 8/8, 8/8 and 33/33 manifest
entries. All 429 scans were replayed offline. C's 309 archived v1
decision records matched. V1 removed 170 / 198 / 1,085 beams from A / B /
C respectively. V2 retains all beams across the three datasets,
including 39 A out-of-footprint candidates, 34 B nominal-sector returns
beyond 1 m and the ambiguous overlap controls.

**FACT.** Fixed-pose Karto 2.8.5 replay of C retained 1,272 / 433 / 1,272
direct hits in occupied cell `[35,75]` for RAW / V1 / V2. The
independent raster of unknown cell `[34,74]` counted 488 visits across
all C scans, but only two visits and zero hits in the single scan with a
matched mapper pose. Two passes leave the cell unknown under the
recorded parameters. The full integrated scan set and corrected poses
are unavailable. Insufficient integrated ray coverage remains the
supported explanation to test. The original live v1 trial remains
`FAIL`; its TF receipt qualification is unchanged.

**DECISION.** V2 is a versioned offline classifier. No ambiguous beam
is suppressed. Offline preservation passed; independent self-body
attribution and live global planning remain inconclusive. The next
step requires separate authorization for a motor-off control recording
with an independently measured external target, mapper scan membership
and corrected pose evidence. There is no v2 live launcher. Keep
`navigation_admitted=false` and `powered_motion_authorized=false`.
The v13 braking defect remains open.
[Diagnostic and next observation](../diagnostics/ld19_self_body_step75_6c.md#v2-offline-classification-and-replay)
· [Replay report](../diagnostics/ld19_self_body_v2_replay.json)

### Step 75.6c.3 — independent attribution experiment prepared

**DECISION.** Use one stationary raw-scan A/B/A2 control with a target
outside the column's volume and a surveyed right-rear sightline through
the physical C unknown-cell region. Preserve uncertainty at the sampling
edge. The diagnostic exports actual SLAM Toolbox accepted scan IDs and
corrected poses and reconciles their native ray counts on the new map.
Physical execution awaits authorization. V2 suppression, navigation
admission and powered motion remain disabled.
[Operator protocol and acceptance](../diagnostics/ld19_independent_attribution_step75_6c_3.md)

### 2026-11-30 — LD19 mechanical mount revision v2

**DECISION.** The owner redesigned the LD19 mount. Suspend the previous
Step 75.6c.3 independent target trial. Keep all captured evidence and
historical qualifications. The candidate is `[-0.225, 0, 0.430]` m
in the axle frame with nominal zero RPY. The higher 0.465 m scan
plane limits low-obstacle visibility. The previous LD19 TF and
camera–LD19 extrinsics are incompatible with the revised assembly.
Keep camera-only calibration, the axle datum and footprint polygon.

**NEXT.** Independently review and authorize the isolated stationary v2
survey, raw scan and candidate TF test. Verify the measured envelope,
cardinal orientation and complete sampled azimuth coverage. Assess
mapper integration and UNKNOWN cells separately after the v2 raw
evidence review. Navigation admission and powered motion remain false.
[LD19 mount v2 runbook and acceptance](../diagnostics/robot_geometry_footprint_v2.md)

**FACT / DECISION — operator equipment.** The reported mount survey
and 35 mm axle height were reconfirmed. Use the prepared 400 × 1000 mm
matte target and marked 12 sectors in the isolated test. The water
level supplies separate qualitative alignment evidence. Preserve
unknown survey precision. The tall target supports raw angular
coverage and orientation only. The launcher accepts terminal
cancellation before startup and retains partial evidence if cancelled
during capture.

**FACT / DECISION — practical v2 follow-up.** The operator reported 40
target-free scans, zero near returns or persistent reflections, and
both ports released in `step75_ld19_mount_v2.hGdH5e`. Preserve the
original timeout-only `BLOCKED` result and reuse that baseline.
The completed operator-controlled sweep was visually accepted across
all 72 five-degree sectors. The checked laptop copy has 706 scans,
321,469 valid endpoints and zero endpoints at or within 0.45 m.
All 18 checksums passed. The launcher and static publisher exited 0,
the ROS graph was empty and both serial devices were released.
[Practical v2 operator command](../diagnostics/robot_geometry_footprint_v2.md#practical-mvp-raw-sweep)

**FACT — v2 mapping, operator report.** The isolated v2 mapping mode reused
the Step 75.5 pipeline with raw LD19, its v2 static TF and continuous wheel
odometry. The motor-off mapping run passed and saved the final occupancy
grid and scan-time evidence.
[V2 mapping operator command](../diagnostics/robot_geometry_footprint_v2.md#isolated-motor-off-mapping)

**FACT / DECISION — Step 75.6c recorded Mount v2 map.** The operator
reported PASS for mapping run `step75_ld19_mount_v2_map_e5ggsg8p`.
The final map copy was verified. Reuse the recorded map, its actual
final stationary robot pose and the unchanged footprint in the existing
offline Nav2 planner. Preserve UNKNOWN and require the independent
swept-footprint check. The planning command starts no sensors,
controllers or actuators.
[Mount v2 recorded-map planning](../diagnostics/robot_geometry_footprint_v2.md#recorded-map-nav2-planning)

### Step 75.6c closure and Step 75.6d preparation, 2026-11-30

**FACT — operator report.** Recorded-map planning passed in
`/home/elwis/.local/state/sie/evidence/step75_6c_v2_recorded_ce64lkr7`.
All 35 mapping evidence checksums passed. The actual final pose was
recovered at the exact map timestamp and global costmap ingestion was
verified. NavFn took 549526 ns for the 1.014219517 m path. Swept-footprint
collision was null and both serial devices were released.

**FACT — Step 75.6d original live result.** Preserve the original FAIL
in `step75_6d_local_costmap_0uslxv__`. All 32 copied evidence files
matched the manifest. The standalone costmap required SIGKILL after
lifecycle FINALIZED. The frontal surface consistent with the board was
visible at baseline. Its nine cells cleared after removal and do not
overlap the 16 original free → lethal cells.

**NEXT.** Verify the detached costmap callback group and executor on
Jazzy with the synthetic shutdown mode. Workstation coverage verified
first-signal exit 0 and an empty graph. The physical run remains
archived. Navigation admission and powered motion remain disabled.
[Evidence review and synthetic operator command](../diagnostics/nav2_local_costmap_step75_6d.md#shutdown-correction-and-synthetic-jazzy-test)

---

## 2026-11-30 — Apartment exploration MVP continuation checkpoint

**DECISION — owner, 2026-11-30.** The first full mobile MVP mission is autonomous exploration of the operator's entire apartment and construction of a unified map of all accessible rooms. A fixed 1–2 m demonstration route is rejected as the mission objective; route length is determined by the reachable goal and environment. The robot must select subsequent exploration goals without manually supplied intermediate coordinates, update the map while moving, and stop with the saved map and explicit reporting of inaccessible/unexplored regions when no reachable exploration goals remain. Do not equate that stopping condition with proof that closed rooms or occluded areas were mapped. Retain supervised authorization, conservative speed, verified stopping and physical traction cutoff. The detailed exploration algorithm is not yet frozen: frontier-based goal candidates are a proposal, not an accepted new contract. Decision Engine uses admitted World State only; retain existing Data Contracts, Evidence Graph, capability roles and safety boundaries. No new runtime admissions follow from this documentation change.

**FACT — operator reports and published source reviewed in chat.** The 2026-11-30 LD19 Mount v2 practical sweep passed (40 baseline scans, zero near returns; 706 sweep scans, 321469 valid endpoints, zero returns at or within 0.45 m; all 18 sweep evidence checksums and shutdown verified by Codex report). New nominal static transform base_link → ld19_sensor [-0.225, 0, 0.430] m, zero RPY; window height 0.465 m above floor. The old self-body filter remains disabled. Camera intrinsics, stereo and AR0234↔OV9281 calibration are unchanged; old camera–LiDAR extrinsics are incompatible with the new mount. Low obstacles below the scan plane are not guaranteed detectable; establish task-sufficient coverage and safe response before powered exploration, including Vision Core where appropriate.

**FACT — Step 75.5 mapping, motor-off PASS.** Source implementation `862928afe620d1e419b5feadea082793c864b801`; evidence `/home/elwis/.local/state/sie/evidence/step75_ld19_mount_v2_map_e5ggsg8p`, deployment `step75_5b_ld19-mount-v2-map.6pFi0C`. 2574/2574 input TF available, 1830/1830 full TF chains during manual route, two startup misses before first map TF, 52 map messages, 78 queue-full log events (not a count of lost scans). Final grid 206×105 at 0.05 m, 7148 free, 722 occupied, 13760 UNKNOWN; 7870 known cells, from 2264 initial. Map SHA256 `beb80c7ca6626696a774f7b29d3364d0d8374bd773e54f05ce512ae608e29f3a`; mapping manifest SHA256 `1dc93b369f11d021eb6a50ebbf1d967211307d6c6e76fdb1f21c9ebb4822a1ce`, 35 entries verified by the later planning run. This is a partial apartment map, not completion of the new mission.

**FACT — Step 75.6c recorded-map planning PASS.** Diagnostic commit `70e95ca85d5177e54caff5f55e30446ac7a74ad1`; evidence `/home/elwis/.local/state/sie/evidence/step75_6c_v2_recorded_ce64lkr7`. Fixed map_tf JSON integer 1 vs boolean true mismatch without weakening pose checks. Final actual pose in map [0.3738681240, 0.6648611478, 2.6619588872 rad] at exact grid stamp 1796052974940709717. NavFn 1.3.14 returned a 1.014219517 m route in 549526 ns to [-0.0875861732, -0.2223028346, -2.0504300932 rad]; costmap ingestion verified, swept footprint collision null, UNKNOWN and occupied blocked, no padding/inflation in this recorded-map diagnostic. Both serial ports released, graph empty. Offline planning only; not a powered drive result.

**FACT — Step 75.6d live functional result, overall FAIL.** Published source `4c7a0cfbf3fe16f5ea77025b28878a2f71a5fd67`. Evidence `/home/elwis/.local/state/sie/evidence/step75_6d_local_costmap_0uslxv__`, deployment `/home/elwis/.local/state/sie/deployments/step75_5b_local-costmap-v2.msCWTf`. Standalone Jazzy/Nav2 1.3.14 rolling costmap 4×4 m, 0.05 m, 5 Hz, odom frame, LD19 raw, existing footprint, read-only wheel odometry; no velocity publisher. 772 scans, 771 input TF AVAILABLE, 1 UNRESOLVED. 16 previously free cells became lethal, 11 returned to free, 5 remained lethal; board-specific attribution is not established by these aggregate counts. Baseline/placed/removed counts (FREE, LETHAL, UNKNOWN): (4419,177,1804), (4560,214,1626), (4969,220,1211). All five lifecycle transitions succeeded through FINALIZED. Costmap process required SIGINT → SIGTERM → SIGKILL, exit -9; refusal CHILD_SHUTDOWN_NOT_CLEAN, launcher exit 1. LD19 exit 0; final graph EMPTY and both serial devices released (operator pasted logs). Last log: “Destroying bond (local_costmap) to lifecycle manager.” The root cause is not proven. Earlier Lyrical 1.5.2 fixture also failed process teardown (segfault), not necessarily the same cause. Preserve overall FAIL, functional evidence, raw logs and snapshots without overwriting. The underlying private files have not been independently reviewed by ChatGPT; Codex requested an interactive copy because unattended SSH was refused, and the laptop copy was not confirmed before the Codex usage limit. No shutdown fix commit was published at this checkpoint.

**OPEN / NEXT — 2026-12-01 continuation.** Reconcile actual laptop/GitHub HEAD and any unfinished Codex edits first; do not overwrite local work. Copy the original 75.6d evidence into a fresh laptop directory if still pending; review actual snapshots and raw scans. Resolve the standalone costmap teardown defect minimally; use a synthetic shutdown regression in target Pi Jazzy without sensor/UART/actuator access, verify normal exit and empty graph. Do not repeat the physical obstacle experiment unless new regression evidence requires it; do not mask SIGKILL or merely extend timeouts. Then Step 75.6e Controller Server recorder-only, executor integration and verified braking/STOP (v13 fault remains open), followed by authorized autonomous exploration with live SLAM and replanning. Preserve camera calibration, geometry, firmware, odometry and draft PR #13. `navigation_admitted=false`, `powered_motion_authorized=false`. No hardware start or admission is authorized by this update. Graphify was not refreshed in this documentation session; no new extraction claimed. Source HEAD before docs: `4c7a0cfbf3fe16f5ea77025b28878a2f71a5fd67`.


**UPDATE — Step 75.6d.** The original evidence is now verified on the
laptop and the teardown correction passed the workstation regression.
The sensor-free Pi Jazzy shutdown test subsequently passed.
[Step 75.6d verification command](../diagnostics/nav2_local_costmap_step75_6d.md#shutdown-correction-and-synthetic-jazzy-test)


### 2026-12-01 — Step 75.6d shutdown closure and Step 75.6e

**FACT — operator report.** The Jazzy synthetic shutdown check passed
on domain 198. All 15 manifest lines reported OK. FINALIZED succeeded,
SIGINT alone exited 0, and the graph was empty. The original physical
FAIL remains archived and board insertion remains unverified.
[Shutdown evidence](../diagnostics/nav2_local_costmap_step75_6d.md#2026-12-01--synthetic-shutdown-defect-closure)

**DECISION — diagnostic scope.** Controller Server is recorder only.
The synthetic differential-drive fixture exercises FollowPath with
changing feedback, cancellation and sensor input loss. The separate
live mode checks stationary real inputs and submits no goals. Keep the
apartment mission, frozen geometry, calibration and odometry, and both
disabled admission flags. [Controller procedure](../diagnostics/nav2_controller_step75_6e.md)


### 2026-12-01 — Step 75.6e closure and Step 76 preparation

**FACT / DECISION.** Step 75.6e is closed within its recorder-only scope.
Operator SHA-256 checks passed for all 18 synthetic and 30 live files.
Live readiness submitted zero goals and recorded one zero command.
Of 43 scans, 35 had available scan-time TF, seven timed out and one
was unresolved. The final live graph was empty and both devices were
released. [Step 75.6e evidence and limits](../diagnostics/nav2_controller_step75_6e.md#2026-12-01--step-756e-closure)

**NEXT.** Exercise the Step 76 mock adapter with stationary v15 feedback.
Keep ownership with the existing read-only wheel process until a single
authorized bidirectional UART owner is reviewed. Bounded turns and PWM
bias cannot provide streamed signed wheel-speed control. The v13
braking defect and below-plane obstacle coverage remain open. No
hardware start, flash or powered motion follows from this update.
[Step 76 command and braking plan](../diagnostics/continuous_motion_step76.md)

### 2026-12-01 — Step 76 mock closure and Step 76.1 candidate

**FACT / DECISION.** Step 76 motor-off mock qualification passed
with 31/31 operator-verified checksums, stationary live encoder
feedback and no refusals. Final graph empty, both serial devices
released. Physical stopping remains unqualified.
[Step 76 evidence](../diagnostics/continuous_motion_step76.md#2026-12-01--step-76-motor-off-mock-qualification-closure)

**NEXT.** Independently review the v16 source, application digest,
exclusive UART owner design and motor-off qualification procedure.
The compiled continuous drive output is inhibited; v15 remains
deployed. The v13 braking fault remains open and no flash or powered
test is authorized by this source checkpoint.
[Step 76.1 runbook](../diagnostics/continuous_wheel_velocity_v16.md)

### 2026-12-01 — Step 76.2 closure and Step 76.3 unified UART

**FACT / DECISION.** Deployed v16 passed the motor-off Step 76.2
qualification on boot `00DA504EF4BA275C` with 24/24 valid consecutive
samples and final STOPPED at epoch 8. The operator verified all three
qualification evidence files. All four source hashes matched the
published Step 76.2 commit, and the seven laptop upload evidence files
verified independently. The v15 recovery image remains available under
its recorded digest. [Step 76.2 evidence](../diagnostics/esp32_v16_motor_off_step76_2.md#step-762-closure)

**NEXT.** Run the isolated Jazzy unified-owner qualification with
stationary encoder feedback and the continuous drive gate inhibited.
The archived Nav2 controller output had no observed wheel reversals;
five targets were outside the v16 tick-rate limit. The UART owner
refuses those requests and requires an explicit rearm for a
direction change after STOP and settling. Physical stopping and the
v13 braking defect remain open. No navigation or powered motion is
admitted. [Step 76.3 procedure](../diagnostics/unified_uart_step76_3.md)

### 2026-12-01 — Disarmed relocation correction

**FACT / DECISION.** After the historical Step 76.2 PASS, manual
relocation exposed the original v16 `MOVEMENT_AFTER_SETTLE` latch.
The v16.1 candidate keeps disarmed Coast telemetry and odometry
continuous. It requires fresh quiet feedback at arm and retains
powered-stop and stall observation after applied drive. The active
Step 76.3 runner no longer assumes the cart pose or wheel totals stay
zero or fixed. Raw LD19 sweeps use no ESP32 UART. The candidate must
be installed manually before the one-command Pi retry, with traction
power disconnected. Original evidence and the v13 braking defect
remain open for their existing review scope.
[Restriction audit and resume procedure](../diagnostics/unified_uart_step76_3.md#pi-procedure)

### 2026-12-01 — Step 76.3 closure and Step 76.4 preparation

**FACT / DECISION.** Step 76.3 Pi motor-off qualification passed
from `d7d5113562aaed2fa4d781f7555b60e590c6fccd`. The operator verified
3/3 manifest entries, 93 accepted commands and 86 odometry publications.
Measured command rates were 13.28–13.73 Hz and encoder rates were
9.43–9.58 Hz. Final STOPPED at epoch 6 and UART released are accepted
within the motor-off scope. The measured rates are sufficient for the
MVP. [Step 76.3 closure](../diagnostics/unified_uart_step76_3.md#step-763-closure)

**NEXT.** Step 76.4 prepares the separately built v16.2 supervised
candidate. The owner scales saturated rates together and takes planned
wheel reversals through Brake, quiet Coast and a new command epoch.
The physical trial records explicit STOP, watchdog stopping and live
odometry for independent review. The original v13 fault remains open.
General navigation and powered motion remain unadmitted.
[Physical-motion procedure](../diagnostics/physical_continuous_motion_step76_4.md)

### 2026-12-01 — Step 76.4 FAIL and loaded-controller correction

**FACT.** The first physical trial produced no observed translation.
The verified UART copy records ten accepted 81/80 ticks/s requests,
then request `000000AF` refused as `CONTINUOUS_GUARD_REFUSED`. The
latched firmware reason was `WHEEL_PROGRESS_MISSING`. The last active
PWM readback was 94/95. The v16.2 controller omitted the established
loaded start and running profile and capped output below the measured
215–225 breakaway range. Preserve the original FAIL and both the
v16.1 and v16.2 images.

**NEXT.** The v16.3 powered candidate reuses the loaded ramp,
asymmetric feed-forward and path-difference correction with the existing
STOP, cutoff procedure and stall/hardware guards. Resume the same
Step 76.4 trial after separately authorized manual upload. The v13
fault, physical stopping and navigation admission remain open.
[Evidence, parameter provenance and resume procedure](../diagnostics/physical_continuous_motion_step76_4.md)

## 2026-12-01 — Step 76.4 consolidated traction continuation

**FACT / CANDIDATE / OPEN.** Step 76.3 closed with 93 accepted commands, 86 odometry publications and three verified evidence files. Both physical Step 76.4 runs remain FAIL. The v16.3 journal confirms `WHEEL_PROGRESS_MISSING` during pivot, not a UART or odometry computation defect. Historical loaded traction knowledge must be reused. The v16.4 patch is available as a ChatGPT artifact, SHA-256 `5dfafd642b8d32d0b708a17c3cff73391acb88bc45cb917a0b73fc79327ba9f6`; it has not been published as executable source or built/flashed on the operator's laptop according to the available record. The owner requests work without Codex, one checkable step at a time. Preserve ARCH-014 NO RESTRICTIONS and essential physical safety. Read the [current handoff](https://github.com/stanisked/SIE/blob/codex/siee-three-sensor-spatial-association-v1-20261126/docs/handoffs/SIEE_STEP76_4_CONTINUOUS_TRACTION_HANDOFF_20261201.md) for evidence, exact recovery workflow and ESP32 app-only upload procedure. This documentation commit does not change any firmware, calibration, geometry, original evidence, Graphify AST or PR #13. Do not repeat closed experiments without regression evidence.
