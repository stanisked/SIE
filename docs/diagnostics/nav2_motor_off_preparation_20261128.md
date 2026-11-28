# Step 75.6 — Nav2 motor-off integration preparation

**PROPOSAL — audit and implementation plan, 2026-11-28.** Start with
isolated planning and costmap diagnostics. Nav2 supplies a replaceable
navigation capability. SIE retains task interpretation, decision,
admissibility validation and execution authorization. Keep traction power
physically disconnected for any separately authorized Pi diagnostic.
Navigation admission remains false, and the v13 braking defect remains open.
[Task-Sufficient Accuracy](../../PROJECT_CONTEXT.md#task-sufficient-accuracy-over-component-level-precision) ·
[Hardware Independence and Capability-Aware Adaptation](../../PROJECT_CONTEXT.md#hardware-independence-and-capability-aware-adaptation)

## Current source audit

**FACT.** Code-only Graphify inspected 112 code files at
`f309d211e6090d0d84904a81c4cfd281c52d345b`. It traced
`NavigationContractNode` to the current recommendation logic and the
odometry node to its message construction and UART polling paths. Direct
inspection of the manifests, launchers, contracts and adapters confirmed
the boundaries below.

| Boundary | Current implementation and consequence |
| --- | --- |
| LD19 scan | The qualified source is `/sie/lidar/scan_raw` with frame `ld19_sensor`. Host conversion/publication stamps retain their provenance; physical acquisition time is unknown. The scan plane leaves obstacles outside that plane unobserved. [LD19 geometry and provenance](robot_geometry_footprint_v1.md#pi-qualification-evidence) |
| Wheel odometry and TF | The read-only adapter publishes `/odom` and computes `odom → base_link`. The verified SLAM graph forwards that edge unchanged from its private TF topic to preserve the standalone publisher guard. The qualified static edge is `base_link → ld19_sensor` at `[-0.025, 0, 0.187]` m, nominal zero RPY. SLAM Toolbox owns `map → odom` and publishes `/map`. Keep the older static LD19 authority outside this graph. [Wheel odometry adapter](../../ros2/sie_ros2/sie_ros2/wheel_odometry_node.py) · [TF ownership and manual evidence](slam_toolbox_step75_5c_manual.md#step-755c-manual-mapping-qualification) |
| Physical footprint | Use the surveyed axle-centred polygon `[[0.034, 0.160], [-0.2645, 0.160], [-0.2645, -0.160], [0.034, -0.160]]` m. The 0.2985 × 0.320 m envelope includes the drive wheels. Full caster swivel coverage is visually assessed. Keep safety padding and inflation separate from the physical dimensions. [Geometry profile](../../ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json) |
| SIE ROS integration | The manifest declares ROS transport and geometry dependencies, with no Nav2 runtime dependency or tracked Nav2 bringup. `NavigationContractNode` publishes recommendations from validated perception Measurements. Its `STOP`, `TURN_REOBSERVE` and `FORWARD_REOBSERVE` outputs carry `execution_authorized=false`. This path supplies neither a Nav2 goal nor a World State-based Decision Engine loop. [Manifest](../../ros2/sie_ros2/package.xml) · [Recommendation node](../../ros2/sie_ros2/sie_ros2/navigation_node.py) · [ROS contracts](../../ros2/sie_ros2/sie_ros2/contracts.py) |
| SIE core and execution | The World State updater, Decision Engine, canonical decision/action modules and evidence graph implementation are scaffolds. The existing supervised motion launch has a separately gated bounded-forward route. There is no qualified Nav2 velocity-to-traction interface. Use separate motor-off bringup with the existing read-only wheel adapter and omit the supervised launch, executor and any command bridge. [World State updater](../../sie/world_state/updater.py) · [Decision Engine](../../sie/decision_engine/engine.py) · [Supervised launch](../../ros2/sie_ros2/launch/sie_pipeline_supervised_mvp.launch.py) |

Step 75.5c journals scan metadata and derived poses, and saves complete
initial and final occupancy grids. The journal does not retain complete
LaserScan ranges or a complete TF message recording for bag replay.
The checksum-verified final grid is usable as an offline map fixture
after a read-only copy. Any fixture TF must be labeled as such. Use an
independently available full recording or the qualified live inputs
for scan-ingestion checks. [Evidence writer](../../tools/diagnostics/step75_5a_slam.py) ·
[Grid and trajectory journal](../../tools/diagnostics/step75_5c_manual.py)

## Proposed architecture and interfaces

| Stage | Inputs and outputs | Scope |
| --- | --- | --- |
| Global costmap | Use `map` and `base_link`; feed the static layer from the sole `/map` publisher and verify transient-local QoS and subsequent complete grid updates. Use the geometry polygon, preserve unknown cells, and inspect any padding/inflation separately. Add the LD19 obstacle layer only after map ingestion is demonstrated. | Start with Nav2 Planner Server's own costmap. No second map server, localization authority or global costmap. [Jazzy static layer](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/static_layer.cpp) |
| Local costmap diagnostics | Use `odom` and `base_link` with a rolling window and the same footprint. Feed one LaserScan observation source from `/sie/lidar/scan_raw` and verify scan-time TF and actual sensor QoS. First qualify finite-hit marking. Keep unknown cells unknown, keep `inf_is_valid=false`, and defer clearing until finite-ray and invalid-return behavior are demonstrated. | Run the standalone Jazzy `nav2_costmap_2d` lifecycle executable for inspection, with no Controller Server. The controller can later host the local costmap instead of running a second owner in that graph. [Jazzy Costmap 2D](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/) · [Standalone executable](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/CMakeLists.txt#L136-L158) · [Jazzy obstacle layer](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/obstacle_layer.cpp) |
| Planning | Invoke `nav2_msgs/action/ComputePathToPose` directly with traceable stamped start and goal in `map`, or current pose when live TF is valid. Record the map and frame provenance, planner ID, status, error code and returned `nav_msgs/Path`. | Start with one NavFn plugin for open, known routes. Preserve unknown cells and explicitly disable unknown traversal. Use exact test goals without fallback tolerance in occupied, unknown and out-of-bounds negative cases. Check the swept footprint independently against the verified costmap. A grid path alone cannot establish footprint clearance through a turn. [Jazzy action definition](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/ComputePathToPose.action) · [Jazzy NavFn](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_navfn_planner/src/navfn_planner.cpp) · [Planner validity check](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_planner/src/planner_server.cpp) |
| Control interface, later | `nav2_msgs/action/FollowPath` takes a stamped path and exposes goal/progress status and cancellation. Before a diagnostic controller run, verify the installed output message format, timestamps, terminal behavior and odometry QoS. | Exercise output on an isolated, recorder-only topic under separate authorization after planning and local costmap acceptance. No raw or remapped velocity topic reaches any actuator subscriber. Keep BT Navigator and recovery behavior out of the initial bringup. [Jazzy FollowPath](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/FollowPath.action) · [Jazzy Controller Server](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_controller/src/controller_server.cpp) |

Use the qualified time and frame chain with one publisher per TF edge.
Do not recreate TF or invent acquisition timestamps to make planner or
costmap requests pass. If a later profile uses a saved pose graph for
localization, switch the map and transform authority explicitly. For
later live diagnostics, reuse the already-qualified live mapper.

For the first planning diagnostic, derive reproducible test goals from the
verified map, record Nav2 responses as diagnostic evidence, and leave SIE
admission unchanged. Later, route source observations through existing Data
Contracts and evidence review. The **World State Manager** remains the
sole writer of accepted spatial facts. The **Decision Engine** reads
accepted spatial facts from World State and uses approved Knowledge Engine
and Task Evaluator inputs under ARCH-006. It decides whether an interaction
is useful and admissible. Keep independent admissibility validation and
execution authorization in their existing roles. Pass an eligible request
to the replaceable planner interface only after those boundaries exist.
A costmap cell, TF sample or successful path is evidence, with no direct
write access to World State and no motion authorization.
[Architecture rules](../architecture/SIE_RULES.md#arch-006) ·
[Evidence Graph](../architecture/SIE_EVIDENCE_GRAPH.md) ·
[Spatial Model](../architecture/SIE_SPATIAL_MODEL.md)

## Dependencies and implementation sequence

**DECISION — Step 75.6a, 2026-11-28.** Close as
`NAV2_PLANNER_DEPENDENCIES_QUALIFIED`.

**FACT — operator-reported package readback.** The Raspberry Pi has
ROS 2 Jazzy on arm64, Nav2 1.3.14 and SLAM Toolbox
`2.8.5-1noble.20261106.034518`. The planner executable is
`nav2_planner planner_server`, the costmap executable is
`nav2_costmap_2d nav2_costmap_2d`, and
`nav2_msgs/action/ComputePathToPose` is available. Controller Server is
absent. The installation simulation reported 29 new packages, zero
upgrades and zero removals. This supersedes the older Step 75.2 inventory
for planner dependency availability. The following commands reproduce
the readback.

```bash
source /opt/ros/jazzy/setup.bash
for p in slam-toolbox nav2-msgs nav2-planner nav2-navfn-planner nav2-costmap-2d nav2-lifecycle-manager nav2-controller; do
  dpkg-query -W "ros-jazzy-$p" 2>/dev/null || printf '%s absent\n' "$p"
done
ros2 pkg executables nav2_planner
ros2 pkg executables nav2_costmap_2d
ros2 interface show nav2_msgs/action/ComputePathToPose
```

1. **Confirm versions and evidence inputs.** Keep existing ROS, LD19,
   SLAM Toolbox and wheel-adapter versions pinned. If missing and
   authorized, install only the required planner-stage packages
   `ros-jazzy-nav2-msgs`, `ros-jazzy-nav2-planner`,
   `ros-jazzy-nav2-navfn-planner` and `ros-jazzy-nav2-costmap-2d` plus
   resolved dependencies. Use the existing lifecycle tooling. Add
   `nav2_lifecycle_manager` only if needed for orchestration. No
   controller packages or full bringup are required for this stage.
2. **Offline planner proof.** Step 75.6b implements the isolated Planner
   Server profile on the verified Step 75.5c grid. It derives start and
   goal candidates from the map and physical footprint, labels fixture
   transforms, compares the full costmap and checks the continuous swept
   footprint. Step 75.6b is closed on Pi Jazzy/Nav2 1.3.14.
   [Recorded-map qualification](nav2_recorded_map_step75_6b.md#raspberry-pi-qualification)
3. **Motor-off live global planning.** Step 75.6c reuses the qualified TF
   graph and physical footprint, with current localization, a live map and
   an operator-reviewed goal. Its first Pi run requires separate
   authorization. Follow with separate local costmap diagnostics for
   LD19 obstacle marking, available scan-plane coverage, and missing
   or stale sources. Verify clearing separately before use.
   [Live planning procedure](nav2_live_global_planning_step75_6c.md)
4. **Control and governance review.** After the planner and local costmap
   checks pass, select one controller only if needed for the task. Start
   with offline or recorder-only output and verify cancel, expiry, zero
   command and refusal behavior under separate authorization. Implement
   SIE goal and outcome integration only through reviewed existing
   contracts, together with the missing World State/Decision Engine path.

## Acceptance criteria and blockers

- **Graph and inputs.** One verified authority on each TF edge and one
  map publisher. Correct frames, stamps and compatible DDS QoS. Relevant
  scan-time TF and fresh map and pose evidence are present for each accepted
  use. Missing or stale evidence produces an explicit refusal. Preserve
  queue-log counts separately from observed lookup and delivery counts.
- **Costs and planning.** Show at least one feasible route across known
  free space. Reject occupied, unknown and out-of-bounds cases, and retain
  planner status/error codes. Verify path endpoints and swept-footprint
  clearance at the proposed padding. Validate local finite-hit marking
  with known directions. Invalid or out-of-range returns must not create
  false free evidence. Check any obstacle clearing separately before use.
- **Isolation and cleanup.** Record the isolated graph, lifecycle results,
  and absence of a velocity or actuator execution route in the planning
  trial. Record publisher cleanup and UART release if the wheel adapter
  was opened. No accepted World State writes or navigation admission.
  A future recorder-only control test must verify zero reachable traction
  subscribers and explicit terminal stop behavior.
- **Remaining blockers.** Pi live global planning and live local costmap
  qualification remain pending. One motor-off mapped route
  gives practical localization evidence with no independent absolute
  accuracy claim. Powered stop behavior, the v13 braking defect, independent
  obstacle protection and stop-envelope verification, the qualified
  actuator contract, and the canonical SIE execution path remain open.
  The LD19 scan plane alone cannot establish complete collision coverage.
