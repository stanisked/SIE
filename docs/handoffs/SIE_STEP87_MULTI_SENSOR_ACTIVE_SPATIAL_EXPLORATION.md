# Step 87 · Multi-Sensor Active Spatial Exploration

Date: 2026-12-06
Stage name: SIEE-Multi-Sensor-Active-Spatial-Exploration
Source repository: stanisked/SIE
Source branch: codex/siee-three-sensor-spatial-association-v1-20261126
Source checkpoint before transition: b238fef355c1b492d27ffabdfd89e40dca3debe0
Executable comparison baseline (Step 86.1): 93d1bbc6a62d1b31c293b75dfe497fbd9015a30b

## Owner direction

Autonomous navigation is an essential function of SIEE MVP. One supervised START, autonomous exploration of all accessible rooms, obstacle avoidance and recovery, one unified map. The owner selected multi-sensor active spatial exploration and explicitly requested direct collaboration with ChatGPT and operator-run commands, without Codex. Develop the stage in a separate same-named repository and workspaces, preserving SIE history and frozen contracts.

## Evidence and status

- Mission 7: NavFn + RPP, max odometric displacement 3.277 m, free raster gain 12.485 m², repeated same-pose failures later.
- Missions 8–10: Lattice-based configurations, max displacement 0.246 / 0.285 / 0.0833 m, zero free raster gain. Step 84 nonblocking runtime improved callback continuity, not physical exploration.
- Mission 11: evidence sie_exploration.h84Ov8, 37/37 verified by prior audit; 3.138 m displacement, +14.08 m² free raster area, two successful routes, motion block then three recovery failures. Historical FAIL from DepartureContext.resolution attribute error. Step 86.1 corrects the attribute to resolution_m. Prior focused suite: 34 passes.
- Mission 12: evidence sie_exploration.aJfa94 under the Pi SIE evidence root. Operator reported approximately 10 cm movement and a right turn, then repeated EXPLORING / APPROACH_REPEATS_FAILED_DEPARTURE, NATIVE_DEPARTURE_BLOCKED, PLAN_ERROR_208. Operator Ctrl+C caused KeyboardInterrupt:SIGINT. Reported final cleanup: STOP true, all five managed processes exit 0, both devices released. Historical verdict FAIL, not successful exploration. Raw package, manifest, native failure counts, actual map growth, path geometry and reason for 208 remain OPEN. Do not infer the cause or claim a verified audit from console output.
- Existing evidence, firmware, geometry, calibration and source are not altered by this transition. Step 86.1 remains a comparison baseline, not a fully accepted autonomous navigation solution. No further Step 86 physical mission is authorized by this document.

## Architectural direction (candidate, not validated)

Use the existing calibrated AR0234 RGB, OV9281 stereo and LD19 LiDAR with time- and frame-bound observations. Vision Core and sensor/geometry fusion supply observation evidence; World State Manager is the sole writer of world facts. Task Evaluator evaluates reachable frontiers and next-best-view information gain, including semantic evidence when validated. Decision Engine selects actions from World State and evaluation. Knowledge Engine provides domain knowledge. Navigation is a replaceable capability, not the Decision Engine.

Candidate stack:
- LD19 + wheel odometry + SLAM Toolbox: 2D map and localization.
- OV9281: measured depth / 3D obstacles; AR0234: semantic observations. Do not claim door recognition, low obstacle coverage, near-range depth, or live sensor fusion performance until measured and validated. Preserve approved calibration and runtime policies.
- Frontier exploration + next-best-view (NBV): evaluate exploration benefit, revisit skipped reachable frontiers and distinguish inaccessible unknown from completion.
- NavFn/A* global routing plus DWB as first local trajectory candidate, MPPI as comparison alternative. RPP remains the control baseline. TARE is a possible independent research comparator, not a selected implementation.
- Evaluate consistent obstacle/voxel and inflation layers; do not clear unsupported UNKNOWN, invent free space, or weaken collision and braking protections. Costmap inflation is a derived planning representation, not a change to world observations. Actual trajectory feasibility, sensor age, footprints and braking matter.
- Preserve Step 84 coherent localization and nonblocking processing; preserve Step 78 recovery, single UnifiedUart owner, Pi-to-ESP32 UART, firmware, STOP, watchdog and independent cutoff. No direct GPIO motor control or parallel execution authority.
- No arbitrary mission distance, duration, room, goal or retry ceilings (ARCH-014). No artificial requirement to reach every exploration waypoint with centimeter precision; preserve task-specific accuracy. No new frozen contract without review.
- Use measured physical coverage, movement and recovery as primary success evidence. Software/native fixtures are supporting evidence only.

## First checkable step: 87.1

Traction disconnected. Before installing or modifying anything, inspect current Pi Jazzy packages (nav2_controller, nav2_navfn_planner, dwb_core, dwb_plugins, dwb_critics, nav2_costmap_2d, nav2_mppi_controller, slam_toolbox), v4l2 camera device enumeration, USB topology, memory, CPU load, temperature, serial devices and ROS nodes. Confirm current firmware identity, calibration IDs and runtime artifacts through authoritative existing records. Inventory CPU/memory and sensor timing before choosing combined workload. No powered movement or new physical mission until reviewed preflight and operator authorization.

Next: isolated DWB comparison with same geometry and supported observations, investigate missing inflation layers and sensor fusion interfaces, measure real Pi workload, then validate multimodal obstacle evidence and NBV. Change one checkable element at a time; do not start a new speculative filtering layer or redesign firmware. Do not claim any Step 87 implementation, installation, test or sensor activation completed.

## Repository and data migration

The new repository must inherit the published documentation transition commit and its source history, with original SIE retained as upstream. Keep separate same-named checkouts on the laptop (kestabor) and Pi (elwis), and a same-named Drive folder. Preserve existing source checkouts and data; never move/delete or overwrite raw evidence or calibrations. Git does not contain all runtime artifacts or local evidence. Use checksummed copies/manifests for any external data migration. New remote creation, local/Pi checkout and Drive document byte synchronization must be verified separately; never assert synchronization based only on commands or links. Do not copy secrets or credentials to a repository. Prefer private new remote.

## Resume in a new chat

Read PROJECT_CONTEXT.md, AI_CONTEXT.md, AGENTS.md, README.md, docs/architecture/SIE_RULES.md, docs/handoffs/WORKING_BASELINE.md, this handoff and SIE_STEP86_MINIMAL_EXPLORATION.md from the actually verified remote HEAD. Use Graphify if available for the source dependency graph; historical graphs are not evidence of new runtime changes. Source precedence: approved specifications and contracts, verified Git and raw evidence, then chat reports. No Codex. Start with Step 87.1; do not repeat or reset existing calibration and motion experiments without a measured reason.
