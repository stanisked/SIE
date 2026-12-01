# LD19 mechanical mount revision v2 — 2026-11-30

**DECISION.** The operator redesigned the mount to remove the previous
column obstruction. Step 75.6c.3 independent target attribution for
the previous assembly is suspended. Preserve datasets A/B/C, the original
live v1 FAIL, the v2 offline qualification limits and the Step 75.6c.3
recorder. Their physical findings apply to the previous embodiment.
[Historical Step 75.6c.3 protocol](ld19_independent_attribution_step75_6c_3.md)

## Operator survey and candidate geometry

**FACT — operator-reported geometry.** The LD19 top is 0.475 m above
the floor and its optical-window center is 0.465 m above the floor.
The scan axis is 0.225 m behind the drive axle, on the centerline, and
0.250 m behind the chassis front edge. Orientation relative to driving
direction and the relative AR0234–OV9281 assembly are reported unchanged.
Survey uncertainty is unknown until independently recorded.

**DECISION — diagnostic candidate.** Preserve the former axle datum
and candidate XY polygon. With the axle midpoint 0.035 m above the floor
and the optical plane provisionally horizontal, the candidate
`base_link → ld19_sensor` translation is **[−0.225, 0, +0.430] m** with
zero RPY. The front-edge dimensions imply +0.025 m relative to the
axle, within 0.5 mm of the historical chassis measure. The footprint
remains 0.2985 × 0.320 m with the previous vertices. Verify the new
brackets, hardware and rear caster envelope fit before accepting
applicability. This geometry has no navigation padding. The original
v1 profile and its qualification remain historical records.
[Candidate profile](../../ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json) ·
[Historical Step 75.4](robot_geometry_footprint_v1.md)

**FACT — observability limit.** The nominal scan plane rose by
0.243 m, from 0.222 m to 0.465 m. Objects wholly below the new plane
may produce no LD19 return, including low obstacles, steps and
floor-level hazards. A 360° result at the measured height provides
no clearance evidence below that band. Invalid, absent and occluded
returns remain UNKNOWN. The diagnostic creates no free-space rays.

## Previous mount dependencies

| Dependency | Applicability to the new mount |
| --- | --- |
| Historical optional ROS pipeline TF at [−0.023, 0, +0.212] m and qualified v1 isolated TF at [−0.025, 0, +0.187] m | Historical only. Keep the old pipeline’s optional LD19 path out of the current test graph. [Pipeline](../../ros2/sie_ros2/launch/sie_pipeline.launch.py) · [V1 TF and provenance](robot_geometry_footprint_v1.md#frame-datum-and-tf-ownership) |
| Step 75.5 live SLAM, Step 75.6c live planning, old mount raw capture, self-body v1 filtering and Step 75.6c.3 attribution | Depend on the old mount transform or column profile. The standard live launcher refuses those modes in this checkout. Preserve archived runs and offline tools. [Live harness](../../tools/diagnostics/step75_5a_slam.py) · [Live planner](../../tools/diagnostics/step75_6c/live_planner.py) · [Old column profile](../../tools/diagnostics/step75_6c/self_body_geometry_v1.json) |
| Recorded-map Step 75.6b and fixed-pose A/B/C Karto replay | Reproducible historical recorded-map and raster fixtures. The physically revised cart and its new map need separate applicability checks. [Recorded map plan](nav2_recorded_map_step75_6b.md) · [Replay](ld19_self_body_step75_6c.md#v2-offline-classification-and-replay) |
| Step 60 camera–LD19 mechanical transform, Step 66 combined optical-datum transform and Step 69/71/72/73 spatial and entity replays derived from those transforms | Incompatible with current LD19 mount. The old camera-only rim-to-optical-center estimate and upstream artifacts retain their original status. Do not apply them as a combined v2 transform. Re-establish Camera–LiDAR extrinsics from separately verified evidence before current spatial association. [Mechanical evidence](camera_lidar_mechanical_geometry_v1.md) · [Stereo–LiDAR joint tool](../../vision_core/tools/stereo_lidar_joint_static_v1.py) · [Spatial association handoff](../handoffs/SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md) |
| Camera intrinsics, OV9281 stereo calibration and AR0234–OV9281 relative geometry | Preserved. No calibration artifact or camera-to-camera extrinsic changes. |
| Raw LD19 identity, source timing, encoder data and `odom → base_link` | Driver arguments and time provenance remain source-bound. Wheel odometry remains a separate axle-centered contract. Any earlier fused spatial output or map depended on the prior mount. [Timing policy](../../ros2/sie_ros2/sie_ros2/ld19_timestamp_policy_v1.py) |

The mount revision does not adjudicate the unknown cell in capture C.
Previously accepted mapper IDs, corrected poses and ray coverage are a
separate issue. This test starts no mapper, planner, wheel adapter or
controller and does not revisit or clear C's cells. On a fresh v2 map,
separately review accepted-scan membership and scan-time TF before
attributing sparse coverage to the travel gate or mount.

## Operator runbook

### Practical MVP raw sweep

**FACT — operator report.** The previous session
`/home/elwis/.local/state/sie/evidence/step75_ld19_mount_v2.hGdH5e`
recorded 40 baseline scans with zero near returns and zero persistent
reflections. Both serial ports were released. Preserve the original
`BLOCKED` result due solely to an operator timeout. This report
preserves the operator's findings and the evidence remains on the Pi.

**DECISION.** Reuse that baseline. For the next observation, keep
traction power physically disconnected and the robot stationary.
Run this command from the updated laptop checkout:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh ld19-mount-sweep
```

1. When prompted, type `START` with the 400 × 1000 mm matte target at
   your starting point.
2. Move the target freely all the way around the stationary robot.
   Type `STOP` when finished. There is no survey prompt, sector
   sequence, operator deadline, or angular acceptance threshold.
3. After graph cleanup and serial release checks pass, the laptop
   copies the new evidence, verifies its SHA-256 manifest, and prints
   the path to `raw_scan_sweep.svg`. Open it locally. If SSH asks for
   authentication again during the copy, authenticate interactively.

The SVG shows valid raw scan endpoints in `ld19_sensor` coordinates,
coloured by scan order. The close view uses a 2 m display radius.
The overview shows every valid endpoint. Missing returns remain
UNKNOWN in the preserved raw journal. A `RECORDED` result means the
operator stopped the recording and the recorder completed; use the
plot for visual review. Ctrl+C cancels and retains partial Pi evidence.
The raw sweep uses only the LD19 serial device. The earlier sector
diagnostic remains available for historical or separately requested checks.

**FACT — completed sweep.** The operator accepted visual coverage in
all 72 five-degree sectors. The verified laptop copy of
`step75_ld19_sweep_1796051541_43347` has 706 scans and 321,469 valid
endpoints, with zero at or within 0.45 m. All 18 manifest entries
passed SHA-256 verification. The manifest SHA-256 is
`252ae0284d256c54b6c6134e2e648fff8eeb6384df8f692987a919019561989c`.
The launcher exited 0, the static TF process shut down on SIGINT
with exit 0, the boot session was unchanged, the ROS graph was empty,
and both serial owner lists were empty. The static receipt shows
translation `[-0.225, 0.0, 0.430]` m with identity quaternion.
The separate 40-scan baseline and original timeout result remain
historical evidence.

### Isolated motor-off mapping

**DECISION.** Reuse the accepted v1 mapping architecture and the
existing wheel odometry configuration. Use the candidate v2
`base_link → ld19_sensor` transform and feed SLAM Toolbox 2.8.5
`/sie/lidar/scan_raw` on the isolated Pi Jazzy domain 196.
The established native receipt audit verifies the three TF
authorities at the existing edges. The new static publisher is
`/sie_ld19_mount_v2_candidate_tf`. Self-body filtering is disabled.

Physically disconnect traction power. Keep the cart stationary
until the startup map and odometry are ready. Use a clear indoor
route under direct operator control and account for obstacles below
the LD19 scan plane. From the updated laptop checkout, run:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh ld19-mount-v2-map
```

When the initial map is ready, roll the cart slowly by hand along the
route. Stop fully, then type `DONE`. The recorder saves a map after the
final stationary interval. Moving before the baseline or during final
settling restarts the quiet interval and preserves the odometry.
The recorder saves scan-time TF coverage, wheel and
map-frame trajectories, scan-stamped mapper poses and the initial
and final occupancy grids. Map growth is recorded for review.
The session requires actual wheel movement and a matching mapper pose
with scan-time TF during the route. There is no prescribed route
length, turn, or minimum area increase. Ctrl+C aborts and retains
partial evidence.

The private Pi evidence path is printed at startup. The map is
`final_occupancy_grid.json`. After shutdown check the printed deployment
directory for `graph-after-ld19.json` and
`device-owners-after-shutdown.json`. A successful mapper report and
launcher exit 0 are required for a clean run. Navigation admission
and powered motion remain false.

### Recorded-map Nav2 planning

**FACT — operator report.** The v2 motor-off mapping run
`step75_ld19_mount_v2_map_e5ggsg8p` passed. The copied
`final_occupancy_grid.json` matches the reported SHA-256
`beb80c7ca6626696a774f7b29d3364d0d8374bd773e54f05ce512ae608e29f3a`.
The 206 × 105 grid at 0.05 m has 7,148 free, 722 occupied and
13,760 UNKNOWN cells. Its largest four-connected free component
contains 6,753 cells. The occupancy grid's origin locates the grid
in the map frame and carries no robot pose.

**DECISION.** Run the previously tested Jazzy/Nav2 1.3.14 Planner
Server and NavFn against this frozen map in the isolated offline
graph. Read the recorded `map → base_link` pose from the final
stationary trajectory, after `DONE`, joined to verified scan-time TF.
Prefer an exact map-stamp match. If necessary, use the last matching
stationary pose at or before the final map stamp and record both
stamps. Refuse missing pose evidence or an obstructed start footprint.
The planner uses the actual recorded pose as its explicit start and
checks short reachable goals with the existing swept-footprint
validator. The final check covers the requested poses and the
entire returned path, including rotation. UNKNOWN and occupied cells
remain blocked. This run uses zero added padding, with inflation
disabled, consistent with the earlier recorded-map qualification.

Run from the updated laptop checkout:

```bash
bash tools/diagnostics/step75_6b/launch-from-laptop.sh run-v2 /home/elwis/.local/state/sie/deployments/step75_5b_ld19-mount-v2-map.6pFi0C
```

The command reads the saved mapping manifest and verifies the
associated deployment's empty graph and both serial release records.
The planner starts no sensors, odometry adapter, mapper or motion
controller. Its evidence directory contains
`recorded_final_pose.json`, `planning_actions.json` and
`recorded_map_costmap_path.svg`. The SVG marks the recorded axle pose,
goal and validated path. Fixture TF is used only in the offline graph.
Neither navigation admission nor powered motion is authorized.

### Detailed sector diagnostic

**Prerequisites.** Obtain separate hardware authorization. Physically
disconnect traction power, secure the cart stationary on a level floor,
stop motion runners and release the LD19 serial port and ESP32 UART.
Use the existing clean Pi Jazzy diagnostic baseline and LD19 overlay,
with localhost ROS domain 196 empty. Prepare the measurements and targets
before running the launcher.

**FACT — operator equipment.** The operator rechecked the reported
dimensions and 35 mm axle height, confirmed the unchanged footprint
and at least 450 mm clear radius, checked alignment with a water
level, and prepared the sector marks and a 400 × 1000 mm matte target.
Survey uncertainty and numerical pitch and roll were not reported.

1. Preserve the operator water-level check as qualitative horizontal
   alignment evidence. Enter actual pitch, roll and uncertainty only
   when measured. The supplied template uses `null` for unknown values.
   Where numerical survey bounds exist, record and include them in the
   dimensional and level checks.
2. Mark an unobstructed **0.45 m clear radius** around the scan axis at
   the scan height. Only the robot may occupy this region. Inspect all
   installed equipment. Keep people and stands clear during both raw
   baselines. Far background surfaces should be clearly behind the
   target range so that their returns cannot be mistaken for the target.
3. Use the **400 mm wide, 1000 mm high** matte face vertically. The face
   must span the nominal window height with its stand clear of the
   intended beam path. The tall face supplies angular coverage evidence.
   It does not independently validate the optical plane height.
   Use the 12 marked positions at 30° intervals
   around the scan origin (0° forward, 90° left, 180° rear, 270° right).
   Place the target face perpendicular to each radius, face toward
   the sensor, centered nominally **0.65 m** from the axis. Measure the
   perpendicular face distance and record signed CCW bearing error
   where measured. At 0.63–0.67 m the 400 mm face spans about
   35.2°–33.2° when centered. The recorder checks that each placement
   covers its assigned 30° sector with any declared bounds. Move only
   the target and stand clear during each accepted phase.
4. From the reviewed laptop checkout, run one interactive command.

   ```bash
   bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh ld19-mount-v2
   ```

5. Confirm the clear radius and face setup on site, then paste this JSON
   as one line. Keep `null` where precision is unknown.

   ```json
   {"top_height_m":0.475,"window_height_m":0.465,"axle_height_m":0.035,"rearward_m":0.225,"axis_to_front_m":0.250,"lateral_m":0.000,"dimension_uncertainty_m":null,"pitch_deg":null,"roll_deg":null,"level_uncertainty_deg":null,"horizontal_alignment_checked_with_water_level":true,"minimum_clear_radius_m":0.45,"target_width_m":0.4,"target_height_m":1.0,"target_width_uncertainty_m":null,"target_height_uncertainty_m":null,"sector_range_uncertainty_m":null,"sector_bearing_uncertainty_deg":null,"target_face_spans_window_height":true,"outside_objects_excluded_in_clear_radius":true,"installed_envelope_within_v1_polygon":true,"target_face_surveyed":true,"axle_and_heading_marked":true,"method":"Operator-confirmed dimensions and footprint. Water-level alignment check. Prepared sector marks and matte target."}
   ```

6. Enter `A` with the target absent. At each sector prompt, position
   the target and step clear, then enter `INDEX RANGE_M
   BEARING_ERROR_DEG_OR_UNKNOWN`. For example, `0 0.65 UNKNOWN`
   applies when the measured face distance is 0.65 m and there is no
   measured bearing offset. The range may be 0.63–0.67 m and a measured
   bearing error must be within ±1°. `UNKNOWN` uses the marked heading
   for comparison and preserves the missing bearing measurement in
   evidence. Finish with `A2` after removing the target.
7. Press **Ctrl+C** or enter **`ABORT`** to cancel a prompt. The survey
   runs before LD19 startup. During capture, cancellation stops the
   static TF and LD19 producers through bounded cleanup and retains
   partial evidence with a nonzero exit. Wait for the final graph and
   device ownership checks. Phase prompts are limited to 45 s,
   captures to 12 s and the initial survey prompt to 180 s.

## Preregistered acceptance and evidence

- **Geometry and graph.** The recorded mount survey and separate
  water-level check pass. Unknown measurement bounds stay unknown.
  Unchanged, recorded LD19 driver arguments retain raw frame and topic,
  CCW direction and disabled angle crop. The isolated graph has one
  raw publisher and one candidate static publisher. Both TF lookup
  directions match the candidate. No dynamic TF or environment scan
  publisher is allowed. The ESP32 boot ID is automatically obtained
  and checked again by read-only STATUS. There is no interactive
  Boot ID or MOTOR-OFF prompt.
- **Raw self-body check.** Collect two 40-scan unobstructed baselines
  with the target absent. A near return from range minimum through
  0.45 m within an overlapping 2° window on at least eight scans of
  either baseline is a persistent return and fails qualification.
  Preserve the beam evidence for physical attribution. Sporadic and
  invalid observations are retained. The result bounds detectable
  persistence under this setup and outside the sensor's blind range.
- **360° and direction.** Capture ten scans per target position. A
  finite hit within 35 mm of the surveyed face prediction must appear
  in each 1° sub-bin in at least eight scans. The report groups
  these into 72 five-degree bins spanning the circle. At 0°, 90°,
  180° and 270°, check
  the observed span against the measured target width and the
  median midpoint within 2° of the measured bearing or marked
  heading. A missing bin, invalid sweep or unresolved cardinal
  result cannot pass. This checks sampled coverage and orientation
  against the target positions. The water-level survey and
  angular evidence are recorded separately. Optical plane height
  remains a candidate derived from the window survey.
- **Evidence and shutdown.** Preserve original timestamps, receipt
  times, raw angular arrays and intensities, per-phase placement,
  derived beam indices and range matches, candidate TF receipts,
  graphs, STATUS and shutdown evidence. The launcher records a final
  exit status, graph cleanup and both device owners after stopping LD19.
  Require a successful capture verdict **and** a zero launcher exit
  with no remaining owners or foreign publishers. Retain the private
  evidence and verify all entries in `SHA256SUMS.txt`. Physical
  LD19 acquisition time remains UNKNOWN.

**DECISION.** Even a successful stationary result grants no admission
to navigation or powered motion and qualifies no camera–LD19 transform.
Review the raw trial evidence before a separate v2 mapper integration
qualification. The v13 braking defect remains open.
