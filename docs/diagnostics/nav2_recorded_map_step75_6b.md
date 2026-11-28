# Step 75.6b — Offline Nav2 planning on the recorded map

**DECISION — 2026-11-28.** Close Step 75.6a as
`NAV2_PLANNER_DEPENDENCIES_QUALIFIED`. The operator reported ROS 2 Jazzy
on Raspberry Pi arm64, Nav2 1.3.14, SLAM Toolbox
`2.8.5-1noble.20261106.034518`, `nav2_planner planner_server` and
`nav2_costmap_2d nav2_costmap_2d`. The
`nav2_msgs/action/ComputePathToPose` interface was available. Controller
Server was absent. The installation simulation reported 29 new packages,
zero upgrades and zero removals.
[Architecture and package readback](nav2_motor_off_preparation_20261128.md#dependencies-and-implementation-sequence)

## Evidence and scope

**FACT.** The local read-only copy of `final_occupancy_grid.json` from
`/home/elwis/.local/state/sie/evidence/step75_5a_w1gh2dc1/` matched the
pinned Step 75.5c manifest. The manifest also matched its approved digest.

| Item | Verified value |
| --- | --- |
| Source manifest SHA-256 | `7a1b318d7dfe43b479e67400ae3afdda14ae614b271a327485770af5b36a974a` |
| Recorded grid SHA-256 | `a305adaed3c6fbc4a16815a27806b50c04566e5a3cb535c8f74bb8c9398723f0` |
| Grid frame and dimensions | `map`, 129 × 203 cells |
| Resolution | 0.05000000074505806 m/cell |
| Origin XYZ, m | `[-1.9292116629720688, -1.7863112637507215, 0]` |
| Origin orientation XYZW | `[0, 0, 0, 1]` |
| Cells | 3,557 free, 233 occupied, 22,397 unknown |

The source header stamp, resolution, dimensions, origin, quaternion and
occupancy values are retained when publishing the grid. A rotated or
nonplanar source origin would be refused because this diagnostic's
Costmap 2D representation cannot preserve that geometry. There is no
scan replay or physical timestamp synchronization. The original grid is
evidence of one manually mapped route and its absolute physical accuracy
remains unverified. [Step 75.5c source and limits](slam_toolbox_step75_5c_manual.md#step-755c-manual-mapping-qualification)

## Diagnostic graph and path checks

The launcher requires a vacant localhost discovery domain, 196. One
diagnostic node publishes the recorded grid with reliable transient-local
QoS and explicitly labeled static fixture edges `map → odom` and
`odom → base_link`. The latter places the robot at the first candidate
start, while each action carries its own explicit stamped start pose.
Neither fixture edge represents a live localization or wheel measurement.
Planner Server owns the global costmap and uses one NavFn plugin. The
static layer is the sole costmap layer. The planning tolerance is 0 m and
unknown traversal is disabled. The diagnostic checks publisher ownership,
absence of dynamic TF and velocity publication, effective parameters,
and that raw costmap geometry and every cell agree with the source grid.
[Diagnostic configuration](../../tools/diagnostics/step75_6b/planner.yaml) ·
[NavFn 1.3.14](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_navfn_planner/src/navfn_planner.cpp) ·
[Static Layer 1.3.14](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/plugins/static_layer.cpp)

Candidate pairs come from known-free grid corridors checked against the
qualified axle-centered footprint
`[[0.034, 0.160], [-0.2645, 0.160], [-0.2645, -0.160], [0.034, -0.160]]`
in metres. Diagnostic padding is 0 m and inflation is disabled. Either
can be assessed separately for later navigation. For every returned
path, the checker covers the full polygon and the envelope of its
continuous translation and shortest-angle rotation between poses,
including connections from and to the requested endpoints. Unknown,
occupied, and out-of-map cells touched by the sweep cause refusal.
Conservative sweep bounds can reject a marginal route. A NavFn success
on its own does not establish clearance for the robot body. If no tested
candidate has a valid route, the diagnostic reports the failure with the
same footprint and unknown-cell rules.
[Footprint profile](robot_geometry_footprint_v1.md) ·
[Pose and path checks](../../tools/diagnostics/step75_6b/recorded_grid.py)

This graph uses no live sensor, UART, Controller Server, BT Navigator or
actuator bridge. Nav2 is a replaceable capability. The World State Manager
retains sole authority to write accepted spatial facts. Navigation admission
and powered motion remain disabled. The v13 braking defect remains open.

## Workstation results

**FACT — workstation smoke test.** ROS 2 Lyrical with Nav2 1.5.2, using
the recorded real map and a temporary version-gate adjustment outside
the repository. All 26,187 raw costmap cells matched. The footprint and
map yielded 12 candidate pairs. Coordinates are metres and yaw is radians
in `map`. The first three candidates tested were:

| Candidate | Requested start (X, Y, yaw) | Requested goal (X, Y, yaw) | Direct span | Returned path |
| --- | --- | --- | --- | --- |
| 1 | (1.445788, 0.388689, 0) | (2.845788, 0.388689, 0) | 1.40 m | Swept footprint touched unknown cell (62, 47) |
| 2 | (1.595788, 0.438689, 0) | (2.945788, 0.438689, 0) | 1.35 m | Swept footprint touched unknown cell (69, 48) |
| 3 | (2.745788, −0.411311, 0) | (2.745788, 0.838689, 0) | 1.25 m | Swept footprint clear |

Candidate 3's returned path began at `(2.770788, −0.386311, 0)`
and ended at `(2.745788, 0.838689, 0)`. It measured 1.265383 m
and the planner reported 0.516681 ms. Each negative action aborted with
an empty path: occupied (206), unknown (208), and out of bounds (204).
Shutdown left the domain empty. All 15 local evidence manifest entries
verified. An earlier workstation attempt retains its failure because the
graph check initially rejected Nav2's passive TF2 listener. The current
check verifies the listener's subscription and publisher role.

## Raspberry Pi qualification

**DECISION — 2026-11-28.** Close Step 75.6b as
`NAV2_RECORDED_MAP_GLOBAL_PLANNING_QUALIFIED`. Scope is offline
recorded-map planning with fixture transforms, zero additional footprint
padding, and inflation disabled. Kinematic feasibility, physical
navigation, obstacle avoidance and live localization remain unverified
by this test. Navigation admission and powered motion remain disabled.
The v13 braking defect remains open.

**FACT — operator-reported Raspberry Pi Jazzy/Nav2 1.3.14.** The run
returned PASS with no refusals and verified global costmap ingestion. Of
six actions, three succeeded and three aborted. Independent swept
validation rejected the first two returned paths and accepted the third.
The occupied, unknown and out-of-bounds goals aborted with errors 206,
208 and 204 respectively. The reviewed SVG was consistent with the
reported route.

| Accepted route in `map` | Pi result |
| --- | --- |
| Requested start, X/Y/yaw | `[2.7457884066908598, -0.4113112432616248, 0.0]` |
| Requested goal, X/Y/yaw | `[2.7457884066908598, 0.8386887753648267, 0.0]` |
| Path length | 1.2653831749398927 m |
| NavFn planning time | 245701 ns |
| Start / goal position discrepancy | 0.035355339586162986 m / 0 m |
| Swept-footprint collision | null |

The primary evidence is
`/home/elwis/.local/state/sie/evidence/step75_6b_offline_kqupb53i/`.
Its manifest SHA-256 is
`a4a179cfd9e79ee64af2f196d484f5506e214972601daf73c706340fa8326656`.
The operator supplied strict verification output for the manifest and all
15 listed files. Each reported OK, including the copied recorded map,
raw costmap, graph and lifecycle records, planner results and SVG. The
recorded source map SHA-256 is the one listed above. The private Pi
artifacts were not inspected independently.

Repeat the following procedure only to investigate a demonstrated
functional need. Step 75.6c uses separate live inputs.
[Live global planning](nav2_live_global_planning_step75_6c.md)

## Operator procedure

From a laptop checkout at the reviewed commit, the optional read-only
transfer copies only the source manifest and recorded grid into a new
private local folder, then verifies both digests and lists candidate
pairs. An already verified local copy may be reused.

```bash
bash tools/diagnostics/step75_6b/launch-from-laptop.sh transfer ../evidence
```

After separate authorization, start the Pi diagnostic from the same
checkout. Keep traction power physically disconnected and domain 196
vacant. The launcher uses interactive SSH, creates a private versioned
deployment, verifies its archive checksum, and reads the original Pi
evidence in place. No live sensor or wheel adapter startup is required.

```bash
bash tools/diagnostics/step75_6b/launch-from-laptop.sh run
```

Review `qualification.json` and verify the new evidence's
`SHA256SUMS.txt`. The directory contains the source grid and manifest,
raw global costmap, candidate pairs, stamped action results with complete
returned paths, effective parameters and their readback, fixture
transforms, lifecycle and graph inventories, planner log, and
`recorded_map_costmap_path.svg`. The SVG compares the recorded grid with
the actual costmap and overlays the accepted path. Use the original data
and action records when checking exact poses or occupancy.
