# Step 75.6c — Stationary live global planning

**FACT.** The diagnostic extends the qualified stationary SLAM graph
with one Nav2 Planner Server and its global costmap. SLAM Toolbox owns
`/map` and `map → odom`. The read-only wheel adapter supplies
`odom → base_link` through the qualified TF relay, and the qualified
static publisher owns `base_link → ld19_sensor`. The native C++ receipt
journal must resolve one actual publisher GID per TF edge. It is checked
before planning and reconciled through EOF after shutdown. There are no
fixture transforms or recorded-map publishers in the live launcher.
[Live SLAM qualification](slam_toolbox_step75_5a.md#step-755b-stationary-motor-off-qualification) ·
[Recorded-map planner qualification](nav2_recorded_map_step75_6b.md#raspberry-pi-qualification)

Planner Server uses the qualified static-layer-only profile, one NavFn
plugin, zero planner goal tolerance, the unchanged physical footprint and
zero additional padding. Inflation and unknown traversal are disabled.
The diagnostic observes the map's publisher endpoint and source header
stamp, checks costmap ownership and subscription, and verifies matching
geometry and raw values for every cell before and after planning. Map
content includes its dimensions, resolution, origin, orientation and
occupancy bytes. A content change after goal review causes refusal, even
if later publications revert to the original content.

The action start is the transform of `base_link` into `map` at a
recent exact wheel TF stamp. The selected stamp must have a native
wheel TF receipt and native-attributed mapper TF samples bracketing it.
The scan-time chain and a scan-stamped mapper pose must be present.
The LD19 header uses host ROS time and its physical acquisition time
remains unknown. The start is at most one second old. The map source
stamp and receipt must be no older than twice the configured SLAM map
interval plus two seconds. The costmap source stamp and receipt must be
within two seconds. These are diagnostic freshness bounds, with source
and receipt times recorded separately.
[SLAM Toolbox 2.8.5 stamping](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp)

The operator reviews a grid-derived candidate or supplies a diagnostic
goal in `map`. The footprint must fit in observed free cells at both
ends and throughout the returned path, including orientation changes.
After the action, an updated costmap receipt and fresh localization must
support the same route. A localization shift greater than half a map
cell or two degrees triggers refusal. The sweep also covers the link
from the post-action pose back to the requested start.

**FACT — scope.** Nav2 provides a replaceable navigation capability.
This graph contains no Controller Server, BT Navigator, actuator bridge
or velocity command publisher. It grants no execution authorization and
writes no accepted World State facts. Navigation admission and powered
motion remain disabled. The v13 braking defect remains open.

## Retained Pi startup failure and retry

**FACT — operator-reported Pi trial, 2026-11-28.** Preserve the original
`FAIL` at `/home/elwis/.local/state/sie/evidence/step75_6c_6s5t1ohr` and
deployment `/home/elwis/.local/state/sie/deployments/step75_5b_global-plan.XDwzG8`.
LD19 SDK v3.0.3 initialized, reported scan publication and communicated
normally at 230400 baud. The launcher's separate subscriber received a
valid LaserScan header in `ld19_sensor`. The main observer then refused
with `RuntimeError:UNEXPECTED_GRAPH:/sie/lidar/scan_raw:[]` before wheel
odometry, SLAM Toolbox or Nav2 Planner Server started. LD19 ran until
SIGINT, domain 196 was empty before startup and after shutdown, and both
serial devices were released.

**HYPOTHESIS.** The launcher subscriber and main observer may have reached
DDS discovery readiness at different times. The fixed observer delay
followed by one graph lookup could produce this refusal. The exact cause
of the Pi observation remains unverified.

**FACT — startup correction.** The main diagnostic observer now polls
while spinning for up to 12 seconds. It requires one resolved
`/siee_ld19` publisher on `/sie/lidar/scan_raw`, the LaserScan message
type, compatible DDS-resolved publisher and subscriber QoS, and a valid
scan header received by that same observer. Foreign or duplicate
publishers, a wrong type, incompatible QoS or an authority change cause
refusal. Temporary unresolved discovery metadata can resolve within the
deadline. The subsequent graph check retains the expected publisher GID
and the existing mapper and TF authority checks.
[Jazzy rclpy graph endpoint API](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/node.py#L2016-L2040)

`ld19_readiness.json` retains the elapsed monotonic readiness time,
endpoint transitions, final ROS graph inventory, and a first-header
record or explicit refusal. The deployment records the launcher's and
LD19 process's ROS settings before execution and retains a diff between
them. The graph probe and observer record their actual ROS domain and RMW identifiers. Where readable,
the LD19 process's loaded RMW libraries give additional deployment
evidence. The retry can compare these records if discovery still fails.

**FACT — local verification.** Local ROS fixtures covered delayed
discovery, absent publishers, missing scan headers, foreign and duplicate
publishers, wrong message type and incompatible QoS. Pi startup remains
unverified for the correction.

## Operator launch

Wait for separate authorization. Keep traction power physically
disconnected and the cart stationary throughout. Stop motion runners and
any existing LD19 process sharing the programming adapter. Keep isolated
localhost domain 196 vacant and supply the installed Pi Jazzy
Nav2 1.3.14 and SLAM Toolbox 2.8.5 packages. The launcher reuses the
clean Pi checkout at `/home/elwis/dev_ws/sie_step75_5a_baseline` and the
existing LD19 ROS overlay. It performs read-only UART STATUS validation
and starts the qualified LD19 and wheel adapter on exclusive devices. It
refuses an unexpected ESP32 boot identity.

From the reviewed repository checkout on the laptop, obtain the
current boot ID through the qualified read-only STATUS launcher.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh status
```

Then enter that observed ID in the following command. Respond
`MOTOR-OFF` when prompted by the launcher and diagnostic.

```bash
read -r -p 'Verified ESP32 boot ID: ' SIE_BOOT_ID
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh global-plan "$SIE_BOOT_ID"
```

Keep the cart stationary while the tool collects map and localization
evidence. Review the printed `map` pose and candidates before entering
a candidate number or `GOAL x y yaw` in metres and radians. Use `STOP`
if a goal cannot be reviewed. The launcher waits up to 90 seconds for
the goal selection while continuing to process the live sources.

The stationary probe searches straight known-free corridors of at least
0.25 m from the current footprint. It reports a refusal if it cannot
suggest a candidate. Such a result describes the stationary start and
tested corridor search. Review the map and refusal before deciding if
separately authorized manual mapping is needed. Do not move the cart
during this diagnostic.

## Evidence and verification

The private `step75_6c_*` evidence directory includes
`qualification.json`, `live_planning.json`, the full map and raw costmap
at the request, the post-action costmap, the stamped action and path,
goal review and pose provenance, native TF receipts and scan timing,
planner parameters and lifecycle, graph inventories, and
`live_map_costmap_path.svg`. The separate private deployment holds the
archive checksum verification, LD19 logs, final graph inventory and
serial ownership checks after the driver stops.

Require an overall PASS, one verified publisher per TF edge, verified
costmap ingestion, an independently validated plan, clean process and
lifecycle shutdown, a vacant final graph, released serial devices and a
verified evidence manifest. The plot shows the grid, costmap, robot pose
and route for operator review. A missing or invalid map, localization or
swept path triggers refusal.

**FACT — workstation fixture verification.** Lyrical/Nav2 1.5.2
consumed a locally published synthetic map in the live planner entry
point, accepted a 0.700 m swept-footprint-clear path, and left the
isolated graph empty after shutdown. The missing-map and
missing-localization cases both refused before Planner Server started.
The fixture supplied localization support records and did not run the
native TF logger, SLAM Toolbox, LD19 or UART.

**FACT — target status.** The first Pi trial stopped at LD19 discovery.
A separately authorized retry must verify the corrected startup and
assess physical stationary map coverage, live planning and the complete
graph shutdown.
