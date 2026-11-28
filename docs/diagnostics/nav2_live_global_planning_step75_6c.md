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

**FACT — target status.** The physical stationary LD19 map coverage,
live global planning and live shutdown for this mode await the first
separately authorized Pi run. A stationary route demonstrated on a
fixture does not establish physical coverage at the test site.
