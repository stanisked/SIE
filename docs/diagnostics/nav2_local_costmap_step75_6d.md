# Step 75.6d — Live Nav2 rolling local costmap

**FACT — Step 75.6c closure, operator report, 2026-11-30.** Recorded
Mount v2 map planning passed on the Pi. The operator verified all 35
mapping evidence checksums, the final robot pose at the exact map timestamp
and faithful global costmap ingestion. NavFn returned a 1.014219517 m route
in 549526 ns. Independent swept-footprint validation found no collision.
Both serial devices were released. Preserve the accepted evidence at
`/home/elwis/.local/state/sie/evidence/step75_6c_v2_recorded_ce64lkr7`
and the prior mapping and planning records without rerunning them.

**DECISION — Step 75.6d scope.** Run the standalone Nav2 costmap on ROS 2
Jazzy with the existing Nav2 1.3.14 package, raw LD19 LaserScan, read-only
continuous wheel odometry and the v2 static mount. The local TF chain is
`odom → base_link → ld19_sensor`; the mount translation is
`[-0.225, 0.0, 0.430]` m with nominal zero RPY. The isolated ROS domain
196 uses local discovery and the system clock. The diagnostic checks raw
scan QoS, scan-header-time TF and publisher authority, including native
message-level TF receipts. Physical LD19 acquisition time remains UNKNOWN.

The rolling window is 4 × 4 m at 0.05 m resolution with the existing
physical footprint, zero padding and one ObstacleLayer. The source height
band is 0–0.6 m in odom so the 0.430 m axle-relative plane is inside the
observation buffer. Finite returns can mark up to 2.5 m and raytrace clear
up to 3 m, clipped by the costmap. Unknown cells stay unknown without
clearing evidence. Infinite ranges and invalid measurements supply no
free-space rays. Footprint clearing is disabled. The diagnostic does not
start a mapper, Planner Server, Controller Server, BT Navigator or velocity
publisher. Nav2 remains a replaceable diagnostic capability with no
World State admission or execution authorization.
[Nav2 1.3.14 ObstacleLayer implementation](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/plugins/obstacle_layer.cpp)

## Operator run

Keep traction power physically disconnected and the cart stationary
throughout. Stop any process using either serial device or ROS domain 196.
Use the existing baseline Pi checkout and the tested LD19 driver overlay.
The launcher discovers and validates the ESP32 boot ID through read-only
STATUS and verifies continued boot identity and stationary wheel odometry.

Run from the reviewed laptop checkout using interactive SSH.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh local-costmap-v2
```

1. Face an unobstructed wall or other fixed matte backdrop about 1.5–2 m
   away. Keep the sector empty while the baseline is recorded.
2. At the prompt, place the existing 400 × 1000 mm matte board in front of
   the cart, roughly 0.8 m away, spanning the 0.465 m scan height. Step out of the scan sector, type
   `PLACED` and wait for the removal prompt.
3. Remove the board, leave the backdrop visible, step aside and type
   `REMOVED`. A finite return behind the removed board lets Nav2 clear
   previously occupied cells. An invalid or absent return cannot
   demonstrate that clearance.

The prompts wait for the operator. After each confirmation the diagnostic
waits briefly for scan-time TF and a fresh grid. It checks for the same odom
cells changing from free to lethal and then back to free, and reports any
newly marked cells still lethal at the end. The snapshots show the observed
grid changes across the three phases. The observer does not claim an exact
one-to-one association between a scan and a Nav2 grid update. Ctrl+C aborts
the run and starts cleanup.

The final summary prints the private Pi evidence directory. It contains
`scan_raw.jsonl`, `scan_timing.jsonl`, `local_costmaps.jsonl`, the three
phase snapshots, `local_costmap_experiment.json`, effective parameter
readback, graph and TF records, `qualification.json` and `SHA256SUMS.txt`.
Copy the evidence to the laptop, verify `sha256sum -c --strict SHA256SUMS.txt`
and open `local_costmap_obstacle.svg` to review the three snapshots. Check
`launcher_result.json`, `graph-after-ld19.json` and
`device-owners-after-shutdown.json` in the printed staging directory for
the launcher status, final graph and device release.

**FACT — offline verification scope.** A workstation fixture with
Lyrical and Nav2 1.5.2 exercised the standalone costmap, parameter
readback and the free → lethal → free sequence. NaN and infinity left
the marked cell occupied and an untouched cell remained unknown.
Lifecycle finalization succeeded. The private Lyrical binary exited
with a segmentation fault after SIGINT in the costmap destructor.
Jazzy process shutdown, real scan-time input and the physical obstacle
test await the operator run. Keep `navigation_admitted=false` and
`powered_motion_authorized=false`. The v13 braking defect remains open.

---

## 2026-11-30 — Live Jazzy outcome and continuation

**FACT — operator report.** 772 scans, 771 available input TF; 16 FREE → LETHAL transitions and 11 of those returned to FREE, 5 remained lethal. Board-specific attribution needs raw scan/snapshot review. All lifecycle transitions succeeded through FINALIZED. Costmap hung after SIGINT/SIGTERM and required SIGKILL (exit -9). Overall FAIL, CHILD_SHUTDOWN_NOT_CLEAN. Launcher exit 1, LD19 exit 0, final graph EMPTY, both device ports released. The last log line is “Destroying bond (local_costmap) to lifecycle manager.” Root cause unproven.

Evidence: `/home/elwis/.local/state/sie/evidence/step75_6d_local_costmap_0uslxv__`. Deployment: `/home/elwis/.local/state/sie/deployments/step75_5b_local-costmap-v2.msCWTf`. Published source `4c7a0cfbf3fe16f5ea77025b28878a2f71a5fd67`. Preserve original FAIL. Codex requested evidence copy; completion not confirmed. No new fix published. Next: review the retained files, minimally fix shutdown, verify synthetic target Jazzy process exit and empty graph without sensor/UART/actuator access. Do not repeat physical target test unless regression warrants it. [Current mission and continuation](../handoffs/SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#2026-11-30--apartment-exploration-mvp-continuation-checkpoint).
