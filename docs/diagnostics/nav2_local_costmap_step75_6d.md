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

## Historical physical procedure

Keep traction power physically disconnected and the cart stationary
throughout. Stop any process using either serial device or ROS domain 196.
Use the existing baseline Pi checkout and the tested LD19 driver overlay.
The launcher discovers and validates the ESP32 boot ID through read-only
STATUS and verifies continued boot identity and stationary wheel odometry.

The original run used this command from the laptop checkout. Use the
synthetic shutdown procedure below to verify the fix.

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

## Original live result and evidence review

**FACT — original result retained as FAIL.** The copied run
`/home/elwis/.local/state/sie/evidence/step75_6d_local_costmap_0uslxv__`
passed all 32 manifest entries. Manifest SHA-256 is
`948ff127d5f348524d33ab5e25193c2e4cb42ffe2ebe00bea0add967351aa564`.
The costmap reached lifecycle FINALIZED. It survived SIGINT and SIGTERM
and exited with status −9 after SIGKILL. The launcher exited 1. The
source was `4c7a0cfbf3fe16f5ea77025b28878a2f71a5fd67`. The operator reported that the
ROS graph was empty after full shutdown, both serial devices were
released and LD19 exited 0. The operator's deployment record is
`/home/elwis/.local/state/sie/deployments/step75_5b_local-costmap-v2.msCWTf`.

**FACT — scan and grid review.** The run contains 772 raw scans, 771 with
scan-time TF available. All 851 recorded wheel odometry estimates have
zero X, Y and yaw. The three snapshots share an odom grid with 0.05 m
cells. Projecting finite in-range returns with the staged mount and
stationary pose showed the following:

| Observation | Baseline +0–5 s | Placed +47.11–55 s | After REMOVED +77.584824 s |
| --- | ---: | ---: | ---: |
| Scans with available TF | 48 | 77 | 3 |
| Scans with the near frontal surface | 48 | 77 | 0 |
| Approximate X of the near surface in odom | 0.582 m | 0.583 m | — |

Times are relative to the baseline prompt. The near endpoints span about
0.40 m laterally. Across all three snapshots the nine corresponding
flat row-major cell IDs were 2850, 2930, 3010, 3090, 3170, 3250, 3330,
3410 and 3411. Eight were lethal in the baseline and one was unknown.
All nine were lethal with the board in place and free after removal.
The median near-zero-azimuth return moved from about 0.81 m to about
1.99 m from the LD19. The 16 original free → lethal cells, including
the 11 that later cleared and the five that stayed lethal, are disjoint
from this surface. All 16
had projected endpoint support before the `PLACED` label. The evidence
does not identify the specific source of every unrelated cell change.

**HYPOTHESIS — board attribution.** The location, width and disappearance
of the frontal surface are consistent with the board. The surface was
already visible when the baseline was captured. These observations
support board removal and clearing. They leave baseline-to-placement
attribution unverified.

## Shutdown correction and synthetic Jazzy test

**FACT — source review.** Nav2 1.3.14 deactivates the plugins and joins
the map-update thread. Its cleanup joins the sensor worker and clears
costmap and TF state, leaving the worker executor and callback group
owned until object destruction. The last recorded bond message is emitted
before the code checks whether a bond exists. The standalone costmap has
no bond creation call. The message does not locate the original Pi stall.
[Costmap lifecycle](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/src/costmap_2d_ros.cpp#L312-L364)
· [Nav2 bond teardown](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_util/src/lifecycle_node.cpp#L115-L143)

**DECISION — diagnostic correction.** Link the existing Nav2 library
into a small standalone executable. After the stock cleanup joins the
sensor worker, detach its callback group and release both the executor
and group while the ROS context is active. Keep the existing lifecycle
transitions, costmap configuration, signal handling and escalation bounds.
Require first-signal process exit code 0. Any error, escalation or crash
remains a failure.

**FACT — workstation verification.** On Lyrical with Nav2 1.5.2, the
stock executable crashed during callback-group destruction. Merely
destroying the costmap before context shutdown also crashed. After
explicit group detachment and release during cleanup, the executable
passed the synthetic scan checks, reached FINALIZED, exited 0 after
SIGINT and left an empty ROS graph. The precise mechanism of the
original Jazzy hang remains unconfirmed.

Run only the synthetic verification on the Pi from the reviewed laptop
checkout. It uses local ROS domain 198, the installed Jazzy Nav2 1.3.14,
synthetic TF and synthetic LaserScan. It starts no hardware driver and
does not open UART or an actuator interface.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh local-costmap-shutdown
```

The command prints the evidence directory. Look for `result: PASS`,
`signals: ["SIGINT"]`, `exit_code: 0`, `final_graph: EMPTY` and
a successful FINALIZED transition in `shutdown_probe.json`. The
directory also includes the build log, executable digest, graph
inventories and manifest. Keep
`navigation_admitted=false` and `powered_motion_authorized=false`.
The v13 braking defect remains open.


[Current mission and continuation](../handoffs/SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#2026-11-30--apartment-exploration-mvp-continuation-checkpoint)


## 2026-12-01 — synthetic shutdown defect closure

**FACT — operator-reported Pi Jazzy result.** The synthetic regression
at source `8b9c421d9491085c33c7f0087d5b708fce3b4630` passed on domain 198.
The operator supplied the complete result and 15/15 successful strict
manifest check lines from
`/home/elwis/.local/state/sie/deployments/step75_5b_local-costmap-shutdown.pjzs7u/shutdown-evidence.AhnwuY`.
The phase costs were 0, 254, 254, 254 and 0, with untouched cells 255 in
every phase. All five transitions succeeded through FINALIZED. The
process exited 0 after SIGINT alone, with an empty final graph and no
refusal reasons. Verification here used the supplied terminal output.

**DECISION — close the standalone shutdown defect.** Preserve the
original physical FAIL and its evidence. The copied evidence supports
clearing the board-like surface after removal. It leaves board
insertion unverified. Continue with the recorder-only Controller Server
diagnostic. [Step 75.6e](nav2_controller_step75_6e.md)
