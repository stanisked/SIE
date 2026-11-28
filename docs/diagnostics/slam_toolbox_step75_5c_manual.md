# Step 75.5c — Manual Motion Mapping

**PROPOSAL — prepared for a separately authorized Pi run.** Establish
whether the current cart can maintain localization and increase observed
occupancy-map coverage while an operator moves it slowly by hand. Reuse
the [qualified stationary graph](slam_toolbox_step75_5a.md#step-755b-stationary-motor-off-qualification)
with the existing LD19 driver, read-only wheel adapter, Jazzy SLAM
Toolbox 2.8.5, qualified static geometry, startup STATUS and native
message-level TF attribution. The manual mode accepts valid nonzero wheel
odometry during the operator-marked movement phases. It keeps the firmware, mapper
configuration, calibration and wheel parameters at the qualified baseline.
Navigation admission and powered motion remain disabled. The v13 braking
defect remains open.

## Operator protocol

Use the [live graph prerequisites](slam_toolbox_step75_5a.md#step-755b-stationary-live-motor-off-runbook).
Physically disconnect traction power. Keep competing motion runners off,
and verify exclusive access to the LD19 serial device and ESP32 UART.
Choose a clear indoor area with observable walls or corners and a short
forward segment ending where a slow turn can expose new surfaces. A small
forward roll of one or two metres and an approximately right-angle turn
are suitable examples if the available space permits. Choose the route
by inspection and keep the cart under the operator's control.

From the committed SIE checkout on the laptop, obtain fresh, read-only
STATUS with the cart stationary. Use the actual verified boot ID for this
run. An unexpected boot requires review before accepting it.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh status
read -r -p 'Verified ESP32 boot ID: ' VERIFIED_BOOT_ID
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh manual "$VERIFIED_BOOT_ID"
```

The interactive launcher verifies ROS domain 178, starts the existing
sensor-only LD19 node, checks STATUS again and starts the read-only
odometry adapter and mapper. Confirm `MOTOR-OFF` at the prompts.

1. **Stationary start.** Keep the wheels still while the diagnostic
   captures the initial map, a mapper pose, and at least two seconds of
   fresh stationary odometry. Wait for the `GO` prompt.
2. **Forward.** Type `GO` and roll the cart forward by hand along the
   planned segment. Stop before typing `TURN`.
3. **Turns.** After `TURN`, make the planned slow turn or turns. Continue
   a short distance into the newly observed area if the route permits.
   Stop fully before typing `DONE`.
4. **Stationary finish.** Keep the wheels still until the diagnostic
   receives a fresh final map and two seconds of stationary odometry.
   The launcher shuts down its graph and checks UART release. If the test
   is interrupted, stop the cart by hand immediately. Ctrl+C aborts and
   preserves the evidence available at that point.

The capture allows 30 s to establish the stationary baseline, 60 s for
GO, up to 90 s for each movement phase, and up to 20 s for the stationary
finish. The operator sets the physical distance, turning direction and
indoor motion bounds.
Map and scan headers remain unchanged. Physical LD19 acquisition time
remains unknown.

## Evidence and practical review

The diagnostic retains the existing qualification JSON, raw UART journal,
scan-time lookup journal, endpoint discovery log, native TF receipts,
graph inventories, mapper logs and checksums. It additionally records:

| File | Evidence |
| --- | --- |
| `manual_phase_events.jsonl` | Stationary, forward, turn and finish markers, with host times and the last observed odometry stamp |
| `manual_odom_trajectory.jsonl` | Original `odom → base_link` stamps, position, orientation and twist |
| `manual_map_trajectory.jsonl` | `map → base_link` lookups at original scan stamps, with phase |
| `manual_mapper_poses.jsonl` | Original SLAM pose stamps, pose and covariance |
| `manual_map_evolution.jsonl` | Map timestamps, geometry, origin, occupancy counts and known area |
| `initial_occupancy_grid.json`, `final_occupancy_grid.json` | Stationary start and fresh stationary finish grids, with full cells and origins |

A completed run requires observed forward odometry and yaw motion in
their respective phases, scan-time map connectivity in both motion
phases, a motion-phase mapper pose with the same original scan stamp,
and a positive change in known cell count at the same resolution.
This is a practical mapped-coverage indicator. Review the initial and
final grids and trajectories together against the operator's route.
Report input-TF misses, full-chain startup misses and later misses
separately. TF-filter drop log events and scans without a verified
pose are distinct observations. Review encoder continuity, unchanged
boot identity, TF authority, clean shutdown and UART release before
accepting a result. Read the recorded hardware result and its
applicability limits below.

## Step 75.5c manual mapping qualification

**DECISION — 2026-11-28.** Close the one-route indoor trial as
`SLAM_TOOLBOX_LIVE_MANUAL_MAPPING_QUALIFIED`. Preserve the stationary
qualification and all earlier failed runs.

**FACT — evidence integrity.** The operator ran the requested strict
checksum verification on the Pi and returned the per-file output.
`SHA256SUMS.txt` matched the supplied SHA-256
`7a1b318d7dfe43b479e67400ae3afdda14ae614b271a327485770af5b36a974a`.
All 30 files listed in the manifest passed individually. The primary
directory is `/home/elwis/.local/state/sie/evidence/step75_5a_w1gh2dc1`.
The deployment directory is
`/home/elwis/.local/state/sie/deployments/step75_5b_manual.Qo1OnA`.
The checkout used for this review had no direct access to the private Pi files.

**FACT — operator-reported result.** The trial passed and completed all
manual phases on ESP32 v15 boot `7A7CCC47B809524B`. The operator reported
approximately 2.5 m of forward motion followed by an approximately
90° left turn with a small translation.

| Observation | Result |
| --- | --- |
| LD19 scans and scan-time input TF | 1435 scans. Input TF available for 1435/1435. |
| Full map chain | 1422/1435 overall and 1113/1113 during movement. All 13 misses preceded the first attributed map TF. |
| Trajectory and wheel samples | 1357 odometry poses, 1422 map-frame poses, 1347 forwarded wheel transforms |
| Mapper output | 29 map messages, two verified scan-stamped mapper poses including one during movement |
| Observed map coverage | 1187 → 3790 known cells at 0.05 m. Increase of 2603 cells or approximately 6.51 m². |
| TF authority | One verified message-level publisher GID per edge |
| Refusals and cleanup | No refusals, clean shutdown, UART released |

| Trajectory quantity | Odometry frame | Map frame |
| --- | ---: | ---: |
| Forward path length | 2.460 m | 2.5894 m |
| Forward endpoint X | 2.4574 m | 2.5179 m |
| Forward endpoint Y | 0.0950 m | −0.0321 m |
| Forward endpoint yaw | 5.12° | 3.12° |
| Final X | 2.6338 m | 2.7029 m |
| Final Y | 0.3469 m | 0.2136 m |
| Final yaw | 89.51° | 87.51° |

Both trajectories stayed unchanged in the final stationary phase. The
operator's route description agrees qualitatively with both trajectories.
Path length and endpoint displacement describe different quantities.

**FACT — applicability.** The trial demonstrates functional mapping and
localization over this manually moved route. Absolute physical accuracy
remains unverified. Map-frame trajectory samples are scan-time TF lookups.
Only two matched mapper pose publications were verified. The 44
queue-full log events do not provide an exact scan-loss count. Physical
LD19 acquisition time remains unknown. Navigation admission and powered
motion remain disabled, and the v13 braking defect remains open.
[Step 75.6 Nav2 preparation](nav2_motor_off_preparation_20261128.md)
