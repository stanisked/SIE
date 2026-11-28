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
accepting a result. Dynamic localization and physical mapping accuracy
remain unverified until hardware evidence is reviewed.
