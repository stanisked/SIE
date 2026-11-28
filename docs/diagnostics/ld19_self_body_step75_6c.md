# Step 75.6c — LD19 self-body observation

## Retained live-planning refusal

**FACT — operator report, 2026-11-28.** Preserve the failed run at
`/home/elwis/.local/state/sie/evidence/step75_6c_gw30f42f`. At robot pose
`[0, 0, 0]`, the physical footprint intersected 46 free cells, zero
unknown cells and three occupied cells. The reported occupied centers in
`map`, in metres, were `[-0.260739, 0.011210]`,
`[-0.210739, 0.011210]` and `[-0.260739, 0.061210]`. The run reported
`CURRENT_FOOTPRINT_NOT_OBSERVED_FREE` and
`TF_RECEIPT_COVERAGE_INCOMPLETE:('map', 'odom')`. Retain the separate
earlier LD19 discovery failure as well.
[Live global planning](nav2_live_global_planning_step75_6c.md)

**FACT — operator geometry.** A vertical camera mounting column intersects
the LD19 plane. Its diameter is 0.019 m and radius is 0.0095 m. Its
centre is `[-0.220, 0.0]` m in `ld19_sensor` and `[-0.245, 0.0]` m
in `base_link`. Measurement uncertainty remains unknown. The diagnostic
geometry profile has SHA-256
`8c01150756a9be2e4a10b13e7d8a5af7abd0d2652ce4463b17298b143973ab82`
and binds to the qualified LD19 mount and footprint by digest.
[Diagnostic geometry profile](../../tools/diagnostics/step75_6c/self_body_geometry_v1.json) ·
[Qualified mount and footprint](robot_geometry_footprint_v1.md)

**HYPOTHESIS.** Some occupied observations may be LD19 returns from the
column. A ray along the column centreline predicts the first surface
at 0.2105 m and the nominal angular occlusion is about 4.95°. The three
map cell centers cannot establish beam-level association. Raw range
evidence is required before assigning returns to the robot.

## Bounded stationary capture

From the committed checkout on the laptop, leave traction power
physically disconnected. Keep the wheels and cart stationary, stop other
motion runners and LD19 processes, and leave localhost ROS domain 196 and
both serial devices free. Run after operator authorization.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh scan-capture
```

The existing read-only STATUS implementation obtains the current ESP32
boot ID and checks v15 firmware, READY, zero PWM, no active command, no
fault or latch, and no pending stop. A second STATUS after acquisition
requires the same boot ID and valid state. The diagnostic does not
prompt for `MOTOR-OFF`. It cannot measure whether traction power is
physically connected. It starts no wheel, mapper, planner or command
publisher. LD19 runs with the qualified arguments on the existing overlay.

The observer allows up to 12 seconds for LD19 readiness and up to another
12 seconds for 60 scans. The capture uses the original subscriber and
checks the LD19 publisher identity throughout. The private evidence
directory includes:

- `scan_raw.jsonl` with original stamp fields, frame, indexed ranges and
  available intensities, angles, limits, scan timing and host receive
  stamps. Strings `NaN`, `+Inf` and `-Inf` encode nonfinite values.
- `self_body_comparison.json` with nominal ray intersections, beam
  direction relative to the column axis, signed range residuals, per-beam
  repeatability, and neighbouring returns outside the nominal sector.
  A nearer or farther return stays in the evidence. The comparison
  assigns no surface membership and sets no acceptance tolerance.
- The geometry profile, STATUS records, LD19 readiness, final observer
  inventory, qualification and checksum manifest. The separate private
  deployment records the LD19 process, final empty-graph check and serial
  release check.

Verify the printed evidence directory's `SHA256SUMS.txt`. Return the
qualification and the comparison, with the raw scan journal available
for independent review. Host ROS stamps retain the established driver
provenance. Physical LD19 acquisition time remains unknown.

## Proposed processing after raw evidence review

**PROPOSAL.** Once repeated raw scans establish direction and range
agreement, review a versioned tolerance profile derived from per-beam
scatter, beam spacing and uncertainty of the column and mount survey.
Reject ambiguous matches and preserve nearer obstacle returns. If a
nearer external return falls within the uncertainty interval, the
filter must keep it or report the ambiguity. Preserve `/sie/lidar/scan_raw`
and publish a separately identified environmental scan from an opt-in,
replaceable preprocessor. Preserve header, frame, beam indices, angles and
original valid non-self returns. Journal each suppressed beam index,
reason, matching-policy identity and geometry digest. Refuse calibration
or frame mismatches. Do not clear existing cells based on footprint
intersection. Leave unseen and occluded space unknown.

The candidate invalid encoding for a confirmed self-return is NaN at
its original index. Versioned source review shows SLAM Toolbox 2.8.5's
Karto occupancy ray tracer skips NaN before ray tracing and its scan
matching lookup marks it invalid. Nav2 1.3.14's normal LaserScan callback
projects via `laser_geometry`, whose finite range comparisons exclude
NaN. Nav2's optional `inf_is_valid` callback can convert positive
infinity to just below maximum range. Do not use positive infinity or a
maximum-range value to encode body occlusion. An isolated fixture using
the installed Pi packages must still verify that the encoding creates
neither an occupied hit nor a clearing ray before consumer integration.
The current global costmap is static-layer-only. A later filter trial
would rebuild a map from filtered observations rather than edit the
retained map. The planner still refuses occupied or unknown footprint
cells. No filter or remapping is enabled by this change.
[SLAM Toolbox 2.8.5 occupancy ray tracing](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/include/karto_sdk/Karto.h#L5797-L5814) ·
[SLAM Toolbox 2.8.5 matching lookup](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/include/karto_sdk/Karto.h#L6458-L6467) ·
[Nav2 1.3.14 obstacle layer](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/plugins/obstacle_layer.cpp#L310-L359) ·
[Jazzy laser projection](https://github.com/ros-perception/laser_geometry/blob/jazzy/src/laser_geometry.cpp#L165-L173)

## Independent TF receipt investigation

**FACT.** The failed version retained native TF receipts and scan-header
lookups. Its set of exact TF header stamps observed by the Python
subscriber existed only in memory. That source schema cannot recover
the unmatched `map → odom` stamps from the refusal, native journal or
scan timestamps. The private Pi artifacts were unavailable locally. A
difference in DDS delivery, queue progress at shutdown or another cause
remains unresolved for the original failure.

The updated diagnostic stops the TF producers and relay first. The
observer spins to a bounded quiet period while the native subscriber
continues reading. It then requests bounded native executor draining,
requires a clean process exit and a terminal receipt-count footer, and
reconciles the closed journal through EOF. It retains exact missing,
native-only and unattributed edge timestamps in `tf_receipt_coverage.json`
and records the observer phase and receipt time for missing samples.
A missing receipt after both drains and a valid EOF indicates an
observer/native delivery difference in the recorded windows, with no
claim about its middleware cause. Missing or incomplete drains and
truncated journals are explicit failures. Existing message-level TF
authority and observer-coverage refusals still apply. The capture
command above starts no TF producers and does not repeat the live
planning trial.

Navigation admission and powered motion remain disabled. The v13
braking defect remains open.
