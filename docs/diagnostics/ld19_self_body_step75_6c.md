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

## Verified captures and offline replay

**FACT — 2026-11-29.** Both captures contained 60 scans. All eight
evidence files in each manifest matched. Dataset A
`step75_6c_self_body.flNMWy` has manifest SHA-256
`655479f8ac98868688d155adf012d2926fdf7ef9345a921a0c86041f904999d0`.
Dataset B `step75_6c_self_body.DNqVmX` has manifest SHA-256
`3baeff9820c784195159d4163fd5047afc1e458ba3409a3b4892274c2d979a11`.

| Metric | A | B |
| --- | ---: | ---: |
| Total beams | 30,182 | 30,167 |
| Finite input ranges | 23,533 | 25,020 |
| Nearest valid nominal-sector return median | 0.222 m | 0.219 m |
| Median azimuth of nearest return | 177.8486° | 178.2036° |
| Median intensity of nearest return | 248.5 | 248 |
| Empirical envelope candidates | 447 | 415 |
| Provisional suppressions | 170 | 198 |
| Ambiguous candidates retained | 277 | 217 |
| Total beams retained, including invalid inputs | 30,012 | 29,969 |
| Candidate endpoints outside footprint | 39 | 0 |
| Nominal-sector returns beyond 1 m retained | 0 | 34 |

The 39 out-of-footprint endpoints in A are all behind the rear boundary
in `base_link`. Their ranges span 0.240–0.250 m and their X coordinates
span −0.274922 to −0.264981 m. Sixteen rays intersect the nominal column,
but return 29.1–37.8 mm beyond its predicted near surface. The other
23 rays miss the nominal circle. This tail was absent in B and all
39 were retained. The measured source of these returns remains unresolved.

**HYPOTHESIS.** The repeated near-range signature strongly supports a
self-body source. Attribution of individual beams and the three original
occupied map cells remains unverified. Intensity is descriptive and
does not determine membership.

At the historical pose `[0,0,0]`, endpoint counts in 0.05 m neighborhoods
centered on the three reported cells fell from 499 to 329 in A and
from 428 to 230 in B for the first center. The other two centers received
zero projected endpoints in both captures. This is an endpoint comparison.
A separate workstation raster replay passed all 60 scans per dataset,
with original angular indexing and the qualified LD19 offset, into
Karto from SLAM Toolbox 2.10.0. At fixed pose zero and 0.05 m resolution,
both raw and filtered replays produced 48 free and one occupied
footprint cell per dataset. The occupied cell persisted at
`[-0.260739, 0.011210]` m. The other two historical centers were free
in the replay. This is a fresh raster reconstruction using the
workstation's Karto implementation and fixed poses, with no SLAM
scan matching and no retrospective edits to the original map.

## Provisional filter policy

**DECISION — diagnostic scope.** The versioned policy evaluates the
empirical 175–181.5° and 0.215–0.250 m envelope from the actual beam
angles. It masks only in-footprint candidates on rays that intersect
the nominal cylinder, with range at most 0.230 m and signed
measurement-minus-prediction residual +4 to +16 mm. These limits select
the repeatable near cluster while leaving the longer and off-axis tail
available for review. They are diagnostic choices from these captures,
with mounting and measurement uncertainty still unknown. Suppressions
are marked provisional. Ambiguous, nearer, distant and invalid
measurements retain their input values.

The original publisher and `/sie/lidar/scan_raw` are preserved.
The replaceable classifier feeds `/sie/lidar/scan_environment` only in
the opt-in mode. It preserves the original header, indexing, scan
timing and intensities. Each suppression is a NaN at the original
index. Scan and decision journals retain source headers, indexed sector
decisions, raw observations, profile digests and reason codes. The
policy has SHA-256
`ccc7bd4342c0406266ff0ea391759879d57a3ac2c5cfc8672c6228b17025fd9a`.
[Versioned filter policy](../../tools/diagnostics/step75_6c/self_body_filter_v1.json)

Versioned source shows that SLAM Toolbox 2.8.5's Karto raster skips NaN
before ray tracing and its matcher marks NaN invalid. The Nav2 1.3.14
obstacle layer uses `laser_geometry` projection for both marking and
clearing observations. This projection excludes NaN. Nav2's optional
positive-infinity handling can convert infinity to a near-maximum-range
ray and must stay disabled for occlusion testing. The executable
fixture confirmed on local Lyrical that Karto leaves the masked ray
untraced and the loaded laser projection emits only the two original
valid indices. A separate localhost run of the installed workstation
Nav2 1.5.2 obstacle layer enabled marking and clearing. The four checked
cells along the masked ray stayed unknown (255) and both finite control
hits were lethal (254). The Pi launcher verifies target package versions
and runs the fixture against its installed Karto and projection library
before starting LD19. No obstacle layer or planner runs during the
stationary filter trial. Target verification awaits operator execution.
[SLAM Toolbox 2.8.5 raster](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/include/karto_sdk/Karto.h#L5797-L5814) ·
[SLAM Toolbox 2.8.5 matcher](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/include/karto_sdk/Karto.h#L6458-L6467) ·
[Nav2 1.3.14 projection path](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/plugins/obstacle_layer.cpp#L306-L359) ·
[Jazzy laser projection](https://github.com/ros-perception/laser_geometry/blob/jazzy/src/laser_geometry.cpp#L165-L173)

## Stationary filtered integration

Physically disconnect traction power, keep the cart stationary, and leave
the LD19 serial device, ESP32 UART and localhost ROS domain 196 free.
Use the existing reviewed Pi checkout and Jazzy dependencies, including
the installed Karto and `laser_geometry` headers and Boost serialization
development files for the fixture. The launcher reports a missing
dependency or consumer fixture failure before opening LD19.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh self-body-filter
```

Read-only STATUS obtains and pins the Boot ID automatically, verifies
it again before wheel odometry, and the verifier checks it throughout
the trial. The stationary 30-second diagnostic starts a fresh SLAM map
from only the environmental topic, saves the final map and reports
actual footprint cell centers and occupancy at the map's source stamp.
Any occupied, unknown or out-of-map footprint coverage refuses the
trial. Occupancy is never cleared from software based on the footprint.
The test uses the native TF producer shutdown, subscriber draining and
final EOF reconciliation below. Navigation and powered motion remain
disabled. The v13 braking defect remains open.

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
