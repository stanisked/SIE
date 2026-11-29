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

## V2 offline classification and replay

**FACT.** The original stationary C trial ran with v1 and ended with
`SELF_BODY_FILTERED_FOOTPRINT_REMAINS_BLOCKED`. The recovered laptop copy
verified against 33/33 manifest entries. A and B each verified against
8/8 entries. The replay matched all 309 archived C v1 decision records,
including their source headers and candidate beams. The aggregate report
contains the input, geometry, policy and Karto digests, preservation counts
and full reason distributions. Raw scans and per-beam decision journals
remain evidence files outside Git.
[Machine-readable replay results](ld19_self_body_v2_replay.json)

**DECISION.** V2 is an offline classification policy. It keeps the v1
implementation and recorded outcomes available for regression. It combines
the unchanged nominal ray–cylinder geometry and footprint checks with a
descriptive 0.218–0.225 m range band derived from the nearest A return per
scan (0.220–0.223 m in 1 mm data bins, with two descriptive bins added on
each side). Half the scan's angular increment identifies potential
sampling-edge overlap. Mount, range and beam angle uncertainties remain
unquantified. Neither the band nor angular sampling provides independent
attribution. V2 retains every raw beam and records the original header, beam
index and range, both policy decisions, explicit reasons and digests. The
raw scan makes angles, intensities and all untouched beam values available
for review. V2 has no live publisher or suppression route.
[Versioned v2 policy](../../tools/diagnostics/step75_6c/self_body_filter_v2.json)

| Dataset | Scans | Beams | RAW retained / suppressed | V1 retained / suppressed | V2 retained / suppressed |
| --- | ---: | ---: | ---: | ---: | ---: |
| A | 60 | 30,182 | 30,182 / 0 | 30,012 / 170 | 30,182 / 0 |
| B | 60 | 30,167 | 30,167 / 0 | 29,969 / 198 | 30,167 / 0 |
| C | 309 | 155,401 | 155,401 / 0 | 154,316 / 1,085 | 155,401 / 0 |

**FACT.** A supplied the descriptive range band. The replay verified
preservation of all 39 A out-of-footprint candidates, all 34 B returns
beyond 1 m in the nominal sector, all 135 equivalent C returns and all
33 C nearer or uncertain v1 decisions. V2 classified 151 / 194 / 1,069
A / B / C returns as both nominally intersecting and empirically
consistent, 19 / 25 / 130 as sampling-edge overlap and 50 / 78 / 402 as
empirical-only. It preserved all three groups. Negative regression
fixtures preserve closer obstacles, distant and out-of-footprint hits,
invalid measurements and ambiguous range overlaps. Two synthetic
hypotheses (column and external target) deliberately have the same beam
payload, and the classifier retains both. The A/B/C captures contain no
independently labelled external target within the overlap band. B and C
check preservation outside development; C had already been inspected
during diagnosis.

### Karto cell replay and unknown-cell investigation

**FACT.** The offline raster used the C grid, the observed stationary
zero body pose, the qualified LD19 transform and the exact Karto 2.8.5
`WorldToGrid` and `RayTrace` paths. The pass count includes the extra
endpoint increment for each hit. The counts below show direct hits /
ray visits (passes minus hits). ROS grid indexing remains unchanged.
[Upstream Karto world-to-grid](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/lib/karto_sdk/include/karto_sdk/Karto.h#L4421-L4436)
· [Upstream Karto tracing and occupancy](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/lib/karto_sdk/include/karto_sdk/Karto.h#L6202-L6262)

| Dataset | [35,75] RAW | [35,75] V1 | [35,75] V2 | [34,74] all three variants |
| --- | --- | --- | --- | --- |
| A | 111 / 1,416, free | 40 / 1,246, free | 111 / 1,416, free | 0 / 987, free |
| B | 274 / 608, occupied | 110 / 410, occupied | 274 / 608, occupied | 0 / 84, free |
| C | 1,272 / 3,123, occupied | 433 / 2,038, occupied | 1,272 / 3,123, occupied | 0 / 488, free |
| C with matched mapper pose only | 4 / 10, occupied | 1 / 6, occupied | 4 / 10, occupied | 0 / 2, unknown |

**FACT.** In the original C maps, `[35,75]` was occupied and `[34,74]`
was unknown, with identical first and final grid geometry and cell
values across the recorded first and final maps. Only one scan timestamp
(`1795900545557269174` ns) has a matched mapper pose in the archive. In
fixed-pose replay of that scan, only two rays traversed the unknown cell
and neither hit it. The recorded `min_pass_through=2` requires strictly
more than two passes. In all-scans replay the unknown cell reaches 488
visits despite no direct hits. The C v1 raster removed 839 direct hits in
`[35,75]`, leaving 400 without a nominal intersection and 33 nearer or
uncertain hits. V2 preserves all of these returns.

**HYPOTHESIS.** Insufficient integrated ray coverage explains the
unknown cell consistently with the witnessed scan. The mapper can skip
repeated stationary scans under its recorded 0.5 m travel setting. The
archive lacks the complete integrated scan membership and corrected
per-scan poses, so the live cell history cannot be reconstructed exactly.
The all-scans raster establishes coverage potential at the fixed pose.
No artificial clearing, forced free occupancy or unknown traversal was
used. [Upstream mapper scan intake](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_toolbox_async.cpp#L44-L69)
· [Upstream mapper travel gate](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_toolbox_common.cpp#L756-L815)

**DECISION.** Offline preservation and replay pass. Independent self-body
attribution and live planning remain **INCONCLUSIVE** for v2. The
original live v1 result remains **FAIL**. The minimum follow-up, after
separate operator authorization, is a motor-off control recording with
an independently measured external target overlapping the observed
signature. Preserve the mapper's accepted scan IDs and corrected poses
and include one independently verified clear sightline through the
unknown cell. Navigation admission and powered motion remain disabled.

To reproduce the replay from the repository root, use the verified
upstream Karto source at commit
`ec8f7635dea317b531c419f798f87d90a336f32e`, with a C++ compiler and
Boost serialization. Use read-only evidence directories and a new
private output directory path.

```bash
g++ -std=c++17 -I"$KARTO_SOURCE/lib/karto_sdk/include" \
  tools/diagnostics/step75_6c/karto_cell_replay.cpp \
  "$KARTO_SOURCE/lib/karto_sdk/src/Karto.cpp" -lboost_serialization \
  -o "$KARTO_REPLAY"
python3 -m tools.diagnostics.step75_6c.self_body_replay_v2 \
  --a "$EVIDENCE_A" --b "$EVIDENCE_B" --c "$EVIDENCE_C" \
  --karto "$KARTO_REPLAY" --output "$NEW_PRIVATE_OUTPUT"
```

**NEXT — Step 75.6c.3.** The staged stationary A/B/A2 control uses
an independently surveyed external target and actual mapper-accepted
scan membership. Physical execution is pending separate authorization.
[Setup, launch and preregistered criteria](ld19_independent_attribution_step75_6c_3.md)
