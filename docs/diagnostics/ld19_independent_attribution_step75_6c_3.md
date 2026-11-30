# Step 75.6c.3 — Independent self-body attribution and mapper integration

**DECISION — 2026-11-30.** Suspended for the previous hardware configuration
after the operator redesigned the LD19 mount. The setup and commands below
are historical. [Revised mount qualification](robot_geometry_footprint_v2.md)

**DECISION.** Prepare one stationary, motor-off A/B/A2 control. The
mapper consumes the unchanged LD19 raw scan. The diagnostic receives
read-only wheel telemetry and writes evidence. It runs no planner or
controller, changes no production parameter and enables no suppression.
Physical execution requires separate authorization and physical traction
power disconnection. Keep the cart stationary from setup through shutdown.

## Physical setup

**FACT.** In `ld19_sensor`, +X is forward, +Y is left and the scan is
0.222 m above the floor. The nominal camera column has center
`(-0.220, 0)` m and radius 0.0095 m. The nominal positive-Y tangent has
azimuth 177.525°. Capture C's reported 218–223 mm returns are inside the
descriptive v2 band of 218–225 mm. The operator must independently survey the
actual surfaces for this experiment.
[Qualified geometry and existing evidence](ld19_self_body_step75_6c.md)

1. On a level floor, mark the drive-axle midpoint and the body X axis.
   Register the level and orientation of the actual LD19 scan datum at
   height 222 mm. Use calipers and a rigid jig referenced to the datum
   for the small dimensions below. A floor tape can locate the axle and
   the distant witness surface. Put witness marks on the floor to detect
   inadvertent cart movement. Record the registration error.
2. Use a narrow, vertical matte face perpendicular to the LD19 X axis.
   Place it **on the column's left (+Y) side**, with the face toward
   the sensor. Nominal surveyed face coordinates are **X = −221.0 mm,
   Y = +10.7 to +17.0 mm** in `ld19_sensor`. Span floor heights
   approximately 211–233 mm. Put any stand or clamp outside the scan
   plane and remove measurement aids from the field. Verify the face
   projection, radius and position of the real column, and positive
   clearance from the column and other installed hardware. Include
   face alignment, datum error, placement repeatability and column
   measurement uncertainty in the declared worst-case survey error.
   For the example geometry, an uncertainty of 0.25 mm per coordinate
   or radius gives guaranteed centerline azimuths 175.67–177.16°
   and a conservative lower ray-clearance bound of roughly 0.13 mm.
   The nominal ranges are approximately 221.26–221.65 mm.
3. Independently check the right-rear sightline through the historical
   C cell. In the starting `base_link` datum, the ROS cell center was
   **(−247.75, −36.16) mm**, with half extent 25 mm per axis. From the
   LD19 scan origin this is **(−222.75, −36.16) mm** at **189.22°**.
   Follow that line at the 222 mm scan height with a removable straight
   sighting jig. Inspect all installed hardware along it. The nominal
   lateral clearance from the column surface is about 26 mm.
   Identify and measure the first existing unobstructed background
   surface on that line, at a range of 0.26–2.0 m. Verify visibility
   over the adjacent sampling interval and leave the background
   unchanged in A, B and A2. Remove the jig before capture. Keep the
   target separate from this sightline and the background unchanged.
   Record the measurement method, uncertainty and any reference photo
   identifiers. A visual impression alone is insufficient to label
   the path as clear.
4. Mark the target's location and remove the target and any part of
   its fixture intersecting the scan plane. Keep the cart, background
   and settings fixed across all three phases. Stand outside the
   relevant beams before typing the phase label.

**FACT — angular feasibility check.** A metadata-only check of C's
beam angles with the example survey above found guaranteed target
centerlines in 309/309 scans and a sample interval spanning both the
target face and nominal column tangent in 138/309. This calculation
used angles only. A straddling interval is a sampling ambiguity
control. Its center may fall on the column, and the interval says
nothing about physical LD19 beam divergence or return selection.
Such a beam cannot independently establish target membership.

**BLOCKED conditions.** Stop before capture if the actual hardware
obstructs either path, the survey cannot bound clearance, or the
guaranteed face misses the empirical band. If the narrow clearance
cannot be verified, the simplest follow-up is a wider target farther
outboard at the same range. Report that as a centerline-only challenge.
An independent calibrated fixture or another observation angle is
needed to identify ambiguous edge returns. Retain the unknown cell
and all ambiguous returns.

## Operator launch and labels

After independent review and explicit hardware authorization, use the
published checkout on the laptop. The existing Pi Jazzy baseline and
LD19 overlay must be available. Keep both serial devices exclusive
and domain 196 empty. The native reader needs the installed Jazzy
SLAM Toolbox 2.8.5 Karto library and headers, Boost serialization,
Eigen3 and TBB development files. The launcher validates the setup
and builds before enabling LD19. It discovers the ESP32 boot ID via
read-only STATUS and keeps the existing boot, wheel and TF guards.
Traction power stays physically disconnected. No motor confirmation
or Boot ID input is required.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh self-body-attribution
```

When prompted, enter one JSON line with **actual measured** values.
The values below specify the geometry of a feasible example. Replace
the method and background reading with the physical survey results.
A true verification flag records the operator's observation. Supply
`false` if it cannot be verified.

```json
{"target_x_m":-0.221,"target_y_m":[0.0107,0.017],"target_z_floor_m":[0.211,0.233],"column_xy_m":[-0.220,0.0],"column_radius_m":0.0095,"survey_uncertainty_m":0.00025,"registration_uncertainty_m":0.003,"sightline_range_m":0.55,"sightline_uncertainty_m":0.008,"sightline_verified":true,"target_clearance_verified":true,"baseline_target_removed":true,"survey_method":"Replace with actual datum, instruments and photo references","target_surface":"Matte card"}
```

- **A.** Starts with the independently confirmed target absent. This
  label includes mapper startup so the first accepted scan is captured.
  Keep the cart still through the eight-second stable acquisition.
- **B.** At the prompt, insert the measured target into the marked
  location. Withdraw your hands and type `B`. After one second of
  settling the recorder collects eight seconds without moving the cart.
- **A2.** At the prompt, remove the target and restore the surroundings
  to A. Withdraw your hands and type `A2`. The same settling and
  acquisition apply. Wait for the snapshot and shutdown. Type `ABORT`
  at either label prompt to stop. Each transition waits at most 60 s.

Phase boundaries use host ROS time and are recorded alongside host
monotonic time. Scans retain original driver stamps and separate
receipt times. The recorder excludes installation and removal intervals
from target comparison and keeps their raw records. Beam indices refer
to the original scan array. Physical acquisition time remains UNKNOWN.

## Preregistered acceptance

**DECISION — physical contrast.** Each phase needs at least 20 scans
with a guaranteed target centerline and at least 10 scans with an
edge-straddling sampling interval. The existing background sightline
must agree with the independent range survey in at least 80% of each
phase, and the nominal baseline signature must be present in at least
80% of scans in both A and A2. At guaranteed clear centerlines the
recorded return must lie in 218–225 mm and agree with target geometry
within 3 mm plus the declared survey bound. At least 80% of eligible B
scans and at most 20% of eligible scans in each A baseline may meet that
comparison. The 3 mm diagnostic allowance is not a calibrated sensor
uncertainty or a live suppression threshold. Straddling bins remain
ambiguous even if their range or intensity changes. A missing contrast
or lack of edge coverage is reported separately. A positive contrast
shows that an external target can produce the same range signature
on physically clear centerlines. It cannot establish attribution of
every historical reflection.

**FACT — mapper evidence route.** The existing Jazzy
`/slam_toolbox/serialize_map` service saves the in-process pose graph
and dataset while holding the mapper mutex. The native reader
enumerates `GetAllProcessedScans()`, the same scan set used to
generate SLAM Toolbox occupancy grids. It verifies corresponding
dataset membership and writes the mapper ID, native time, final
corrected body and sensor poses, and odometric pose. Karto stores
time as floating-point seconds. Each stored value must identify
exactly one original integer LD19 source timestamp in this run.
Missing or colliding matches refuse analysis. Subscriber receipts and
`/pose` samples do not establish membership. No code is injected
into the installed mapper.
[Serialization callback](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_toolbox_common.cpp#L958-L982)
· [Occupancy input](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_mapper.cpp#L60-L72)

**DECISION — coverage.** Verify the actual 0.5 m travel parameter,
the approximate travel gate and the recorded Karto occupancy
thresholds by readback. Transform the physical historical C rectangle
into the new map through the initial accepted pose and expand it by
the surveyed registration bound. Record the new ROS cells covering
it and the Karto lattice index of the world center separately.
Rasterize only native accepted scans with their final corrected poses
using Karto's own ray tracer. For each surveyed cell report passes,
visits and endpoint hits per accepted mapper ID. Compare the resulting
ROI values to the published cells. The published map geometry and
data must agree across the snapshot bracket before attributing its
state to that snapshot.

**HYPOTHESIS to challenge.** The unchanged stationary travel gate
makes one accepted initial scan likely. In the 2.8.5 approximate
path it rejects squared displacement below `0.8 × 0.5²` after the
startup and time gates. If the verified sightline exists, exactly one
scan is accepted, at least 20 additional observations after the
initial timing gate have valid input TF, and the ROI center has one
or two passes, zero hits and remains unknown in both raster and map, the stationary
undercoverage mechanism is reproduced. If the map or geometry
differs, or coverage is sufficient for a free cell, report the actual
counts and keep the historical cause inconclusive. The service
snapshot shows acceptance; it cannot identify which private DDS or
upstream gate rejected every absent scan. A new map's indices may
differ from C.
[Upstream travel gate](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_toolbox_common.cpp#L756-L815)

The private evidence directory contains the raw and phase journals,
survey input, parameter readback, mapper archive pair, accepted ID and
pose records, the before/after maps, Karto ray journals, assessment and
existing graph, shutdown and UART evidence, with a checksum manifest.
Preserve it even for BLOCKED, FAIL or INCONCLUSIVE. Admission flags
stay false. No revised classification or clearance follows automatically.
