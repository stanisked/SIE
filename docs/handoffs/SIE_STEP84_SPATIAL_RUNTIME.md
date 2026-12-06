# Step 84.1–84.2 · Nonblocking spatial runtime and coherent World State

Baseline fc9bb440b51e483970ad982b20641fef19ddeb5a. Executable
aef2341f9ef0a6ba874e2bb0f2cf235856db104a. Source audit
../step83-navigation-consistency-audit/REPORT.md relative to the repository.
The seventh, eighth and ninth physical mission outcomes remain
PASS / OPERATOR_CANCELLED, EXPLORATION_INCOMPLETE. The ninth trial recorded
a 2.792 s odom callback gap with 24 encoder transactions proceeding and
stopped at the distinct spatial support refusal for [75,73].

## Implementation and ownership

The Spatial Experience policy runs its departure scoring and sweeps in a
spawned, analysis-only process. The work item is an immutable observation
with a generation, map content revision, stamped map/odom poses, costmap
content, recovery/authority state and immutable history. The child receives
no ROS node, actuator handle or UART lease. There is one outstanding
evaluation and no queue of past goals. World State Manager and UnifiedUart
keep their existing sole-writer and execution roles. The baseline NavFn
mission path without Spatial Experience retains its existing policy.

The ROS owner checks the selected exit against current footprint support,
obstacles, continuity, pending recovery and the execution epoch. A changed
publication stamp or an unrelated map change alone does not discard an
otherwise supported result. Cancellation is polled before strategy work.
The child terminates separately from actuator STOP and cleanup.

Encoder observations retain the original UART receive and ROS stamps. The
ROS side assembles map and odom at one actual encoder timestamp and checks
the odom pose against the matching encoder estimate. While newer TF is
assembling, the last complete pair can be used within the existing 350 ms
freshness window in both clocks. Broken encoder continuity, invalid
feedback, confirmed TF authority changes/conflicts and expiry invalidate
the old evidence. Fresh data after a stop must still meet the existing
post-STOP timestamp requirement. At a stop, advancement of encoder travel
past a cached position waits for a coherent pose at the current position.

During active Spin with an older coherent pair, the sweep uses an additional
envelope derived from accumulated encoder travel, yaw and the deployed
firmware's protected wheel-rate envelope over the outstanding sample
interval. It neither propagates the map pose forward nor enlarges the
stopped-footprint exception. The calibrated Step 82 base erosion and
UNKNOWN handling remain. A recent raw scan with exact scan-time input TF
and a fresh local costmap are independently checked where Step 82 requires
obstacle support. Diagnostic callback receipt order and the latched audit
timeout do not certify whether Nav2 processed a scan. The runtime keeps
original scan, TF and grid timestamps and journals the recorded predicate
when spatial support is unavailable.

Production firmware, traction, calibrated geometry, SLAM/Nav2 parameters,
R44 STOP/settle, execution ownership, Step 78 recovery, RETURN orientation
and maneuver completion tolerances all remain at their accepted settings.

## Host regression and timing evidence

185 passed, four skipped. The focused run used ROS 2 Lyrical with isolated
localhost DDS, a mock ESP32 transport and the verified ninth-mission
geometry. For the timing comparison the same work ran inline and in the
child with an added 650 ms CPU workload. This recreates the ninth-mission
callback dependency. It does not measure a Pi or rerun the old physical
mission.

| Metric | Inline baseline | Process candidate |
|---|---:|---:|
| Compute time | 1,340.1 ms | 1,379.2 ms |
| Largest odom callback gap in the comparison | 1,373.3 ms | 173.6 ms |
| Largest raw scan callback gap | 1,361.7 ms | 180.4 ms |
| Largest gap between verified same-stamp map pose observations | 1,488.8 ms | 180.4 ms |
| Largest gap between verified scan-time odom TF observations | 1,489.4 ms | 180.4 ms |
| Encoder feedback samples during computation | 13 | 13 |
| Injected operator STOP to confirmed mock STOP | 1,215.4 ms | 120.8 ms |

In a separate integrated case the actual async strategy approved a
synthetic reverse departure in 209.3 ms. The authorized snapshot was
114.9 ms old and the simulated costmap 25.4 ms old. A scripted DDS
FollowPath action exercised the production supervisor and UnifiedUart.
49 targets were acknowledged. STOP epoch 4 and a stopped x of −0.2967 m
were confirmed for the −0.300 m goal. Coverage includes delayed and
expired transforms, loss of authority, discontinuity, obstacle changes,
operator cancellation, and rejection of an old execution epoch.
[Machine-readable timing evidence](../diagnostics/step84_1_2_timing.json)

## Targeted Pi Jazzy verification

Pi declined unattended SSH. Actual native plugin execution of this
candidate remains OPEN. This verification uses a separate localhost
ROS domain and mock UART exclusively. Use an unused Pi domain in
place of 198 if needed.

```bash
SIE_PI_SSH_TARGET=elwis@piecake.local bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step84
```

The runner uses native State Lattice and RPP with synthetic scans and
encoder feedback. Its runtime case obtains a goal from the Step 84
strategy process, submits native ComputePathToPose and FollowPath,
checks accepted mock CVEL, spatial completion and STOP, and collects
an independent DDS inventory after the probe exits. If the ninth
evidence remains on the Pi, the runner also includes the recorded
DDS timing comparison. The printed evidence package contains the
native exit, applied parameters, comparison, and SHA-256 manifest.

## Graphify provenance

Rebuilt with Graphify using a clean git archive of
aef2341f9ef0a6ba874e2bb0f2cf235856db104a. The code extraction contains
10,024 nodes and 27,386 edges. SHA-256
60ffd96b50bee98c3953214318c01987e58a785acbe8777c0d0f849c1af1a6df.
The local graph is
../graphify-step84-aef2341f9ef0/source/graphify-out/graph.json relative
to the checkout. The extractor reported 21 historical partial parses,
outside these changes. The worker boundary and TF join were also
reviewed in the source.

## Remaining scope

The coherent join addresses a source of missed decisions and transient
observation refusals. It does not resolve the ninth-mission geometric
stop at [75,73], the overshoot / completion contract, or the RETURN
orientation. Those belong to Steps 84.3–84.5. Physical coverage and
physical stopping remain unverified for this candidate. No tenth
physical mission was initiated.

## Archived checkpoint before FCaJn9 review · 2026-12-06

**FACT — software candidate published; native acceptance OPEN.** Step 84.1–84.2 executable `aef2341f9ef0a6ba874e2bb0f2cf235856db104a`; preceding documentation HEAD `becdcc2d0ea3b98a2a05a9cf9e058272383bd314`. Host Lyrical: 185 PASS / 4 SKIP, mock UART. Strategy process separation reduced the measured maximum odom receipt gap from 1373.3 to 173.6 ms and mock STOP acknowledgement from 1215.4 to 120.8 ms. These are host fixture results, not physical stopping measurements. The original seventh, eighth and ninth missions remain PASS / OPERATOR_CANCELLED, EXPLORATION_INCOMPLETE. Step 83 audit identified ROS callback starvation during strategy calculation and separate geometric/continuation failures. No tenth mission has started.

**NEXT — resume here.** Reconcile the laptop checkout with the published branch without overwriting local work. With traction power disconnected, run the focused Step 84 native Jazzy verification on Pi using the previously working SSH target `elwis@100.70.100.29` (mDNS `piecake.local` failed previously). Review the checksummed evidence and independent DDS teardown before acceptance. Then address Step 84.3 intermediate maneuver continuation from measured SE(2), Step 84.4 return to actual visited SE(2), and Step 84.5 boundary UNKNOWN [75,73] with independent local evidence, without rewriting the map or weakening collision/STOP protection. Do not start mission 10 before these evidenced defects are resolved and native validation reviewed. Preserve firmware Step 79.1, traction, calibration, existing SLAM/Nav2 parameters, ARCH-014 and single execution authority. No powered movement is authorized by this documentation checkpoint.

### Historical Step 84.1–84.2 command

From the repository on the laptop, first reconcile Git HEAD with the published checkpoint (documentation-only commits may follow the executable). Use isolated ROS domain 198 and disconnected traction power.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step84
```

Preserve the printed evidence directory and SHA-256 manifest. The local Step 83 REPORT.md and dependency.svg are referenced by the previous handoff; their bytes were not independently inspected in this documentation session. The published timing artifact and Graphify provenance remain unchanged; no new extraction or tests were run for this checkpoint.

### Recovery journal continuation · 2026-12-05 / 2026-12-06

This is a journal-ready recovery record, not a backup of Pi data. The local
engineering audit and original evidence are not embedded in this repository.

- Step 81.2 native Jazzy acceptance: evidence
  `/tmp/sie-jazzy-goal-recovery.9IL0Hv`, laptop copy
  `$HOME/SIEE_evidence/sie-jazzy-goal-recovery.9IL0Hv`. 53/53
  manifest entries, 117 PASS / 4 SKIP, 2/2 teardown tests, both exit 0.
  Manifest SHA-256 `40b934ab75ff17ba02628fcfc4c37c1284769cc485334488ce7e114657b46cad`.
  Source `a0ac2443ea5255ec76737973ea04a4d18914a500`. Mock UART only.
- Mission 7: `sie_exploration.r4F1gY`; mission 8:
  `sie_exploration.uUWRW5` (source `7d99c9a5260b6848ea80edbfe5ea6a5965399823`);
  mission 9: `sie_exploration.VKT8WG` (source
  `fc9bb440b51e483970ad982b20641fef19ddeb5a`). All are under
  `/home/elwis/.local/state/sie/evidence/` on Pi and reported copied to
  `$HOME/SIEE_evidence/` on laptop. Codex Step 83 verified 119/119
  total manifest entries and reproduced the three deployment digests.
  Physical outcomes remain operator cancellation, not completed exploration.
  Max odometry displacement 3.277 / 0.246 / 0.285 m; free-space gain
  12.485 / 0 / 0 m². Mission 9 had one accepted route; 53 map-TF and
  54 relevant-evidence wait transitions. The Step 83 audit is at
  `../step83-navigation-consistency-audit/{REPORT.md,dependency.svg}`.
- Step 82 executable `392b335420d9636fc1c4c134fb398bced7300e69`;
  173 PASS / 4 SKIP. Shared spatial departure semantics, with no occupancy
  rewriting. Mission 9 exposed a distinct edge-cell refusal [75,73].
  A dedicated Step 82 native result was not supplied in the conversation.
- Step 84 executable `aef2341f9ef0a6ba874e2bb0f2cf235856db104a`;
  185 PASS / 4 SKIP. Separate analysis process, coherent TF join, current
  decision revalidation; native Pi result OPEN. See timing JSON and
  Graphify provenance above. No new firmware, camera models, calibration
  artifacts or SLAM/Nav2 parameters were changed. Approved Step 79.1
  application file SHA-256
  `37183f7d1f7d3704b91317b3cb3d319c170d54260a3eeab4263cf4c9d1fff38a`.
  The installed flash digest was not read back.
- Pi not independently inspected by ChatGPT during this checkpoint.
  Preserve raw evidence, CTRACE, runtime/model/calibration files,
  and local audit/Graphify artifacts independently of Git. Their current
  external copies are not established by this documentation change.
- Drive file IDs retained: PROJECT_CONTEXT.md
  `1mRj9UluoMptShOMPMz4h_MbCFczlVn0o`; SIEE_RECOVERY_JOURNAL.md
  `1IuuUt70wcKFPQ3M7nKqVU6WYFDm6ERVf`. Read access verified; direct
  Markdown replacement blocked by the connector's file-reference
  requirement. Drive synchronization remains OPEN. Do not claim a Drive
  update until existing file IDs and readback bytes are verified.

## Step 84.1–84.2 Pi Jazzy acceptance · 2026-12-06

**ACCEPTED, native Nav2 with mock UART.** The preserved laptop evidence is
`$HOME/SIEE_evidence/sie-jazzy-goal-recovery.FCaJn9`. All 28 manifest entries
verified. The staged source was `93c1fb9187969cb7809ab9a0cc6efafe0be0ea4e`,
with executable `aef2341f9ef0a6ba874e2bb0f2cf235856db104a`. The Pi ran
aarch64 Jazzy packages and Nav2 1.3.14. The probe exited 0 with
11 regressions passing. Native FollowPath returned status 4, error code 0.
The transport journal confirmed 23 mock `CVEL_V1` ACKs at epoch 3, 22
with nonzero velocity. STOP at epoch 4 confirmed valid encoder feedback,
zero applied PWM and stationary output. At encoder stamp
`1796542273788441645` the stopped map, odom and independent TF poses
agreed at (0.2946682 m, 0.0000233 m, 0.0023931 rad). The XY goal error
was 5.332 mm. Both servers finalized and exited 0 on SIGINT, followed by
independent DDS inventory `EMPTY`.

| Replay measurement on Pi | Inline (ms) | Separate process (ms) |
| --- | ---: | ---: |
| Strategy compute | 1281.005 | 1472.309 |
| Max odometry callback gap | 1308.500 | 178.958 |
| Max scan callback gap | 1296.428 | 180.069 |
| Max coherent map pair gap | 1459.982 | 180.088 |
| Max scan-time TF callback gap | 1448.805 | 180.069 |
| STOP input to mock ACK | 1186.555 | 116.309 |

The separate native action exercise authorized the candidate after
236.835 ms with pose age 55.899 ms and local costmap age 143.920 ms.
This acceptance covers native execution with simulated actuator feedback.
[Checksums, provenance and extracted measurements](../diagnostics/step84_1_2_jazzy_acceptance.json)

## Step 84.3–84.5 software candidate

Executable `9b190d6ad8a05a23f86e8435d4709e6bb1aad1f6`.
The original eighth- and ninth-mission files and verdicts are preserved.

- **84.3** The ninth mission's goal 5 reached the original task envelope
  after STOP with measured forward travel. The planner endpoint yaw
  differed from the requested task yaw and the next proposed twist took
  the wrong-direction guard. The same guard still stops the action.
  The supervisor then checks signed progress, terminal action, STOP and the
  actual stamped pose against the original task requirements. At an
  intermediate transition, it checks that the robot reached the outgoing
  boundary of the current segment and validates the next original
  maneuver from the stopped pose. The rest of the path and its
  mandatory transitions are preserved. Terminal accuracy is unchanged.
- **84.4** For goal 6 the archived synthetic return heading reproduced
  an UNKNOWN footprint cell `[82,74]`, while the footprint at the
  genuine visited orientation was clear. RETURN now projects verified
  visited SE(2) poses through the existing continuity check, including
  verified intermediate stops from routes that later fail. Forward and
  reverse departures can compete for the same visited target pose.
- **84.5** For goal 7, cell `[75,73]` overlapped the nominal body and
  was rejected after footprint erosion. The departure test now uses
  positive overlap with the actual initial body and requires fresh
  scan-time TF and independently free local observations across the
  uncertainty-padded sweep. It continues tracking when the footprint
  exits each cell. Re-entry, padding-only overlap, occupied and
  out-of-bounds cells, and newly swept global UNKNOWN remain blocking.
  Strategy and execution share this evaluation. Occupancy values are
  preserved. In replay the straight reverse departure had conditional
  support using the retained startup local grid as a proxy. The original
  curved route still hit newly swept global UNKNOWN at `[82,74]`.
  A contemporaneous full stopped local grid was unavailable in the
  archived ninth mission, so replay establishes conditional geometry.

The host suite recorded **195 passed, 4 skipped**. It includes the three
ninth-mission failure reproductions, eighth-mission path replay, ordered
handoff from a measured stop, visited orientation and anchor retention,
UNKNOWN re-entry, lost or stale support, occupied space, and the
nonblocking strategy and execution regressions. The existing terminal
goal limits, native RPP and Spin collision protection, single execution
authority, signed-motion checks and STOP are preserved. ARCH-014 applies.
Firmware, traction, calibration, canonical Data Contracts and SLAM/Nav2
configuration were untouched.

### Targeted native verification

From the repository on the laptop, use the isolated mock-UART profile.
It exercises the accepted cusp, the original State 303 route and a native
departure with synthetic independently supported boundary UNKNOWN. It
collects action, transport and stopped-pose evidence, then inventories DDS
after process exit. Recorded replay is included when the preserved datasets
are available on the target.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step84-maneuvers
```

**OPEN.** Native Jazzy acceptance of 84.3–84.5 awaits this run.
Noninteractive Pi SSH was rejected at authentication. No physical
movement or tenth mission was started.

### Step 84.3–84.5 Graphify

The code AST graph was rebuilt with `graphify update --no-cluster` from
a clean Git archive of `9b190d6ad8a05a23f86e8435d4709e6bb1aad1f6`.
It contains 10,075 nodes and 27,564 edges. SHA-256
`48ffa0343d73523ca818b8b5fd148e5fc979e2a80cbb3bd73efc4e83eb8512dd`.
Local graph relative to the checkout:
`../graphify-step84-maneuvers-9b190d6ad8a0/source/graphify-out/graph.json`.
Extraction reported 21 historical partial parses. The route anchoring,
visited-pose lookup and shared departure checks were checked in source.

## Step 84 native evidence review

**Native continuation returned FAIL.** Baseline `8042ab6e1aceef27b3ae17c7ffe86965ef0e2fca`
was the verified staged source on Pi 5/aarch64, ROS 2 Jazzy, isolated
domain 198, with Nav2 1.3.14 and verified differential-drive primitives.
The executable was `9b190d6ad8a05a23f86e8435d4709e6bb1aad1f6`. All 59 entries
of `sie-jazzy-goal-recovery.807HXz` verified. Manifest SHA-256
`e74cd296fc56d1af8b1dd66fd685a5f629e0ab0c68162a5eb48295d9f0a76317`.
The suite recorded 75 passes in 23.87 s. Native `continuation` exited 3
and `boundary` exited 0. Both independent DDS inventories were EMPTY.
All lifecycle transitions completed through FINALIZED. Planner,
Controller and Behavior Server, where used, exited 0 on SIGINT.
[Verified records and exact poses](../diagnostics/step84_final_jazzy_review.json)

| Scenario | Native execution and mock transport | Settled result |
| --- | --- | --- |
| Original cusp | Two FollowPath successes. +461.351 mm then −640.931 mm by encoders, 60 CVEL ACKs. Armed epochs 3 and 5, STOP epochs 4 and 6. | x −179.581 mm at goal x −150 mm. XY error 29.581 mm, yaw error 0.155°. No swept collision. **Terminal completion failed.** |
| Complete State 303 | Native Spin succeeded. Requested +5.930°, achieved +7.252°, overshoot +1.322°, center drift 0.456 mm. Then −64.462 mm and +126.086 mm by encoders, with successful FollowPath actions. 29 CVEL ACKs. Armed epochs 7, 9 and 11, STOP epochs 8, 10 and 12. | XY error 8.696 mm and yaw error −0.291°. Recorded global and local sweeps clear. **Accepted in native mock-UART scope.** |
| Boundary UNKNOWN departure | Strict sweep reproduced initial UNKNOWN at [30,35]. The observed departure and executed sweep cleared both global and local checks under the initial-body rule. FollowPath succeeded, 23 CVEL ACKs, armed epoch 3, STOP epoch 4. | x +411.743 mm at goal x +400 mm. XY error 11.743 mm. **Accepted in native mock-UART scope.** |

Each accepted CVEL was matched to the UART request and mock 202 reply by
scenario, epoch and paired wheel targets. Every executed segment reached
confirmed terminal action and STOP with valid stationary encoder feedback
and zero applied PWM. The final poses agreed with an independent TF
consumer at the recorded encoder timestamps.

The cusp terminal guard evaluates XY and yaw together. Its
`terminal_orientation_met=false` field here reflects the failed XY
predicate. Nav2 logged goal reached at ROS time 1796543486.977551 s.
The preceding encoder-stamped x was −149.319 mm at 1796543486.937489 s.
The next published encoder-stamped x after STOP ACK was −179.581 mm at
1796543487.138092 s. The last reverse CVEL ACK preceded STOP ACK by
82.944 ms. These measurements establish the settled error and its timing.
The exact division of that travel around the action and STOP events is
unresolved at the recorded encoder sample granularity. The previously
accepted cusp evidence remains historical. This run's 20 mm check and
its failure are retained.

The nonblocking runtime remains accepted from FCaJn9. The 807HXz
recorded replay reproduced the comparison under CPU load. Maximum
callback gaps in ms, inline → separate process: odometry 1332.600 →
172.857, scan 1318.024 → 179.829, coherent map pair 1459.716 → 179.860,
scan-time TF 1453.165 → 179.833. STOP input to mock ACK improved from
1185.400 to 116.585 ms. These are mock timing results.

## Mission acceptance scope

**Step 84 is accepted for supervised apartment exploration using the
existing runtime. Precision positioning remains OPEN.** The 20 mm
tolerance governs completion of a requested goal. Exploration measures
observed coverage and reachable frontiers from the robot's actual pose.
A stopped pose outside the goal tolerance can serve as the origin of a
fresh plan when localization and obstacle evidence support it. Under
ARCH-014, reproducing 20 mm point accuracy in every maneuver is outside
the exploration acceptance scope. Applicable terminal accuracy remains
in force.

The original 807HXz cusp retains `MANEUVER_SPATIAL_COMPLETION_UNVERIFIED`,
its recorded error of 29.581 mm and continuation exit 3. Native action
success, the signed forward/reverse motion and the verified STOP remain
in evidence. The mission does not credit the original goal as reached.
Step 78 recovery and terminal handling for actual actuator or authority
faults are unchanged.

The production route verifier requires terminal action, STOP and a
stamped stopped pose. The supervisor journals the unsuccessful result,
including signed segment progress, STOP epoch and measured pose or its
availability. World State Manager retains the observation as an
unsuccessful maneuver and preserves verified intermediate anchors.
The next autonomous decision uses fresh localization. Connectivity
and frontier coverage are reevaluated when the robot's map cell or map
content changes. Current obstacle evidence and departure support are
rechecked before authorization. The supervisor requests a new native
plan and uses the existing single execution owner and fresh epoch.
Unavailable localization causes a wait. An unsupported departure
remains blocked. A target miss by itself neither ends the mission nor
authorizes movement.

The focused software regression joins the measured cusp displacement
and stopped SE(2) replay to the existing maneuver verifier and mission
selection logic on a synthetic room map. It asserts an unsuccessful
original goal, retained pose/epoch and intermediate anchor, no goal
when localization is unavailable, and a distinct goal selected from
the measured stopped pose when a supported departure exists. It
adds coverage only. The focused host ROS suite passed all 137 tests,
including the recorded State 303 route, eighth and ninth mission
replays, and isolated DDS/STOP regressions. Existing
native 807HXz results cover signed commands, action termination,
STOP epochs and independent TF/DDS. Physical stop accuracy and
apartment-wide coverage remain to be measured during supervised use.

### Step 85 operator procedure

The production laptop wrapper generated a 63-file committed archive in
a local check with SCP and SSH intercepted. The extracted archive's
production module imports and spawned strategy IPC round trip passed
on the laptop ROS environment. Shell syntax passed for all three
launcher scripts. Source and native readback establish State Lattice,
RPP with reversing and collision detection, native Spin, stamped velocity,
20 mm XY / 0.15 rad yaw and a 0.15 m approach scaling distance. The
production process binds coherent map/odom poses to real encoder stamps,
preserves World State ownership, and routes motion through the same
leased UnifiedUart owner. The deployed production stack and live encoder
localization for mission 10 remain unverified.

Use the existing
[traction-disconnected preflight](SIE_STEP81_MANEUVER_EXECUTION.md#step-812-native-acceptance-and-eighth-mission)
and this laptop command from the reviewed checkout. It sends the
committed source to the Pi and waits at the existing START flow.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
SIE_MANEUVER_EXECUTION=1 SIE_ROTATION_PRIMITIVES=1 SIE_SPATIAL_EXPERIENCE=1 \
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

Keep the independent traction cutoff accessible and inspect obstacles
below the LD19 plane. One supervised START authorizes the session.
The mission selects goals and recovery maneuvers autonomously and aims
to explore all accessible rooms and export one unified occupancy grid.
The profile adds no artificial mission limits. Prior physical outcomes
are unchanged. No operational source, firmware, traction, calibration
or SLAM/Nav2 configuration changed in this review. The Step 84.3–84.5
Graphify artifact remains current for the executable. No Pi production
deployment or powered movement was performed.
