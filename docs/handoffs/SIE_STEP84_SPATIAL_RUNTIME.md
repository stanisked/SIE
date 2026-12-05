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

## Continuation checkpoint · 2026-12-06

**FACT — software candidate published; native acceptance OPEN.** Step 84.1–84.2 executable `aef2341f9ef0a6ba874e2bb0f2cf235856db104a`; preceding documentation HEAD `becdcc2d0ea3b98a2a05a9cf9e058272383bd314`. Host Lyrical: 185 PASS / 4 SKIP, mock UART. Strategy process separation reduced the measured maximum odom receipt gap from 1373.3 to 173.6 ms and mock STOP acknowledgement from 1215.4 to 120.8 ms. These are host fixture results, not physical stopping measurements. The original seventh, eighth and ninth missions remain PASS / OPERATOR_CANCELLED, EXPLORATION_INCOMPLETE. Step 83 audit identified ROS callback starvation during strategy calculation and separate geometric/continuation failures. No tenth mission has started.

**NEXT — resume here.** Reconcile the laptop checkout with the published branch without overwriting local work. With traction power disconnected, run the focused Step 84 native Jazzy verification on Pi using the previously working SSH target `elwis@100.70.100.29` (mDNS `piecake.local` failed previously). Review the checksummed evidence and independent DDS teardown before acceptance. Then address Step 84.3 intermediate maneuver continuation from measured SE(2), Step 84.4 return to actual visited SE(2), and Step 84.5 boundary UNKNOWN [75,73] with independent local evidence, without rewriting the map or weakening collision/STOP protection. Do not start mission 10 before these evidenced defects are resolved and native validation reviewed. Preserve firmware Step 79.1, traction, calibration, existing SLAM/Nav2 parameters, ARCH-014 and single execution authority. No powered movement is authorized by this documentation checkpoint.

### Operator resume command

From the repository on the laptop, first reconcile Git HEAD with the published checkpoint (documentation-only commits may follow the executable). Use isolated ROS domain 198 and disconnected traction power.

```bash
SIE_PI_SSH_TARGET=elwis@100.70.100.29 \
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198 step84
```

Preserve the printed evidence directory and SHA-256 manifest. The local Step 83 REPORT.md and dependency.svg are referenced by the previous handoff; their bytes were not independently inspected in this documentation session. The published timing artifact and Graphify provenance remain unchanged; no new extraction or tests were run for this checkpoint.
