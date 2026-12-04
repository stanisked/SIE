# SIE — ARCH-014 continuation handoff, 2026-12-03

Repository `stanisked/SIE`, branch `codex/siee-three-sensor-spatial-association-v1-20261126`.
Start here when continuing this work in a new chat. Read the canonical project
documents and verify the current Git refs before any implementation.

| Checkpoint | Commit |
|---|---|
| Audit baseline | `e204cd5378b718ca85295096804aa245a6de9634` |
| Executable remediation | `9df383751ea2cc8e06eee274b28ba8a2239b09bc` |
| Original remediation documentation | `857703c2566884b6f75462655bf9a536a429871a` |
| GitHub HEAD observed before publishing this checkpoint | `b257a4238ee01a6a9ee02fa51959f013dcaf7ccf` |

```text
ARCH014_AUDIT_STATUS: COMPLETED
ARCH014_REMEDIATION_STATUS: PARTIAL
ARCH014_COMPLIANCE: OPEN
SOFTWARE_TESTS: 130/130 PASS
M2Z9MY_REGRESSION: MOCK_PASS
PI_DEPLOYMENT: NOT_PERFORMED
PHYSICAL_VALIDATION: NOT_PERFORMED
FIRMWARE_UNCHANGED: true
navigation_admitted=false
powered_motion_authorized=false
```

The test counts apply to the executable revision. This documentation
checkpoint did not repeat the tests or deploy the revision. The original
audit is preserved byte for byte with SHA-256
`38160dd65dfcefb45694a75173c9d0a14f4f7058181d7a057b7c37f1a3f3931c`.
Original laptop source links in that snapshot are historical. The updated
registry provides repository references and individual dispositions.
[Original 127-condition audit](../diagnostics/ARCH-014-audit-e204cd5.md) ·
[127-condition remediation register](../diagnostics/arch014_remediation_e204cd5.md)

## Confirmed software scope

The supervised GOAL path can use valid stamped localization and a native
plan without the optional TF evidence journal. FollowPath no longer
polls the whole diagnostic graph. Bounded journal writes are separated
from UART release. An isolated encoder sample gap stops the active goal
and permits idle reacquisition without reusing its stale command. The first
accepted LD19 observation, native Nav2 obstacle handling, exclusive UART and
command authority, explicit session authorization, STOP, BRAKE and watchdog
remain. Precision Approach stays at 0.02 m XY tolerance and 0.15 m approach
scaling distance. Step 77.6.5 firmware and the 170–235 active traction
profile are unchanged. The Step 77.6.4 working traction baseline, its
sBSzs1 evidence and rollback remain separate. The v13 braking defect is open.

The original `m2Z9MY` FAIL is preserved. Its 42/42 checksums passed, and the
run sent zero goals and zero commands. The native mount receipt was present,
but the diagnostic table had not resolved its publisher identity. The
mock checks that this missing attribution no longer prevents a GOAL.
It does not establish movement, 20 mm physical precision, or live Jazzy
conflict detection. Private evidence stays outside the repository.

## Open items by original register ID

| Area | IDs | Outstanding boundary |
|---|---|---|
| Deployment and startup | R04, R14, R34, R35, R36, R48, R59, R76, R119 | Embodiment identity, lifecycle reuse, packaging, mapper queue and map persistence, port verification, firmware capability negotiation, namespaces and clocks |
| TF and evidence | R28, R29, R110 | Dynamic per-edge conflict detection when Jazzy supplies no GID and the optional auditor is absent. Evidence/config staging still requires a writable location |
| Goal execution and recovery | R41, R42, R44, R45, R46, R120 | Outstanding action ownership, host/device arm and settle conditions, recovery classification, exact-goal semantics and planning deadlines |
| Navigation and actuator tuning | R50, R51, R52, R53, R54, R55, R57, R98, R99 | Precision, progress, low-speed tracking, reverse compatibility, rear/low-obstacle visibility, costmap range and traction behavior |
| Timing and feedback | R69, R71, R73, R122 | Causal clock and transaction budgets, status freshness, UART timeout, odometry timebase recovery |

R55 remains unchanged. Current RPP rotate-to-heading and reverse operation
are incompatible in the selected mode. A reverse-capable plan/controller
pair and independent evidence of rear low-obstacle visibility are still
required. Do not remove an existing protection to clear an open row.

## Graphify

A local AST update ran against a separate export of the exact executable
revision, without clustering or semantic document extraction. It produced
9,311 nodes and 25,014 edges. Queries confirmed EvidenceJournal,
LineCommands, UnifiedUart and the native receipt helper. The extractor
reported 21 partially parsed files and 65 files without extracted symbols.
These are coverage limits of the index. The checked source remains
authoritative.

Artifact path relative to the repository's parent directory:
`graphify-arch014-9df383751ea2/source/graphify-out/graph.json`.
Freshness metadata: `graphify-arch014-9df383751ea2/freshness.json`.
Graph SHA-256 `f187da6faa91fde105f9e4521826e7a91c1fc1f8c01be6968bb05b5e4aefde3c`.
The generated index is local. Regenerate it from a Git export of the
executable revision using `graphify update <export-path> --no-cluster`.

## R28/R29 follow-up — operational dynamic TF identity

Executable candidate `7a176de4d3df408da44d774a57ebcb9fd0635220`. R28/R29
remain OPEN pending Jazzy runtime verification. This supplements the
earlier 130-test checkpoint above.

The staged supervised launcher builds the existing rclcpp TF receiver
with a live mode. That mode forwards MessageInfo receipts for `/tf` over
an inherited private pipe; the journal/drain interface is separate and
unchanged. The supervisor reads the pipe nonblocking, matches the endpoint
GID against current discovery, and requests existing priority STOP on a
confirmed conflict while armed or transitioning. It applies the same
classification when rclpy provides a usable GID. It does not open a
diagnostic journal to make a motion decision.

Operationally watched dynamic edges are `map → odom` and
`odom → base_link`. An unrelated edge or unused publisher endpoint is
not evidence of an authority conflict. A resolved foreign writer on a
watched edge is a conflict. Two GIDs with the expected owner name require
edge-specific receipts in the same resolved writer set. A prior writer
is not carried across discovery changes as duplicate evidence. Receipts
for discovered writers with unresolved names can reveal a foreign
writer once its name resolves. They do not establish same-owner overlap.
The existing static mount validation and pose validity checks remain.

An unavailable or terminated native stream reports degraded attribution.
It is not a GOAL gate. When Jazzy supplies no GID and the native stream is
unavailable, indistinguishable writers cannot be attributed from tf2
geometry alone. A one-shot receipt from an endpoint entirely absent from
discovery can also escape attribution. DDS may delay discovery or drop
records outside the receiver's history. Exercise these cases in a local
Jazzy fixture before claiming closure. Preserve the existing motion
authority and STOP/watchdog protection when doing so.

Verification: existing 130 software cases and five added cases passed
(135 total). The m2Z9MY mock scenario also passed separately. The C++
receiver compiled on Lyrical. A localhost-only Lyrical DDS test received
three real publisher GIDs on the pipe, accepted an unrelated TF edge, and
detected two writers on one protected edge. No Pi deployment, firmware
changes or physical execution. The Graphify snapshot above was
checksum-verified and queried at the original executable baseline
`9df3837`; it was not treated as an index of this follow-up.

## Pi Jazzy runtime verification and delayed attribution

**FACT — checksummed Pi evidence.** The motor-off synthetic DDS fixture
`arch014_r28_r29_jazzy.Rtmo6G` returned
`PASS_WITH_KNOWN_ONE_SHOT_GAP` at source
`7a176de4d3df408da44d774a57ebcb9fd0635220`. All 12 manifest entries
passed on the complete copied package. Manifest SHA-256
`2fec2c77bc166208671256aa23c30e96ccd21a5c0643b0a08501ef88fb49a686`.
Jazzy, rclcpp 28.1.23, tf2_msgs 0.36.23, rmw_fastrtps_cpp, fixture domain
187 with localhost discovery. The compiled receiver digest was recorded by
the Pi; the evidence package contains the digest and build logs.

| Protected edge | DDS publish to host STOP request |
|---|---:|
| map → odom | 10.922392 ms |
| odom → base_link | 10.892467 ms |

The pipe received nine valid receipts. Legitimate and unrelated publishers,
serial restart, concurrent foreign writers on both edges, optional auditor
absence and degraded-pipe reporting were exercised. The m2Z9MY mock passed.
Timing ends at the existing UnifiedUart host STOP request. The fixture
exchanged STOP and CSTATUS with mock UART. It did not exercise the physical
traction controller or establish braking performance. The discovery
view was deliberately masked for the one-shot DDS receipt.

**FACT — implementation correction.** Source
`515e11dfa77fb867fb57a5de88a14f4cc94e6e8d` keeps the latest undiscovered
GID per protected edge. The existing supervisor loop rechecks pending
topics even without another receipt. A GID that becomes visible can be
resolved to a foreign writer without republication. Historical expected
writer receipts never count as proof of same-owner concurrency.
Retention uses one absent GID per edge plus unresolved writers visible
in the current discovery snapshot. It uses no expiry timer, admission
condition, or new dependency. 138 local tests passed. A Lyrical localhost
DDS replay also attributed the masked one-shot receipt once lookup was
restored.

**OPEN — coverage.** The correction has not run on the Pi. Missing GIDs,
writers that disappear before resolving, and older undiscovered GIDs
superseded by another on the same edge remain unattributable. Losing
identity evidence does not establish a conflict. The Pi result above
belongs to the earlier executable and does not qualify unrestricted
same-owner DDS overlap or physical motion.

**Current Graphify snapshot.** Fresh extraction from the exact code archive
`515e11dfa77fb867fb57a5de88a14f4cc94e6e8d`, code-only without clustering. It contains
9,361 nodes and 25,144 edges. SHA-256
`5db7c1dafd61d8c28b707a38e392dca59aca8b4bda360f6f1818b6a9dde88cfe`. The index is local at
`../graphify-r28-one-shot-515e11dfa77f/source/graphify-out/graph.json`
relative to the repo, with `freshness.json` in the same workspace export.
Extractor warnings: 21 partially parsed files and 65 code files
without symbols. The two changed operational modules were byte-compared
with Git and found in the index.

## Previous continuation checkpoint

The next actionable remediation group is goal recovery and completion
(R41, R45, R120), with R44 as the retained STOP/settle boundary. Use saved
action results and mock faults to distinguish a goal that can be retried
or replaced from loss of execution authority. Confirm no stale restart
and record the final pose after confirmed STOP. This supports evaluating
20 mm Precision Approach and makes a multi-goal apartment mission
recoverable. Then connect an authorized autonomous goal producer through
the R38 command interface. Live validation and low-obstacle observability
require their existing operator authorization. Preserve PR #13 and the
original failures.

Suggested new-chat prompt:

> Read docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md and AGENTS.md.
> Verify local and GitHub HEAD. Continue from PARTIAL remediation and OPEN
> compliance. Review R41/R45/R120 with R44 preserved. Do not deploy
> to the Pi or start physical movement without separate operator authorization.

## Goal recovery and completion

Executable `a142c57b4f5605b6d8fe4a7586c68cf8fccaf970` passed 147 tests on
local ROS 2 Lyrical, including all 138 baseline cases and nine additional
cases. The existing mock session regression exercises the m2Z9MY
incomplete-attribution case, server recovery and consecutive goals.
Pi deployment, live Jazzy recovery and physical validation remain open.

R41 and R45 distinguish recoverable goal outcomes from unresolved action
ownership, unconfirmed STOP and physical faults. A late accepted action
is cancelled and must reach a terminal state before a new goal can run.
A cancellation reply alone does not establish termination. When ownership
cannot be resolved, the session exits through existing cleanup. A delayed
response callback can request cancellation while the client remains alive.
The R38 command source continues to accept fresh goals. Previous goals,
paths and velocity commands are not replayed.

R120 removes the absolute deadline on live planning while the action
server remains available. Communication and action-cleanup budgets are
retained. R44 STOP and quiet encoder settle are retained. The final pose
trace attempts both frames at the settled timestamp and explicitly
records missing transforms. Diagnostic journals are optional.

ARCH-014 remediation remains PARTIAL and compliance remains OPEN.
R28/R29 residual observability limitations remain OPEN.

Current Graphify snapshot comes from a fresh Git archive of the executable
commit above. The code-only extraction without clustering contains
9,375 nodes and 25,183 edges. SHA-256
`0952fc40908b3c8cb2f208724cae74bf356e4a02bcce08d45d79ea90eb36d290`.
Local snapshot is at
`../graphify-goal-recovery-a142c57b4f56/source/graphify-out/graph.json`
relative to the repo, with `freshness.json` in the same workspace export.
All three changed files matched the executable commit byte for byte.
Graphify reported 21 partially parsed files and 65 files without symbols.

## Integrated Jazzy verification and Precision Approach readiness

Executable `234a5f0377812496fb67780482ecc2928b63d26d` isolates goal evidence
from the session's last STOP proof. A FollowPath server that goes unavailable
after planning yields no current action, STOP or final-pose evidence. The
session still retains the previous proof for cancellation and cleanup.
Initial pose and source stamp are included with the FollowPath trace start.

The 147-test software suite and both opt-in Lyrical DDS fixtures passed.
On 2026-12-04 the Pi 5 Jazzy run passed 29/29 tests in 13.30 s, including
2/2 real DDS fixtures. Native C++ TF receiver build passed. The laptop copy
of `/tmp/sie-jazzy-goal-recovery.2LzgPf` verified 4/4 manifest entries.
Manifest SHA-256:
`144254e0f7c9065800ce7d950b7a1a99cd2cb7ae53d9283981e7051bbf43dfdc`.
The environment log records Linux aarch64, Jazzy, domain 198, Nav2 messages
1.3.14, rclcpp 28.1.23 and rclpy 7.1.13. It identifies staged commit
`6018c4c6f1044f80314dc0bc3cf72da841310744`, whose executable source matches
the executable commit above.

R28/R29 verified delayed attribution of an already received native GID without
republication, with the discovery snapshot deliberately withheld. A legitimate
publisher restart passed. Natural discovery ordering and receipts that never
acquire usable identity remain open. R41/R45/R120 and per-goal evidence isolation
passed through the real DDS synthetic actions and mock-transport regression
suite. R44 STOP and settle protections remain in place. Physical stopping and
20 mm goal accuracy remain open. Remediation remains PARTIAL and compliance OPEN.
[Operator verification and measurement procedure](../diagnostics/step77_jazzy_precision_readiness.md)

Graphify source was a fresh archive of the executable commit above.
Code-only extraction without clustering produced 9,397 nodes and
25,251 edges, SHA-256 `a39add3991aa665c084282463716c74155d086ee0172d8ef5ab0ef7c8169d15a`.
The four changed files matched Git byte for byte. The extractor reported
21 partially parsed files and 65 files without symbols. The local export
is `../graphify-jazzy-goals-234a5f037781` relative to the repository.

## R122 — Transient encoder odometry recovery

Original Precision Approach session `step77_4_nav2.NswWDh` remains FAIL.
The laptop copy verified 32/32 manifest entries, with manifest SHA-256
`4b4ad787a1615483968ee7ef1edb3ccf2ba9c5a4588022c078ffdda020c49598`.
Run source was `234a5f0377812496fb67780482ecc2928b63d26d`.

ESP32 samples 147–148 were consecutive, READY and fault-free with unchanged
zero totals. The interval was 368.996 ms against the existing 350 ms limit.
Request start-to-start was 367.387 ms, or 267.387 ms past the nominal next
100 ms poll. UART was idle for 330.163 ms after the preceding reply. The
last exchange took 38.975 ms and returned status 200. No intervening UART
transaction was recorded. The outage overlapped startup around Controller
Server configuration. Available evidence does not establish why the worker
did not dispatch on time. No goals or motion commands were sent. Both
serial devices were released and child processes exited cleanly.

Executable `58b9a39eef053fc90fd525a885ef0d8e24181c61` discards deltas across
transient sequence gaps, overlong device intervals and stale host receipts,
invalidates cached feedback and localization stamps, and resumes idle
acquisition with fresh valid estimates. A receipt rejected for age requires
a new recovery baseline before the next valid estimate. During motion or
a direction transition these events request priority STOP and discard
pending commands. Goal recovery follows the existing terminal action, STOP,
settle and fresh-input path. The correction does not reconstruct movement
during a rejected interval.

Boot mismatch, controller fault or safety flags, lost armed state,
invalid device ordering, counter overflow, exhausted sequence, invalid
host timestamps and ROS clock discontinuities remain terminal. UART
communication and framing failures retain existing handling. The terminal
summary prints the refusal, subsystem, applicable encoder measurements and
cleanup status alongside the evidence path.

Replay decoded all 148 recorded UART frames and reproduced 146 valid
estimates plus the original interval refusal without making the owner
fatal. Additional tests verified recovery with later samples and priority
STOP without replay while active. The 147 baseline tests and four added
cases passed. Pi runtime and physical Precision Approach remain open.
The 350 ms interval limit, UART settings, firmware, traction and calibration
remain unchanged. ARCH-014 remediation remains PARTIAL and compliance OPEN.
[Operator procedure](../diagnostics/step77_jazzy_precision_readiness.md#subsequent-supervised-precision-approach)

Also passed 27 odometry-core tests and two existing DDS fixtures on local
ROS 2 Lyrical. Graphify was refreshed from a Git archive of the executable
commit above. The code-only graph has 9,406 nodes and 25,269 edges.
SHA-256 `18778e97a519569219ba47240dc0fa50ff58115ba3884abe044f6ba6cce09c2d`.
The three changed files matched Git byte for byte. The extractor reported
21 partially parsed files and 65 files without symbols. The local export
is `../graphify-odom-recovery-58b9a39eef05` relative to the repository.

## Owner-approved autonomous MVP continuation

Autonomous apartment exploration is the primary development path from
2026-12-04. [Mission Runtime v1](SIE_AUTONOMOUS_MISSION_RUNTIME_V1.md)
records the implementation, tests, operator commands and physical limits.
ARCH-014 remediation remains PARTIAL and compliance OPEN.
