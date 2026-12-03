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

## Next session

The next technical review is the Jazzy TF/ownership boundary in R28 and R29.
Use the preserved m2Z9MY evidence and replay/mock tests before proposing any
Pi work. If the owner subsequently authorizes deployment, verify operational
TF and actual conflict handling independently of the observer's evidence
status. No physical motion is authorized by this handoff. Preserve the
apartment-wide mission, the approved Data Contracts and existing World State
ownership, and the original evidence. Do not merge PR #13.

Suggested new-chat prompt:

> Read docs/handoffs/SIEE_ARCH014_HANDOFF_20261203.md and AGENTS.md.
> Verify local and GitHub HEAD. Continue from PARTIAL remediation and OPEN
> compliance, starting with R28/R29. Use existing evidence. Do not deploy
> to the Pi or start physical movement without separate operator authorization.
