# SIE Autonomous Mission Runtime v1

**DECISION — OWNER_APPROVED, 2026-12-04.** Deliver an integrated mobile
MVP that explores accessible apartment space under one operator session
authorization and saves a unified spatial map. Precision Approach,
manual navigation and diagnostic modes remain engineering tools. They
are not prerequisites for developing the autonomous mission.

Executable commit `290f30c242d80d266e1485ee209a226a105ed378`.
Previous executable baseline `58b9a39eef053fc90fd525a885ef0d8e24181c61`.

## Runtime and completion

The existing live launcher starts LD19, UnifiedUart wheel odometry,
SLAM Toolbox and Nav2. World State Manager owns the current observed
mission map and the fresh stamped localization used for decisions. This
scope does not change canonical spatial fact admission. Task Evaluator
finds free cells adjacent to unknown space in the component connected to
the robot. Decision Engine selects candidates in that component and the
R38 provider submits them to the existing session supervisor. Nav2
decides actual route feasibility and retains collision protection. No
additional UART owner or actuator bridge is introduced.

Failed plans and recoverable execution outcomes leave other candidates
eligible. Exhausted failed candidates can be reevaluated after a new map
observation. Changing map content triggers a new frontier evaluation.
Transient localization loss waits for fresh localization. Active
feedback loss retains priority STOP, terminal action confirmation and
quiet encoder settle before another goal. Old paths and velocity commands
are never replayed.

Completion requires no frontiers in the connected observed free
component and no open map boundary on that component. When a goal has
been issued, completion also needs a newer map observation. Planner
rejections alone leave the mission waiting. Remaining unknown cells
outside the connected region are reported with the map. This does not
prove those areas are physically inaccessible. If all observable
frontiers remain unresolved, the mission reports incomplete progress.
New viewpoint policies may be needed if early physical evidence shows
that the present frontier goals are unsuitable near doors or walls.

The runtime exports the latest original occupancy grid as
`unified_occupancy_grid.json` after STOP and device cleanup, including
partial maps on cancellation when available. `qualification.json`
distinguishes mission outcome and map export from execution and
cleanup. Evidence is stored in the printed private Pi directory.

## Focused Jazzy verification

With traction power physically disconnected and domain 198 unused on
the Pi, run from the updated laptop checkout:

```bash
bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh --laptop 198
```

This stages an isolated source archive with a verified digest. The Pi
runs real DDS TF and synthetic action fixtures plus the mission and
execution regressions using mock UART. It accesses no sensors, serial
ports or actuators. On the laptop, the multi-room scenario exercises
production R38, the session supervisor, stamped velocity handling and
UnifiedUart with simulated maps, localization, Nav2 actions and device
feedback. It covers sequential goals, initial localization absence,
plan rejection, FollowPath abort, successful recovery, completion and
export. Separate cases cover cancellation and refusals that must not
imply mission completion. NswWDh was replayed from its verified original
UART frames in the full local regression suite.

## First supervised apartment trial

Obtain separate authorization for a powered trial. Arrange an
independent traction cutoff within reach and inspect accessible rooms
and doorways for hazards, especially objects below the LD19 scan plane.
Use the current firmware, traction settings, calibration and Nav2
configuration. Select the mission by invoking:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh explore-apartment
```

The same interactive session initializes the stack and offers START
for the single powered-session authorization. Thereafter the operator
observes the mission and uses STOP or CANCEL if needed. No per-goal
coordinates or approvals are required. If a hardware fault prevents
safe continuation, use the independent cutoff. At the end, verify the
recorded STOP and cleanup, read the reported mission status and review
the exported map against the accessible rooms. Preserve the printed
evidence directory and its checksum manifest.

No Pi deployment or powered trial has been executed for this revision.
Physical stopping, below-plane observability and apartment coverage
remain unqualified. ARCH-014 remediation is PARTIAL and compliance OPEN.

## Local verification and Graphify

On ROS 2 Lyrical, 182 regression and mission cases passed, including
the verified NswWDh replay. A separate staged-source run passed all 33
Jazzy-targeted cases locally, including two real DDS fixtures. It overlaps
the regression suite. Shell syntax and Git whitespace checks passed.

Graphify was extracted from an archive of the exact executable commit
above. The code-only graph has 9,451 nodes and 25,407 edges.
SHA-256 `2cbdfae7cc54e3e5b889644814304bfab4543ac9d1c220ad290bd7199615d340`.
All 11 changed files matched Git byte for byte. The extractor reported
21 partially parsed files and 62 files without symbols. The local export
is `../graphify-mission-v1-290f30c242d8` relative to the repository.
