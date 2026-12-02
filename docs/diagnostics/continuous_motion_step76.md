# Step 76 — Continuous Differential-Drive Execution Integration

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](../handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next task: integrate live Nav2 with the existing UnifiedUart. Historical test scopes, results and FAIL evidence below are unchanged. Independent physical stopping and navigation admission remain open.

## Verified baseline and boundary

**FACT — ESP32 source review, 2026-12-01.** The current v15 sources
match deployment commit `abfdde4ada5de1fe92b88196e113de32615805b5`.
The verified application digest is
`7e666c121770651738b49f9a7f6fa97003f0dd1da31db16afd8b6662378b9ac0`.
UART2 at 115200 baud uses versioned, request-ID and CRC-checked framing.
The read-only wheel adapter accepts only `STATUS` and `WHEEL_ENCODERS_V1`
and integrates consecutive same-boot cumulative counts with their sample
timestamps. The boot ID is pinned from read-only STATUS before the live
diagnostic. The earlier approximately 10 Hz telemetry result is a
motor-off observation. [v15 deployment and telemetry evidence](wheel_encoder_telemetry_v1.md#step-753b-motor-off-qualification-closure)

**FACT — motion protocol.** The v15 UART dispatcher exposes `MOVE`
with bounded distance, `STEER` with active-forward PWM bias, bounded
`SHADOW_START/PAUSE/RESUME/TURN/STOP` transitions and general `STOP`.
A bounded turn uses a finite angle and encoder cutoffs. The deployed
API lacks an operation that streams independent signed wheel-speed
targets. Active general STOP discards pending starts, requests active
brake and returns `202` with `stopped:false` during observation. The
existing brake and coast sequence and later status samples have their
own meanings. A reply or zero reported PWM cannot establish physical
stopping. [v15 source at deployed commit](https://github.com/stanisked/SIE/blob/abfdde4ada5de1fe92b88196e113de32615805b5/firmware/esp32/traction_control_v4_2_uart_shadow_v15_cumulative_encoder_telemetry/traction_control_v4_2_uart_shadow_v15_cumulative_encoder_telemetry.ino#L4852)

**FACT — open braking blocker.** The v13 raised-wheel RIGHT 8° run
requested brake at R/L counts 15/13, completed software output calls
38 µs later and ended at 27/25 against hard limits 22/22. The guard
latched `BOUNDED_DISTANCE_LIMIT` after `ENCODER_LIMIT_REACHED`.
The power-stage state and independent physical motion during the
transient were unavailable. Preserve the private v13 evidence and
its operator-verified external archive SHA-256
`fb3f661f38cc5e0001635507d9e18e5cb3d6db8478c658df4b0f897a6f4c37cd`.
No change to the guard, calibration or firmware is part of this step.
[v13 physical evidence](../handoffs/SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md#raised-wheel-right-8-physical-evidence-fact)

## Recorder-only implementation and next test

**DECISION — diagnostic scope.** Convert body-frame linear.x in m/s
and angular.z in rad/s to the prospective wheel rates. Positive yaw
requires the right wheel to travel faster.

```text
v_right = linear.x + (track_width / 2) * angular.z
v_left  = linear.x - (track_width / 2) * angular.z
wheel_rad_s = 2 * wheel_m_s / effective_diameter
wheel_ticks_s = wheel_rad_s * ticks_per_rev / (2*pi)
```

The mock reads the existing odometry geometry and does not tune it.
For example, the synthetic input 0.20 m/s and +0.40 rad/s gives
R/L 0.258/0.142 m/s using the provisional 0.290 m track width.
Encoder-derived feedback rates in this diagnostic are reconstructed
from the body twist of the existing wheel odometry node. There is
no claim of independently measured wheel speed or calibrated actuator
response. Original ROS source and host receipt times are retained
separately. The 350 ms command and feedback age limit is a mock expiry
setting. It grants no physical stop deadline. A monotonic check consumes
the source age already present when a message arrives.

Only the newest valid request is retained. A fresh zero replaces a
pending target. Explicit STOP has first priority; expired commands,
invalid or expired feedback, and simulated communication loss latch
STOP and clear the pending target. Recovery in the same fixture
cannot replay old motion. Undelivered mock STOP and a later recorded
STOP are separate outcomes, neither with physical-stop verification.
The adapter has an in-memory recorder and no serial, actuator publisher,
firmware opcode or alternate motor route.

### Motor-off Pi test

Keep traction power physically disconnected and the cart stationary.
Use the same Jazzy Nav2 1.3.14 packages and isolated localhost ROS
domain 196 as Step 75.6e. Both serial devices must be unoccupied
before startup. The launcher obtains the boot ID and checks controller
state using the existing read-only preflight. The wheel odometry process
is the sole UART2 owner during the session.

Run from the reviewed laptop checkout:

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh execution-mock-live
```

The Controller Server remains idle with zero submitted goals. The
fixture converts an off-ROS synthetic request alongside a fresh
stationary encoder-derived sample. It separately replays the
recorded Nav2 zero through the same timing and conversion checks.
Steering, zero, expiry, link loss and STOP priority are exercised
with deterministic mock inputs. No nonzero request is published
on ROS or written to UART. Look for `step76_mock_execution.json`
and the overall `qualification.json` in the printed evidence
directory. Require verified input and lifecycle evidence, a clean
exit, final empty graph, both device owner lists empty, and a passing
manifest. The evidence labels actual odometry and the synthetic request
separately. Do not equate this with a live closed-loop wheel test.

## Shortest proposed path to continuous control

**PROPOSAL — host and firmware changes, pending review.**

1. Keep Navigator/Decision Engine boundaries and add one reviewed
   execution capability only after authorization. Consume fresh local
   controller requests and convert using the existing geometry. Keep
   commands and telemetry within one boot-scoped UART session.
2. Extend the existing shared UART lease and framed transport in one
   host owner. That owner provides the read-only encoder samples to
   the existing odometry integration and serializes authorized
   wheel-target writes. Retire the separate odometry port opener
   for that mode. Keep the existing lease
   `v7_operator_one_step.lock`, resolved device checks, request-ID and
   CRC validation, and exclusive descriptor. Give STOP priority over
   polling and pending target updates. A full 250 ms telemetry timeout
   must not become an assumed STOP response bound. Measure scheduling
   and ensure the device can stop without receiving another host frame.
3. Add a mutually exclusive, versioned continuous mode on the ESP32.
   Use signed cumulative encoder deltas for bounded local wheel-speed
   feedback, rate and output limits, and independent traction timeouts.
   Validate boot identity, sequence, command expiration and interlocks.
   On STOP or expiration, clear pending wheel targets and inhibit
   restart until a separately authorized rearm. Existing bounded modes
   and fault latches retain their guards. Reuse the brake and
   observation evidence interfaces once their electrical and physical
   behavior is verified.
4. Distinguish frame acceptance, requested/applied output state,
   encoder settling and independent physical rest. Preserve link-loss
   and encoder-loss events in the evidence. Keep the physical traction
   cutoff independent of the application and UART.

## Separate supervised physical braking verification

**PROPOSAL — requires separate authorization.** First verify the future
firmware motor-off and check output polarity and Brake/Coast behavior
against the installed driver and wiring, using independent electrical
observation if available. A powered session requires reviewed firmware,
an operator with local access to the traction cutoff, a clear containment
area, a preapproved stop envelope and independent endpoint measurements.
Start at the lowest useful speed within the separately approved envelope.
Use observed timing and distance to set further limits. Do not energize
traction if local supervision, containment or the cutoff cannot be verified.

Capture command and application timestamps, both encoder histories,
independently observed motion and final position, and every fault and
stop disposition. Qualify normal zero, explicit STOP competing with a
nonzero request and stale-command or link-loss stopping separately.
Use independent visual timing and floor distance where available and
record uncertainty. Establish acceptance limits from safe clearance,
measurement uncertainty and the reviewed operating envelope before the
test. Require physical rest within that envelope, continued stop after
link restoration and preserved faults on refusal. Preserve every failed
trial and stop the session if a trial exceeds the approved envelope.
The old RIGHT 8° experiment does not need to be repeated to start the
motor-off qualification.

The LD19 plane is 0.465 m above the floor. Before powered exploration,
verify independent coverage and stopping for obstacles below that plane
along the actual swept footprint. Evaluate existing close-range OV9281
coverage and any remaining blind zones separately. Unknown or occluded
space and unverified short-obstacle coverage cannot admit autonomous
motion. The owner-approved mission remains autonomous exploration and
unified mapping of the entire accessible apartment.
`navigation_admitted=false` and `powered_motion_authorized=false`.

## 2026-12-01 — Step 76 motor-off mock qualification closure

**DECISION — close the mock qualification.** Pi Jazzy domain 196
reported PASS with no refusals. The operator verified all 31
manifest entries. The reported diagnostic source hash matched
implementation `1acb715cb215f53e1685e15658e45aa95d633305`.

Evidence: `/home/elwis/.local/state/sie/evidence/step76_mock_live_l69ct0g_`.
Manifest SHA-256
`0fb9c6eaf949612a7df1174fa8c4570596e1721a49e2294e5ea1f7f7b9f43e6a`.
The recorded Nav2 zero replayed correctly. The synthetic request
yielded R/L 0.258/0.142 m/s with stationary encoder feedback.
Mock command expiry, encoder expiry and link loss latched STOP.
Controller, static TF and wheel odometry exited on SIGINT with
status 0, the TF observer drained, the final graph was empty
and both serial devices were released. Scan-time input TF succeeded
for 33/40 scans, with six timeouts and one unresolved scan.
This result covers motor-off mock integration with stationary
live encoder feedback. Physical stopping remains unqualified.

[Step 76.1 v16 motor-off firmware candidate](continuous_wheel_velocity_v16.md)
