# Step 76.3 — Unified UART motion and odometry

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](../handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next task: integrate live Nav2 with the existing UnifiedUart. Historical test scopes, results and FAIL evidence below are unchanged. Independent physical stopping and navigation admission remain open.

**DECISION — motor-off diagnostic.** Step 76.2 qualified the deployed
original v16 application under traction power disconnection. Step 76.3
uses the v16.1 disarmed-relocation correction with continuous drive PWM
inhibited. Physical braking
remains unqualified, and the v13 braking defect remains open.
[Step 76.2 evidence and source verification](esp32_v16_motor_off_step76_2.md#step-762-closure)

## Shared owner and timing

The opt-in Pi runner holds the existing UART lease and the odom TF
authority lease. One owner serializes all UART frames for v16 STATUS,
CSTATUS, arm, target, STOP and unmodified WHEEL_ENCODERS_V1. CRC,
request IDs, the Pi device checks and the 250 ms UART timeout use the
existing infrastructure. Live encoder replies reach the existing
continuity validator, differential-drive integrator, covariance
configuration, ROS receipt clock and odometry/TF serializers. The runner
publishes the matching `/odom` and `odom → base_link` TF pair on a local
Jazzy graph, checks that both publishers belong to the runner, and closes
the UART and its publishers on exit.

The execution adapter supplies the existing stamped velocity freshness
and differential-drive conversion. The owner accepts one latest pending
target; it sends a source command at most once and increments the
sequence on accepted targets. STOP and terminal zero clear pending work.
STOP takes the next slot after a transaction already selected or in
flight. A blocked UART exchange may take the full UART timeout. The
ESP32 watchdog covers silence independently. Telemetry due at the
configured 10 Hz takes precedence over ordinary unsent targets. The
runner also checks active v16 state against the boot, epoch, sequence,
lease and last accepted targets. No automatic rearm or reconnection
occurs after communications or validation failure. Cleanup attempts
STOP only and records ambiguity if an acknowledgement and Brake
status are unavailable.

Device-time brackets use the device timestamp and host monotonic
request/receipt interval from encoder and continuous status samples.
CSTATUS timestamps have millisecond resolution. The diagnostic applies a
2 ms bound on additional clock-rate uncertainty within a 350 ms anchor
lifetime. Disjoint consecutive brackets, stale evidence and insufficient
time to transmit are refused. Conservative conversion caps the
requested deadline both at the source-command expiry and below the
firmware's 250 ms future horizon. Wire acknowledgements and Brake
readback are device behavior evidence. Neither measures physical stop
latency.

## Review of Nav2 wheel signs and limits

**FACT — archived Jazzy Controller Server output.** All 18 files in the
local Step 75.6e synthetic copy passed its manifest
`bd7028091d1c2f31d1e3d38a5c5543cd364745d82c6c50df2ecfecc64edfb3d5`.
The original copied `controller_velocity.jsonl` SHA-256 is
`e9e302983cc35d5ef00f53d39d15d3651a5dcc60d24099d41f05fcb7af67592a`.
The recorded four-case stream includes 82 commands with both wheel
targets positive and five terminal zeros. No recorded command crossed a
wheel direction within a case. Five of the goal-case targets exceeded
v16's ±300 ticks/s limit; the right-wheel peak was 350.174 ticks/s
from the qualified wheel geometry. These checks used the actual
recorded `linear.x` and `angular.z` values before quantization.
The new owner refuses those targets and requests STOP without changing
wheel geometry or clipping curvature.

**FACT — configuration and calculated behavior.** The current
Regulated Pure Pursuit configuration disables body-path reversing and
enables rotate-to-heading with a 0.4 rad/s request. A pure rotation
at that rate calls for about +58.6 and −58.3 ticks/s in the two wheels.
Transitioning between forward motion and rotate-to-heading can
reverse one wheel. For v16 a zero target for one wheel does not erase
that wheel's direction within the arm epoch. The owner stops before
transmitting a sign reversal and requires a separate explicit
rearm after verified settling. The earlier capture provides no
physical transition evidence. Safe handling of direction changes
and commands above the cap remains an integration requirement
before admitting unrestricted Nav2 tracking.

## Pi procedure

Use v16.1 build `v4_2_uart_shadow_v16_1_disarmed_relocation`. Its
application SHA-256 is
`611ac341fab43bcea214bd6b7dcd103d61099a4565eb5206f7131f780e64ec1d`.
It was built with Arduino CLI 1.6.0, ESP32 Arduino Core 3.3.12 and
board `esp32:esp32:esp32`. The app uses 524,647 bytes of program
storage and 72,712 bytes of global memory.
The original deployed v16 cannot clear its latched fault through the
runner. The correction requires one separately authorized manual app-only
upload. Use the existing [upload procedure](esp32_v16_motor_off_step76_2.md#1-operator-upload-after-separate-authorization)
with these two exact replacement assignments. Keep the original v16 and
v15 images and prior evidence.

```bash
bin="$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/outputs/step76_3_v16_1/$bin_name"
expected=611ac341fab43bcea214bd6b7dcd103d61099a4565eb5206f7131f780e64ec1d
```

With traction power physically disconnected and other Pi UART clients
stopped, run this from the published checkout on the laptop.

```bash
bash tools/diagnostics/step76/launch-unified-from-laptop.sh --traction-power-disconnected
```

The launcher stages a checksum-verified source archive over the existing
interactive SSH connection. The Pi runs in local Jazzy domain 199 and
uses the installed v16.1 image. The launcher accesses no camera or LD19
and starts no Nav2 process.

Manual relocation while disarmed is allowed before the test and while
the runner is waiting to arm. The runner continues to publish encoder
odometry through relocation and waits for fresh quiet feedback before each
explicit arm. Keep the cart still during the armed synthetic demand
windows so timing evidence reflects the UART loop. The fixture sends
forward/steering requests for five seconds at a 15 Hz offer rate and
challenges the resulting positive wheel directions with a Nav2-shaped
rotate request. After STOP and explicit rearm it sends opposite-signed
rotation requests for two seconds, then verifies STOP priority with a
target pending. The final state is disarmed with the drive gate inhibited.
The fixture obtains the current boot ID automatically and refuses a boot
transition within a run. It records actual command and telemetry rates,
host timing, ESP32 sample times, epoch checks and odometry publications.
Offline simulation covers UART timeout/loss and stale input.

**FACT — earlier software timing model.** The original Step 76.3
serial-airtime model, before the relocation correction, accepted 73
forward/steering commands and 49 encoder samples at modeled 115200 baud.
The model excluded Pi scheduling and actual device processing time.
The Step 76.3 closure below records the actual Pi timing.

Evidence is under `~/.local/state/sie/evidence/step76_3_unified_uart.*`.
Verify the printed directory and manifest digest from the laptop.

```bash
ssh -t elwis@100.70.100.29 \
  'cd "$HOME/.local/state/sie/evidence/REPLACE_WITH_PRINTED_DIRECTORY_NAME" &&
   sha256sum -c --strict SHA256SUMS.txt && sha256sum SHA256SUMS.txt'
```

**SCOPE.** The motor-off trial uses synthetic requests with continuous
drive PWM inhibited. Physical braking remains unverified.
`navigation_admitted=false` and
`powered_motion_authorized=false`.

## Disarmed relocation correction and restriction audit

**FACT — operator report.** The cart was manually relocated after
Step 76.2, and the original v16 reported `MOVEMENT_AFTER_SETTLE`.
The old controller treated the first nonzero delta after Coast settling
as a latched fault. The archived Step 76.2 PASS describes its stationary
trial. Existing qualification, upload and failure evidence remain
unchanged.

**DECISION — owner, 2026-12-01.** Apply stationary conditions at the
point where a quiet encoder baseline is functionally required. Passive
odometry and sensor collection permit relocation. Report physical
traction disconnection for motor-off command testing and retain the
existing hardware and authorization boundaries.

| Area | Removed restriction or retained purpose |
| --- | --- |
| Continuous firmware, disarmed | Removed `MOVEMENT_AFTER_SETTLE`. Rolling in Coast updates rates and invalidates only arm readiness. An out-of-range disarmed delta discards the controller rate anchor and restarts the quiet window. The signed cumulative counters continue. Three fresh quiet hardware samples are required to arm so the wheel controller starts from a known stationary state. |
| Continuous firmware, STOP and stall | Removed motion-only settle and no-progress faults in the no-drive path. A motor-off STOP still sends Brake, invalidates the epoch and returns to disarmed Coast. Movement during the transition delays eligibility to arm. After a DRIVE command at the output writer, bounded stopping, renewed-motion detection and stall protection remain active. Repeated STOP cannot extend the protected stop deadline. Overflow, timing, interlocks, signed rate/reversal guards, leases and watchdog remain. |
| Unified Python and ROS | Removed zero measured-rate, fixed cumulative totals and zero-pose requirements from the shared owner and publication path. Initialization can read a moving disarmed cart. It waits for fresh quiet feedback before claiming a fresh LEGACY boot or requesting arm. A readiness race returns to observation. A UART error or boot change still latches the host session. The standalone read-only wheel adapter accepts the known v15, original v16 and v16.1 encoder firmware builds while retaining CRC, boot, continuity and authority checks. |
| Pi launchers and sensors | Removed the blanket stationary startup notice on the navigation-input launcher. The raw LD19 sweep no longer interrogates the ESP32 or requires its port to be free, because the sweep opens only the LD19. Its scan, TF, LD19 ownership and shutdown checks remain. Wheel-dependent launches use the staged read-only adapter for the deployed firmware and preserve the pinned geometry, configuration and source provenance. The Step 76.3 launcher uses a single noninteractive motor-off opt-in and obtains boot identity itself. |
| Manual map collection | Removed the free-route `GO` prompt and duplicate post-prompt stationary gate. A valid initial map and quiet pose open the route automatically. Movement during the initial or final phase restarts the quiet window while odometry continues. `DONE` still marks the operator's endpoint and the recorder requires a fresh final map and quiet pose. The older segmented trial retains its historical phase commands. |
| Nav2 and configuration | No active apartment route-length cap was found. The 5 s and 2 s diagnostic windows bound evidence capture. The existing target cap protects the current v16 controller, the progress timeout terminates failed tracking, and collision checks, unknown-space constraints and single TF authority remain. No controller, map, wheel geometry or odometry parameter changed. |
| Historical fixtures and bounded traction | Stationary-only evidence criteria remain in the original Step 76.2 test and earlier stationary qualification fixtures. They define what those trials measured. The separate legacy bounded-motion commands retain their short-segment limits, authorization and braking safeguards. They are outside apartment navigation. |

Physical structure and calibration are unchanged. The v13 braking defect
remains open. The correction retains motor-off verification scope.

## Step 76.3 closure

**DECISION — accept the achieved rates.** Step 76.3 passed on the Pi
using published source `d7d5113562aaed2fa4d781f7555b60e590c6fccd`.
The operator reported no refusals, 93 accepted velocity commands, 86
odometry publications, actual command rates of 13.28–13.73 Hz and
encoder rates of 9.43–9.58 Hz. The controller ended STOPPED at epoch 6
and the UART was released. This covers communication and odometry with
drive PWM inhibited. Physical motion and physical stopping are
outside the evidence scope.

**FACT — operator-verified checksums.** All three entries
(`qualification.json`, `uart_attempts.jsonl`, and `unified_uart.jsonl`)
passed. Pi evidence
`/home/elwis/.local/state/sie/evidence/step76_3_unified_uart.3s629yqv`,
manifest SHA-256
`5c6d332cb9898753e4031cb3a5147571135faa88e611b3ad3be2a73d8ceb9c3b`.
The private files were retained on the Pi. Keep these observed rates
as the MVP baseline. Further rate changes require a demonstrated need.
[Step 76.4 physical motion preparation](physical_continuous_motion_step76_4.md)
