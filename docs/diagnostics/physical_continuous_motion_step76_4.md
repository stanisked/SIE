# Step 76.4 — Supervised physical continuous motion

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](../handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next task: integrate live Nav2 with the existing UnifiedUart. Historical test scopes, results and FAIL evidence below are unchanged. Independent physical stopping and navigation admission remain open.

**FACT — first Step 76.4 trial FAILED.** The operator observed no cart
movement. The original source was `a547d0013e62c479256425e10834d536c0e54fb2`
and application SHA-256 was
`825814bdb563b83c2791cba59714c866741e4528fe8b214158506287c5a4c81d`.
The original Pi evidence remains at
`/home/elwis/.local/state/sie/evidence/step76_4_supervised.xer4xjf_`.
The read-only laptop copy independently matched the manifest and all
three entries. Manifest SHA-256:
`c87a2cc26c83013956c744f19d388e5fa56441ae21d2565502419ff212a8c396`.
Neither the evidence nor its FAIL verdict was changed.
[Step 76.3 motor-off baseline](unified_uart_step76_3.md#step-763-closure)

### Exact refusal and source regression

The copied UART journal contains 179 requests and replies with valid
framing, matching IDs and CRCs. The same boot `2E7F5121AB245332`
accepted CARM and ten epoch-3 `CVEL_V1` requests at (81, 80) ticks/s.
The last active status `000000A8` was ARMED and reported applied drive
requests of 94/95 PWM. Encoder totals during the attempt changed from
R=1/L=-2 to R=2/L=-2. The single right tick and no left ticks do not
establish translation.

Request `000000AF`, sequence 11, returned 409 with
`CONTINUOUS_GUARD_REFUSED`. The bracketing host and encoder timestamps
put its device processing time at approximately 598364–598416 ms,
within both the last accepted lease (598513 ms) and its proposed lease
(598612 ms, at most 250 ms ahead). The boot, sequence and wheel values
matched the command contract. The first cleanup status `000000B1`
reported `FAULT / WHEEL_PROGRESS_MISSING`, epoch 4, zero targets and
both outputs commanded to Brake. The second returned the same fault.
The old STOP handler preserves an existing FAULT. The evidence supports
the device leaving ARMED on its stall guard, causing CVEL to be refused.
The old generic reply did not carry the controller reason or the exact
fault-transition time. Brake readback is firmware evidence. Physical
stopping was outside the observed trial and remains unqualified.

The regression was in the drive model: v16.2 omitted loaded startup
and feed-forward. Its absolute 160 PWM limit was below the historical
loaded breakaway range of 215–225. Raising the cap alone would not
restore the startup trajectory, wheel asymmetry, or synchronization.

### Loaded controller correction and ARCH-014 review

The v16.3 powered build adapts the established loaded algorithms.
The build identifies itself as `v4_2_uart_shadow_v16_3_loaded_continuous`.
The sketch supplies a hardware profile using the same constants as the
legacy bounded endpoints. It retains the 20 ms independent feedback and
watchdog loop, cumulative encoders, STOP, brake observation and
unsigned timebase checks. The default motor-off build and original
v16.1/v16.2 binaries are preserved. No wheel geometry, odometry,
hardware wiring, bounded fault or calibration was changed.

| Parameter or behavior | Provenance and purpose |
| --- | --- |
| Per-wheel startup: 180 PWM forward, 205 for opposite signs, +5 every 20 ms, ceiling 235 | Existing loaded-ramp source. Loaded breakaway was 215–225. The earlier floor turn observed 210/215 at breakaway with visible yaw. Power only the wheel with a nonzero signed request. |
| 15 signed ticks per wheel, 450 ms startup timeout | Loaded firmware records that three ticks could select gearbox lash and 15 indicated translation. Transfer each wheel individually to running after progress. Repeated CVEL packets update the target lease and cannot restart the elapsed startup timer. |
| Right 115–170, left 95–135, turn sustain 180 PWM | Existing rolling feed-forward and sustain values. Source records right 67 and left 69 counts per 0.5 s at 170 and 135 PWM respectively, around 0.14 m/s. Turn 180 is the historical scrub compensation. The rolling floor applies during drive, with zero and intentional overspeed Coast taking precedence. |
| PI 100/40 in m/s, integral bound ±0.20, 100 ms rate window, Coast margin 0.025 m/s and integral decay 0.8 | Inherited loaded-control values. The velocity path uses actual encoder deltas and elapsed time over the existing 100 ms rate window to avoid a fast-tick quantization change. The 20 ms instantaneous feedback still protects overspeed, wrong direction and timing. A wheel that comes to rest after intentional Coast uses the same bounded startup ramp. |
| Sync gain 1.5, maximum correction 0.025 m/s, lag boost 4000 PWM/m capped at 60 | Inherited cross-wheel corrections. Accumulate relative lag against each signed wheel's requested path, preserving unequal steer targets and opposite turn targets. Boost only the lagging wheel. Clamp accumulated lag at the largest value useful to the existing corrections. Reset on STOP and whenever either wheel is outside running. |
| 300 ms no-progress in running, prior PWM/target and safety authority | Three existing 100 ms stall cycles. The historical 235 PWM envelope, protocol wheel-rate bound, instantaneous overspeed guard, zero-wheel Brake, priority STOP, epoch, freshness and 250 ms firmware watchdog remain. The protocol rate envelope and measured running anchors do not establish achievable speed at the top of the command range. |

The historical start and running parameters are reuse, not a new
characterization or a claim that the full signed continuous loop is
physically validated. This step keeps the same approved floor trial
and command windows. Additional experimental stages, travel limits,
and repeated characterization are unnecessary.
[Loaded floor turn and measured breakaway](v7_micro_turn_20261026.md#six-degree-v4-floor-turn-produced-visible-yaw-2026-10-27) ·
[Prior steered startup threshold correction](live_steering_first_drive_20261028.md)

The audit also found two host issues: CSTATUS assumed the discarded
160 limit, and cleanup treated an observed latched FAULT with zero
targets and Brake outputs as unobservable. The powered reader now
accepts the existing 235 PWM hardware envelope. Cleanup records a
verified Brake command even in latched FAULT, leaving physical-stop
verification false and preserving the failure. CVEL refusals now carry
the exact guard and current controller reason, mode, epoch and device
time. The host journals them before cleanup. The earlier moving
encoder simulation advanced from targets regardless of applied PWM.
The new native regression instead withholds movement until the
historical per-wheel breakaway levels and exercises launch timeout,
stall, overspeed Coast, zero, STOP and watchdog.
The targeted suite passed 127 tests and 17 subtests. The ROS-dependent
test was skipped locally because `rclpy` was unavailable.

The unified owner uses a common scale factor for both wheel rates when
either would exceed ±300 ticks/s. It scales before integer rounding and
records the factor. This keeps the requested curvature within encoder
quantization, including the previously observed Nav2 request that
demanded 350.174 ticks/s from the right wheel. There is no independent
per-wheel clipping, speed optimization, path-length cap, or new
navigation restriction.

For a requested sign reversal, the powered owner first issues STOP.
It sends no reversed target before fresh quiet odometry, firmware
disarmed Coast and a verified arm-ready state. It then uses a new
firmware epoch and the latest command **issued after** that state was
observed. The fresh source stream must continue during the planned stop.
Terminal zero, operator STOP, source loss, a boot or epoch failure,
or transport failure cancel the pending reversal. No stale command is
replayed or automatically resumed. This is a safe time-domain change in
execution for an active request. Both wheel signs remain available.

ARCH-014 was applied to the firmware build, host owner, launcher and
test. The current hardware envelope, independent cutoff, supervisor
authorization, and fresh feedback on a sign transition are functional
safety provisions. The short scripted command windows delimit this trial
only. They impose no mission distance, route shape or room limit. The
test uses an isolated producer and live odometry. It creates no live
Nav2 velocity route and publishes no navigation admission.

## v13 braking evidence

The original raised-wheel RIGHT 8° run requested Brake at R/L 15/13.
Software issued the output writes 38 µs later. Final counts were R/L
27/25 against hard limits 22/22, with a latched
`BOUNDED_DISTANCE_LIMIT / ENCODER_LIMIT_REACHED`. The output call timing
does not measure driver pin levels, motor current or physical braking.
The original laptop backup remained intact and was rehashed.
[v13 diagnosis and provenance](siee_esp32_brake_v11_v13_20261123.md)

- Backup: `/home/kestabor/SIEE_backups/v13_right8_20261123/v13_fault_evidence.tar.gz`.
- SHA-256: `fb3f661f38cc5e0001635507d9e18e5cb3d6db8478c658df4b0f897a6f4c37cd`.

Step 76.4 observes loaded-floor continuous stopping. Its result cannot
retrospectively close or relabel the bounded v13 fault. The known
below-LD19-plane obstacle limitation remains relevant to future
navigation. This test uses a physically clear area and direct supervision.

## Operator procedure

1. Obtain explicit authorization for the **manual upload and supervised
   physical trial**. Keep traction power disconnected during upload and
   startup. Preserve the verified v16.1 image for recovery. Use the
   existing [app-only upload block](esp32_v16_motor_off_step76_2.md#1-operator-upload-after-separate-authorization)
   with these exact assignments for v16.3. The corrected build uses
   526,543 bytes of program storage and 72,800 bytes of global memory.
   The board remains `esp32:esp32:esp32`, Arduino CLI 1.6.0 and Espressif Arduino core
   3.3.12. The build selection was
   `--build-property 'compiler.cpp.extra_flags=-DSIE_STEP76_4_POWERED=1'`.

   ```bash
   bin="$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/outputs/step76_4_v16_3/$bin_name"
   expected=fd5659e125976d519dc11b8b7c7635c29a5a78e09289594489b8d36ecfe68ea3
   ```

2. Use a clear, level area with room to stop clear of people and objects.
   Keep the physical traction cutoff immediately reachable. Put a visible
   mark on the cart or wheel and a stationary reference on the floor.
   Use an independent view of motion and rest, preferably phone video
   covering the marker, floor and terminal event cues. Verify the cutoff
   is at hand before connecting traction. Stop other Pi UART clients.
   From the published checkout on the laptop, run:

   ```bash
   bash tools/diagnostics/step76/launch-unified-from-laptop.sh --supervised-powered-test
   ```

3. After the disarmed preflight, connect traction only for the supervised
   test and press Enter when clear. Observe forward motion, steering and
   the wheel reversal through a stop, followed by explicit STOP. At the
   second prompt, verify the cart is at rest and the area is clear, then
   press Enter for the watchdog case. The runner stops sending target
   updates and continues read-only observations. If behavior is unexpected,
   use the physical cutoff immediately and cancel with Ctrl+C. When the
   capture ends, disconnect traction and keep the raw evidence.

## Review and acceptance

The runner records accepted wheel targets, measured encoder rates, live
odometry, signed applied PWM status, epoch transitions, explicit STOP and
watchdog Brake, with UART and device timestamps. Its successful result is
`CAPTURE_COMPLETE` with `physical_stop_verified=false`. Hardware
acceptance requires independent observation of forward motion, steering
and the reversal pause, followed by actual rest in both stop cases
without unintended restart. Report observed elapsed time and travel where
the recording supports them, what features show physical rest, and
measurement uncertainty. A firmware state or encoder status alone cannot
verify chassis stopping. Preserve all failures and footage or observation
notes under the run identity. No numerical stopping accuracy threshold is
introduced by this procedure.

Verify the three journal/report files using the printed evidence location
and compare the manifest digest with the runner's output.

```bash
ssh -t elwis@100.70.100.29 \
  'cd "$HOME/.local/state/sie/evidence/REPLACE_WITH_PRINTED_DIRECTORY_NAME" &&
   sha256sum -c --strict SHA256SUMS.txt && sha256sum SHA256SUMS.txt'
```

`navigation_admitted=false`, `powered_motion_authorized=false` for the
general system. The supervised test requires the separate authorization
above. The v13 braking defect remains open.

## v16.3 failure and v16.4 source candidate (2026-12-01)

**FACT — v16.3 remains FAIL.** Original Pi evidence:
`/home/elwis/.local/state/sie/evidence/step76_4_supervised.rf2b6qp9`.
Manifest `cf7615db3bc1a187d2d3de9f7e25b09d6cfd5c2348059bb8e8ea234d4f6b9a97`.
Source `f26589c2e52d71eb1f174a88ca6135c27676ee2f`. All 45 CVELs were
accepted. The planned STOP/rearm succeeded in the journal. During pivot
+51/-51 ticks/s, the left encoder stopped advancing for 322 ms after
25 reverse ticks, while the right advanced 17 ticks. Firmware latched
`WHEEL_PROGRESS_MISSING`. Software-reported outputs were +180/-182 PWM
at the last active status. Physical cause of the loss of progress and
physical braking remain unverified. v13 remains OPEN.

The review used the operator's pinned source archive and original evidence
copies for both v16.2 and v16.3. Independently verified all six manifest
entries, 652 UART frame CRCs/IDs, and reproduced all 227 encoder sample
updates and 224 accepted odometry estimates exactly with the existing
odometry code and matching configuration. No original FAIL is relabelled.

**CANDIDATE — v16.4 continuous traction.** Adapt the already loaded legacy
primitives without changing the historical bounded endpoints. Restore
lag boost after sustain floor, retain bounded signed path lag across
controller-requested Coast and recovery, use the historical leading-side
165/180 pivot reduction scaled by relative requested path error, and
apply turn load compensation to a one-wheel pivot. Running traction loss
can reuse the existing 20 ms PWM ramp after a full 100 ms rate window
without signed progress. A recovery keeps the original 300 ms no-progress
bound, the 450 ms startup effort budget and 15 signed-tick proof; repeated
nonzero CVELs cannot reset those timers. No blanket PWM increase. The
235 ceiling, watchdog, direction-change stop/rearm and explicit STOP
remain. Recovery effort is held when signed progress returns rather than
raised for isolated empty 20 ms encoder bins. A true stall still latches
FAULT and commands both wheels Brake. This is a proposed adaptation of
measured primitives, not a physical validation of a recovery law.

A fresh ordinary zero in an active powered session commands both wheels
Brake without destroying source authority; a held neutral observes the
existing powered settle bound. Zero during a planned reversal withdraws
pending drive without arming for zero. Explicit STOP, source loss and
FAULT cannot automatically resume. The qualified motor-off zero behavior
is unchanged. Fault-only CSTATUS details retain fault wheel, device time,
traction state, last drive request, filtered rate and time since progress.
After cleanup confirms a Brake command, a raw read-only fault tail can be
recorded without publishing invalid odometry. Operator power cutoff is
immediate and takes priority over evidence collection. Per-wheel signed
response is evaluated without requiring simultaneous drive in one sparse
status snapshot. Physical acceptance still requires independent observation.

**ARCH-014 review:** no new mission length, route, room, artificial speed
floor or physical qualification stage. Current calibrated geometry,
encoder scaling, transport rate envelope and core link scheduling are
unchanged. No relaxation of STOP, watchdog, no-progress or physical
protection. The source candidate's powered runner refuses an unbound
application digest until an actual build is available; this is provenance
for this build, not a navigation constraint. The old v16.3 build stays
accepted for read-only telemetry but cannot be mistaken for v16.4 in a
powered test.

**OFFLINE VERIFICATION:** 123 targeted tests passed and one ROS-dependent
test skipped (rclpy unavailable), with g++/UBSan native checks. New plant
tests depend on drive mode and PWM, not on requested velocity directly;
they model asymmetric start and an illustrative post-launch load requiring
225 PWM. The unprofiled 160 PWM law models the v16.2 no-start failure;
the original v16.3 core reproduces left loss in the archived pivot-only
command sequence. The full archived v16.3 command replay in the idealized
plant may fail earlier in the old controller (steering); it is not an
exact reconstruction of mechanics or internal 20 ms samples. The v16.4
model consumes the full recorded accepted-command sequence, recovers in
both pivot directions in the illustrative load, faults within the old
stall bound on an unrecoverable jam, and stops on STOP/watchdog. Replay
uses real accepted host receipt times quantized to 20 ms, fresh synthetic
leases/epochs and an idealized plant without inertia. The recorded raw
samples are replayed separately through unchanged odometry. No new
physical evidence, exact physical speed claims or brake claims follow.

**UNRESOLVED:** actual loaded speed response, cause of physical reverse
wheel dropout, long-running very-low-speed behavior, physical brake tail,
fully busy live transport audit scheduling, live Nav2 actuation and
below-plane obstacle protection. No Arduino ESP32 application build or
live ROS run in the review container. Compile locally with the existing
board/core/flags, bind the actual new application SHA-256, then resume
this same supervised trial only after owner authorization. Do not flash
or energize from an unbound source candidate.

## Velocity Smooth working baseline (2026-12-02)

**FACT / DECISION.** The final supervised session returned
CAPTURE_COMPLETE, 3976 odometry publications, no refusals,
and final controller mode STOPPED.

The operator confirmed that pronounced jerks disappeared
and in-place turns were confident.

The owner accepted VELOCITY_SMOOTH_WORKING_BASELINE.
Native regression and existing plant tests: 21/21 PASS.
Host regression: 65/65 PASS.

Prior FAIL verdicts remain unchanged.
Physical-stop verification remains open.
The general navigation and powered-motion flags remain false.

See the [current handoff](../handoffs/SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md)
for exact application identity, source provenance,
evidence manifest, recovery procedure and next task.
