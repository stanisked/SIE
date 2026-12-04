# Step 77.6 ESP32 traction trace deployment

**FACT.** The trace application was built from
`200c77b1a14bc5d90c7c86f889f7e3f46865c77a` with Arduino ESP32 Core
3.3.12, board `esp32:esp32:esp32`, and
`compiler.cpp.extra_flags=-DSIE_STEP76_4_POWERED=1 -DSIE_STEP77_6_TRACTION_TRACE=1`.
The saved build image and packaged application have the same digest.
Esptool 5.3.1 validated the ESP32 image header and footer. The header uses
DIO, 80 MHz and 4 MB. The source retains the ESP-WROOM-32/ZK-5AD and
quadrature encoder wiring, including the GPIO33 substitution. These are
source and artifact checks. Check the actual programming device on the
laptop immediately before writing.

## Step 77.6.3 — low-speed traction correction

**FACT.** In `step77_4_nav2.ClPASt`, the left wheel resumed after coasting
at PWM 46, dropped to 44 and reached zero estimated speed while its
setpoint remained positive. Recovery immediately applied PWM 210,
followed by another overspeed coast. The trace contained 65 records,
all from boot `3E49A49435A9BF80`, with no overwrite.

Firmware source `78035f4d9e0f72f97b51938e5b2621fdc6675bae` retains
initial breakaway and the trace. Velocity Smooth applies the existing
right/left rolling minima of 115/95 when driving. Recovery starts at
the last rolling effort or the per-wheel minimum, whichever is higher,
and uses the existing ramp. Overspeed coast and the existing protection
deadlines still apply.

**Software verification.** 19 targeted tests passed, including a replay
of the 50 accepted wheel target pairs in order with synthetic encoder
feedback. Two historical UART harness cases were outside this run.
The ESP32 application built with the same board, core and flags as above.
The checksummed artifact includes the binary, source commit, build options,
compile log and Esptool image report. Binary SHA-256
`9b6452fff4c5643d43067f684ef9ce95a77fa3605b14222fc53b983ed684e198`.

**OPEN.** Loaded low-speed continuity and physical smoothness remain
unverified. The first comparison can use the existing trace-enabled
navigation session and the same approach goal as ClPASt.

With traction power physically disconnected, upload the corrected image
from the repository root.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh low-speed-correction \
  "$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step77_6_3_traction_artifact/sie_step77_6_3_traction_trace.ino.bin"
```

## Step 77.6.4 — hardware-aware traction candidate

**FACT — operator observation.** Under load, PWM below 170 caused audible
motor noise and inadequate traction. The 9epocH trial of Step 77.6.3
remains FAIL. The right wheel made no positive progress while recovery
rose from PWM 117 to 152 and the existing 300 ms no-progress deadline
expired. The historical ClPASt and 9epocH evidence remains intact.

**DECISION.** Use PWM 170 as the minimum magnitude of energized drive for
both wheels in the powered Velocity Smooth CVEL profile. Straight
breakaway remains 210, and pivot breakaway remains 205. Stationary
recovery starts at the corresponding breakaway effort or the last
applied drive effort, whichever is higher. While the wheel is still
rolling, re-entry after overspeed coast uses rolling effort and keeps
any existing recovery progress and deadlines. Synchronization acts
on the speed target before the rolling PWM clamp. The 235 ceiling,
zero effort during coast, STOP, brake and watchdog remain in effect.
Legacy bounded motion, explicit DirectPWM and motor-off profiles keep
their existing behavior.

**FACT — software verification.** Source
`d9fd5d31ff200c8450d11dce2ac7a5e06257f4bc` passed 20 targeted tests.
Two historical UART dispatch harness cases were excluded. Native
regressions replay the 50 ClPASt and 35 9epocH accepted target pairs
in order with controlled encoder feedback. The 9epocH regression
checks that the right wheel receives breakaway effort during recovery
and still faults at the original 300 ms deadline if it makes no progress.
The ESP32 build retained internal traction tracing. Binary SHA-256
`64d45339daf8440b2a5e384decd0fb649f9769effe0904ed831c15864fcbbd15`.

**OPEN.** Physical approach smoothness and the lowest sustainable speed
under load remain unverified.

With traction power physically disconnected, upload from the repository root.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh hardware-aware \
  "$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step77_6_4_traction_artifact/sie_step77_6_4_traction_trace.ino.bin"
```

## Step 77.6.5 — traction speed hysteresis

**DECISION — working traction baseline.** Step 77.6.4
(`d9fd5d31ff200c8450d11dce2ac7a5e06257f4bc`) completed the supervised
straight goal in `step77_4_nav2.sBSzs1`. Its complete 52-record trace
reported neither loss of rotation nor emergency stopping. Physical
smoothness remains OPEN. The local `step77_6_4_working_baseline` archive
contains the source snapshot, the exact 77.6.4 application and build
provenance, and all 42 checksum-verified evidence files. The archive
manifest SHA-256 is
`8d95ba3fc88b0bdc76bd54d34fae0ef9469d8c8e4ef1bff0fb47e237a300015e`.
The historical `hardware-aware` upload command still accepts this image.

**DECISION — thresholds.** For powered Velocity Smooth, coasting never
re-enables traction from a held encoder estimate. On a new estimate, the
re-entry limit is the cutoff minus one encoder count per measured
window, clamped to zero so a stationary wheel can recover. At the PWM
170 floor the cutoff is the per-wheel speed target after synchronization.
Above the floor the existing overspeed cutoff still applies. The gap is
about 0.010 m/s at the nominal 100 ms window. That uses the existing
wheel scales (about 0.99 mm per count) and removes the positive cutoff
offset at the floor. The observed sBSzs1 trace included 20–40 ms
drive/coast changes, shorter than an encoder window. The existing
progress deadlines, STOP, brake, watchdog, and trace stay in effect.

**FACT — software verification.** The sBSzs1 fixture replays 148 ticks
of 20 ms. UART command midpoints are aligned to the ESP32 clock using
STOP dispatch and its trace record. Per-wheel encoder deltas are rounded
from linear interpolation of recorded cumulative counts at tick boundaries.
The replay keeps this feedback fixed across versions. Completed right/left
drive–coast–drive cycles changed from 11/2 to 2/4, or 13 to 6 overall.
These counts belong to the software replay. The physical baseline had
12/3 cycles. The ClPASt and 9epocH target regressions, STOP, watchdog,
and the existing stall deadline also passed. Physical smoothness
and mean-speed tracking remain OPEN.

Candidate source `80a4a343741bbcee97449bc42d33fc683a78d274`. Application
SHA-256 `610292d05fd13efb8a7a9de2522bbbc7bf781ed2c529ffc1abb11b9fb5021d80`.

With traction power physically disconnected, upload from the repository root.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh speed-hysteresis \
  "$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step77_6_5_traction_artifact/sie_step77_6_5_traction_trace.ino.bin"
```

## Upload and recovery

Physically disconnect traction power before either upload. Use the existing
ESP32 programming adapter on the laptop, with the serial monitor and any
competing application closed. The upload script checks the exact image hash,
ESP32 image format and programming-device ownership. It writes the application
slot at `0x10000`, preserves flash settings and saves checksummed upload logs.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh candidate \
  "$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step77_6_trace_artifact/sie_step77_6_traction_trace.ino.bin"
```

The accepted Velocity Smooth application remains available in the verified
backup. To restore it, with traction power disconnected, use the same
application-only recipe with the rollback image.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh rollback \
  "$HOME/SIEE_backups/velocity_smooth_baseline_20261202.Xnqv82/firmware/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity.ino.bin"
```

## Navigation session and evidence

Stage from the laptop. Run the exact command printed by the launcher in the
existing Pi ROS Jazzy shell using the established discovery environment.
Physical movement is a separate supervised operator action.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-traction-trace
```

Finish through the existing `CANCEL` path. Once STOP is verified and the
original UART lease is released, the collector takes a fresh exclusive lease
and sends only read-only `CTRACE_V1` requests. Firmware serves the trace only
in STOPPED or FAULT. The collector checks the session boot and frozen cursor
bounds, releases UART, and stores `traction_trace.jsonl` and
`traction_trace_uart_attempts.jsonl` in the session manifest. Readout status
is in `qualification.json` under `traction_trace`. An empty or overwritten
trace is INCOMPLETE. A failed or skipped read leaves the motion result intact.

```bash
sha256sum -c --strict SHA256SUMS.txt
```

## Retention assessment

**FACT.** The ring retains the last 384 records. The fastest periodic
cadence is 20 ms while either wheel starts or recovers, equivalent to
about 7.68 seconds at that cadence before accounting for immediate STOP
or other mode changes. Ordinary running is sampled every 100 ms.

The checksum-verified PSXji8 UART journal showed six armed spans
from CARM ACK to STOP dispatch, totaling 13.726 s across the two goals.
Sampling each at 100 ms would take about 140 records before STOP and mode
changes. At 20 ms those spans alone budget about 689 records. PSXji8 has
no trace of per-tick wheel states, so it cannot establish where the
actual record count would fall in that range.

**OPEN.** The reviewed image can collect a trace for two successive goals,
but retention of the first launch is unverified. When that launch is the
priority, finish the session after the first goal and extract before the
next session. This is an evidence collection option. There is no cap on
goals or runtime in the launcher. If one uninterrupted two-goal trace with
guaranteed retention is required, review larger diagnostic-only storage
or first-launch preservation in a separate candidate.

## Velocity Smooth load recovery candidate

Source `d13e2b481c18d15e753cf01f5572cc476241193a`. Software verification
only. No ESP32 application image was produced or flashed for this change.

BPuxDN CTRACE and UART evidence agree on boot `79210B7CE19C5675`,
epoch 49, and the final left-wheel recovery. Verified manifests are
`664819c4bf9b00ede37d1eed163ced464171f7a74b391003dae9864ce8809ed5`
for the trace and
`01cc266be43c3121b1937c5c446bf858df37538f77650a202d79738503e6d61b`
for the mission. The final recovery lasted 460 ms and collected 5 of
15 required signed ticks. The original controller held 215 for 340 ms.
It reached 235 only 20 ms before the fault.

A fresh encoder speed window supplies the existing calibration and
one-count speed quantum. Velocity Smooth requests another ramp step
when the measured deficit exceeds that quantum and the measured rate
does not support the remaining signed proof within the existing
recovery budget. A single-count window cannot demonstrate sustained
motion. Sufficient measured speed holds the effort. The current
corrected target is used, including wheel synchronization. COAST has
priority and invalidates the ramp authorization until a new admissible
speed window. The existing 5 PWM per 20 ms ramp and 235 ceiling remain.

The 15-tick proof, 450 ms recovery deadline, 300 ms no-progress
deadline, signed movement interpretation, physical breakaway profile,
STOP, BRAKE, watchdog and latch behavior remain unchanged. New CVEL
targets do not extend either deadline. The alternative non-smooth branch
retains its legacy effort rule.

The fixed-input replay uses the original CTRACE applied PWM as the
original firmware result. It matches each row's targets to the UART
epoch and sequence. The candidate runs the compiled recovery decision
on the recorded speed estimates and the bounds on signed recovery
progress from adjacent cumulative encoder samples. The UART journal
does not locate every individual tick within those bounds. Both bounds
give the same first-235 timing.

| Time after recovery entry | Original PWM | Candidate PWM on recorded feedback |
|---:|---:|---:|
| 0 ms | 205 | 205 |
| 40 ms | 215 | 215 |
| 120 ms | 215 | 235 |
| 380 ms | 220 | 235 |
| 440 ms | 235 | 235 |

The fixed-input candidate reaches maximum 320 ms earlier. On the same
failed feedback the 460 ms observed fault tick still comes with 5 of
15 ticks. No physical traction or timing improvement is inferred from
the replay. Native forward, left-pivot and right-pivot cases verify
sparse progress, adequate motion returning, overspeed COAST and
persistent-stall latching. The earlier sBSzs1 replay remains covered.

Both UART tests had omitted the sketch's real `handleContinuousPwm`
from extraction. They now compile it and exercise framed PWM GET and
guarded SET, including refusal in the inhibited image case. The native
suite passed 22/22 with the original BPuxDN files. The host regression
suite passed 186/186, including recorded mission and odometry replays.

### Preserved applications and physical follow-up

The deployed Step 77.6.5 source remains at
`80a4a343741bbcee97449bc42d33fc683a78d274`. Its source tree matched the
pre-candidate firmware tree. The retained upload package verified 7/7
files. Application SHA-256
`610292d05fd13efb8a7a9de2522bbbc7bf781ed2c529ffc1abb11b9fb5021d80`.
Its application path is
`$HOME/.local/state/sie/evidence/step77_6_speed-hysteresis_upload.GOW0Mp/application.bin`.
For a separately authorized rollback with traction disconnected, use
the existing `upload-traction-trace.sh speed-hysteresis` mode with
that application. The earlier accepted Velocity Smooth baseline
source `445c994854cc44f06ec1ca7056e12a3408d489d5` and backup remain
available under the documented `rollback` mode. Its preserved binary
hash is `55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57`.

After an independently reviewed build and a separately authorized
deployment, validate in the existing supervised `explore-apartment`
mission. Include normal household surfaces and in-place turns as
the mission requires. Capture sustained mission progress and traction
trace across any recovery. Physical response, surface dependence and
the ability to overcome the recorded load remain open. No fault is
cleared or bypassed by the candidate.

The unchanged encoder telemetry suite also passed 33/33. Graphify was
rebuilt from the exact candidate archive with 9,482 nodes and
25,481 edges, SHA-256 `47947156fccbacaea265c702f8424b410fcf530f784206102658cfe88af8e238`.
All four modified source and test files match Git byte for byte.
Local export is `../graphify-velocity-recovery-d13e2b481c18`. The extractor
reported 21 partially parsed files and 62 files without symbols.
